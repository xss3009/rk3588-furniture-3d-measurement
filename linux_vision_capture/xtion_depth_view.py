#!/usr/bin/env python3
"""Visible depth preview for ASUS Xtion Pro Live."""

from __future__ import annotations

import argparse
import sys
from typing import Sequence

import numpy as np


def normalize_depth_to_gray8(
    depth_mm: np.ndarray,
    *,
    min_mm: int | None = None,
    max_mm: int | None = None,
) -> np.ndarray:
    """Convert a uint16 depth image in millimetres to visible 8-bit grayscale."""
    depth = np.asarray(depth_mm)
    if depth.ndim != 2:
        raise ValueError("depth_mm must be a 2D array")

    valid = depth > 0
    out = np.zeros(depth.shape, dtype=np.uint8)
    if not np.any(valid):
        return out

    if min_mm is None:
        low = float(np.percentile(depth[valid], 2.0))
    else:
        low = float(min_mm)
    if max_mm is None:
        high = float(np.percentile(depth[valid], 98.0))
    else:
        high = float(max_mm)
    if high <= low:
        high = low + 1.0

    scaled = 1.0 + (depth.astype(np.float32) - low) * (254.0 / (high - low))
    scaled = np.clip(scaled, 1.0, 255.0)
    out[valid] = scaled[valid].astype(np.uint8)
    return out


def _run_viewer(args: argparse.Namespace) -> int:
    import gi

    gi.require_version("Gtk", "3.0")
    gi.require_version("Gdk", "3.0")
    gi.require_version("GdkPixbuf", "2.0")
    from gi.repository import Gdk, GdkPixbuf, GLib, Gtk
    from primesense import openni2
    from primesense import _openni2 as c_api

    openni2.initialize("/usr/lib/aarch64-linux-gnu")
    device = openni2.Device.open_any()
    depth = device.create_depth_stream()
    mode = openni2.VideoMode(
        pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_DEPTH_1_MM,
        resolutionX=args.width,
        resolutionY=args.height,
        fps=args.fps,
    )
    depth.set_video_mode(mode)
    depth.start()

    window = Gtk.Window(title="Xtion Depth")
    window.set_default_size(args.window_width, args.window_height)
    window.set_resizable(False)
    area = Gtk.DrawingArea()
    area.set_size_request(args.window_width, args.window_height)
    window.add(area)

    state = {"frame_count": 0, "last_message": "", "latest_rgb": None, "latest_size": (0, 0)}
    state["pixbuf"] = None
    state["pixbuf_bytes"] = None

    def on_draw(widget, cr) -> bool:
        pixbuf = state["pixbuf"]
        if pixbuf is None:
            cr.set_source_rgb(0.05, 0.05, 0.05)
            cr.paint()
            return False
        alloc = widget.get_allocation()
        scaled = pixbuf.scale_simple(alloc.width, alloc.height, GdkPixbuf.InterpType.BILINEAR)
        Gdk.cairo_set_source_pixbuf(cr, scaled, 0, 0)
        cr.paint()
        return False

    area.connect("draw", on_draw)

    def update_image() -> bool:
        rgb = state["latest_rgb"]
        width, height = state["latest_size"]
        if rgb is None or width <= 0 or height <= 0:
            return True
        payload = rgb.tobytes()
        state["pixbuf_bytes"] = payload
        pixbuf = GdkPixbuf.Pixbuf.new_from_bytes(
            GLib.Bytes.new(payload),
            GdkPixbuf.Colorspace.RGB,
            False,
            8,
            width,
            height,
            width * 3,
        )
        state["pixbuf"] = pixbuf
        area.queue_draw()
        return True

    def poll_frame() -> bool:
        try:
            frame = depth.read_frame()
        except Exception as exc:
            print(f"read_frame failed: {exc}", file=sys.stderr)
            return True

        arr = np.frombuffer(frame.get_buffer_as_uint16(), dtype=np.uint16).reshape(frame.height, frame.width)
        gray = normalize_depth_to_gray8(arr, min_mm=args.min_mm, max_mm=args.max_mm)
        if args.invert:
            gray = np.where(arr > 0, 256 - gray, 0).astype(np.uint8)
        rgb = np.repeat(gray[:, :, None], 3, axis=2)
        state["latest_rgb"] = rgb.copy()
        state["latest_size"] = (frame.width, frame.height)
        state["frame_count"] += 1

        if args.print_stats and state["frame_count"] % args.print_every == 0:
            valid = arr[arr > 0]
            if valid.size:
                message = (
                    f"frame={state['frame_count']} "
                    f"depth_mm min={int(valid.min())} "
                    f"p50={int(np.percentile(valid, 50))} "
                    f"max={int(valid.max())}"
                )
            else:
                message = f"frame={state['frame_count']} no valid depth"
            if message != state["last_message"]:
                print(message, flush=True)
                state["last_message"] = message

        GLib.idle_add(update_image)
        return True

    def close(*_args) -> None:
        try:
            depth.stop()
        except Exception:
            pass
        try:
            depth.close()
        except Exception:
            pass
        try:
            openni2.unload()
        except Exception:
            pass
        Gtk.main_quit()

    window.connect("destroy", close)
    window.show_all()
    window.present()
    try:
        window.set_keep_above(True)
    except Exception:
        pass
    try:
        window.move(80, 80)
    except Exception:
        pass
    GLib.timeout_add(int(1000 / args.fps), poll_frame)
    Gtk.main()
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Show an ASUS Xtion depth preview.")
    parser.add_argument("--min-mm", type=int, default=400)
    parser.add_argument("--max-mm", type=int, default=4000)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--window-width", type=int, default=640)
    parser.add_argument("--window-height", type=int, default=480)
    parser.add_argument("--invert", action="store_true")
    parser.add_argument("--print-stats", action="store_true", default=True)
    parser.add_argument("--no-print-stats", action="store_false", dest="print_stats")
    parser.add_argument("--print-every", type=int, default=30)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    return _run_viewer(args)


if __name__ == "__main__":
    raise SystemExit(main())
