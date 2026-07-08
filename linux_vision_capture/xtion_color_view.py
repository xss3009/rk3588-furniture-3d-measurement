#!/usr/bin/env python3
"""Xtion RGB preview via OpenNI2 + ffplay."""

from __future__ import annotations

import argparse
import subprocess
import sys
from typing import Sequence

import numpy as np


def rgb888_buffer_to_image(raw: bytes | memoryview, *, width: int, height: int) -> np.ndarray:
    data = np.frombuffer(raw, dtype=np.uint8)
    expected = width * height * 3
    if data.size != expected:
        raise ValueError(f"expected {expected} bytes, got {data.size}")
    return data.reshape((height, width, 3))


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Show an ASUS Xtion RGB preview.")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=1024)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--flip-vertical", action="store_true", default=True)
    parser.add_argument("--no-flip-vertical", action="store_false", dest="flip_vertical")
    parser.add_argument("--print-stats", action="store_true", default=True)
    parser.add_argument("--no-print-stats", action="store_false", dest="print_stats")
    parser.add_argument("--print-every", type=int, default=30)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)

    from primesense import openni2
    from primesense import _openni2 as c_api

    print(f"start color viewer width={args.width} height={args.height} fps={args.fps}", flush=True)
    openni2.initialize("/usr/lib/aarch64-linux-gnu")
    device = openni2.Device.open_any()
    color = device.create_color_stream()
    mode = openni2.VideoMode(
        pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_RGB888,
        resolutionX=args.width,
        resolutionY=args.height,
        fps=args.fps,
    )
    color.set_video_mode(mode)
    color.start()

    ffplay = subprocess.Popen(
        [
            "ffplay",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pixel_format",
            "rgb24",
            "-video_size",
            f"{args.width}x{args.height}",
            "-framerate",
            str(args.fps),
            "-i",
            "-",
            "-autoexit",
            "-fflags",
            "nobuffer",
            "-flags",
            "low_delay",
            "-sync",
            "video",
        ],
        stdin=subprocess.PIPE,
    )

    frame_count = 0
    try:
        while True:
            frame = color.read_frame()
            rgb = rgb888_buffer_to_image(frame.get_buffer_as_uint8(), width=frame.width, height=frame.height)
            if args.flip_vertical:
                rgb = np.flipud(rgb)
            if ffplay.stdin is None:
                break
            ffplay.stdin.write(rgb.tobytes())
            frame_count += 1
            if args.print_stats and frame_count % args.print_every == 0:
                mean = np.round(rgb.reshape(-1, 3).mean(axis=0), 2).tolist()
                print(f"frame={frame_count} size={frame.width}x{frame.height} mean_rgb={mean}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            color.stop()
        except Exception:
            pass
        try:
            color.close()
        except Exception:
            pass
        try:
            openni2.unload()
        except Exception:
            pass
        if ffplay.stdin is not None:
            try:
                ffplay.stdin.close()
            except Exception:
                pass
        try:
            ffplay.wait(timeout=5)
        except Exception:
            ffplay.kill()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
