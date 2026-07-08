#!/usr/bin/env python3
"""Capture high-resolution ASUS Xtion color/depth snapshots via OpenNI2."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Sequence

import numpy as np
from PIL import Image

from xtion_depth_view import normalize_depth_to_gray8


def _warmup(stream, frames: int) -> object:
    frame = None
    for _ in range(max(1, frames)):
        frame = stream.read_frame()
    return frame


def capture_color(path: Path, *, width: int, height: int, fps: int, warmup: int, flip_vertical: bool) -> None:
    from primesense import openni2
    from primesense import _openni2 as c_api

    openni2.initialize("/usr/lib/aarch64-linux-gnu")
    device = openni2.Device.open_any()
    stream = device.create_color_stream()
    mode = openni2.VideoMode(
        pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_RGB888,
        resolutionX=width,
        resolutionY=height,
        fps=fps,
    )
    stream.set_video_mode(mode)
    stream.start()
    try:
        frame = _warmup(stream, warmup)
        arr = np.frombuffer(frame.get_buffer_as_uint8(), dtype=np.uint8).reshape(frame.height, frame.width, 3)
        if flip_vertical:
            arr = np.flipud(arr)
        Image.fromarray(arr.copy(), mode="RGB").save(path)
        mean = np.round(arr.reshape(-1, 3).mean(axis=0), 2).tolist()
        print(f"color_saved={path} size={frame.width}x{frame.height} mean_rgb={mean}")
    finally:
        stream.stop()
        stream.close()
        openni2.unload()


def capture_depth(path: Path, *, width: int, height: int, fps: int, warmup: int, min_mm: int, max_mm: int) -> None:
    from primesense import openni2
    from primesense import _openni2 as c_api

    openni2.initialize("/usr/lib/aarch64-linux-gnu")
    device = openni2.Device.open_any()
    stream = device.create_depth_stream()
    mode = openni2.VideoMode(
        pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_DEPTH_1_MM,
        resolutionX=width,
        resolutionY=height,
        fps=fps,
    )
    stream.set_video_mode(mode)
    stream.start()
    try:
        frame = _warmup(stream, warmup)
        depth = np.frombuffer(frame.get_buffer_as_uint16(), dtype=np.uint16).reshape(frame.height, frame.width)
        gray = normalize_depth_to_gray8(depth, min_mm=min_mm, max_mm=max_mm)
        visible = np.where(depth > 0, 256 - gray, 0).astype(np.uint8)
        Image.fromarray(visible, mode="L").save(path)
        valid = depth[depth > 0]
        print(
            f"depth_saved={path} size={frame.width}x{frame.height} "
            f"min={int(valid.min()) if valid.size else 0} "
            f"p50={int(np.percentile(valid, 50)) if valid.size else 0} "
            f"max={int(valid.max()) if valid.size else 0}"
        )
    finally:
        stream.stop()
        stream.close()
        openni2.unload()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Capture Xtion color/depth snapshots.")
    parser.add_argument("--color", type=Path, default=Path("xtion_color_1280x1024.png"))
    parser.add_argument("--depth", type=Path, default=Path("xtion_depth_640x480.png"))
    parser.add_argument("--warmup", type=int, default=60)
    parser.add_argument("--skip-color", action="store_true")
    parser.add_argument("--skip-depth", action="store_true")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if not args.skip_color:
        capture_color(args.color, width=1280, height=1024, fps=30, warmup=args.warmup, flip_vertical=True)
    if not args.skip_depth:
        capture_depth(args.depth, width=640, height=480, fps=30, warmup=args.warmup, min_mm=400, max_mm=4000)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
