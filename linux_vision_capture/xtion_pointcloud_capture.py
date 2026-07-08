#!/usr/bin/env python3
"""Capture ASUS Xtion depth frames as millimetre point clouds."""

from __future__ import annotations

import argparse
import importlib.util
import os
from pathlib import Path
import site
import sys
from typing import Callable, Sequence

import numpy as np
from PIL import Image

from xtion_depth_view import normalize_depth_to_gray8

DepthConverter = Callable[[object, float, float, float], tuple[float, float, float]]


def ensure_primesense_import_path() -> bool:
    """Make cat-user OpenNI Python bindings visible to root-run dashboard service."""
    if importlib.util.find_spec("primesense") is not None:
        return True

    candidates: list[Path] = []
    env_path = os.environ.get("RTPA_PRIMESENSE_SITE")
    if env_path:
        candidates.append(Path(env_path))
    try:
        candidates.append(Path(site.getusersitepackages()))
    except Exception:
        pass
    candidates.extend(
        [
            Path("/home/cat/.local/lib/python3.10/site-packages"),
            Path("/usr/local/lib/python3.10/dist-packages"),
            Path("/usr/lib/python3/dist-packages"),
        ]
    )

    for candidate in candidates:
        if (candidate / "primesense").exists() and str(candidate) not in sys.path:
            sys.path.insert(0, str(candidate))
            if importlib.util.find_spec("primesense") is not None:
                return True
    return importlib.util.find_spec("primesense") is not None


def depth_to_world_points(
    depth_mm: np.ndarray,
    converter: DepthConverter,
    *,
    depth_stream: object,
) -> np.ndarray:
    """Convert a uint16 depth image to Nx3 OpenNI world points in millimetres."""
    depth = np.asarray(depth_mm)
    if depth.ndim != 2:
        raise ValueError("depth_mm must be a 2D array")

    ys, xs = np.nonzero(depth > 0)
    if len(xs) == 0:
        return np.empty((0, 3), dtype=np.float64)

    points = np.empty((len(xs), 3), dtype=np.float64)
    for index, (x, y) in enumerate(zip(xs, ys)):
        z = float(depth[y, x])
        points[index] = converter(depth_stream, float(x), float(y), z)
    return points


def write_ascii_ply(points: np.ndarray, path: Path) -> None:
    """Write an ASCII PLY with x/y/z vertices."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("points must be an Nx3 array")

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as fp:
        fp.write("ply\n")
        fp.write("format ascii 1.0\n")
        fp.write(f"element vertex {len(pts)}\n")
        fp.write("property float x\n")
        fp.write("property float y\n")
        fp.write("property float z\n")
        fp.write("end_header\n")
        for x, y, z in pts:
            fp.write(f"{x:.6f} {y:.6f} {z:.6f}\n")


def _warmup(stream, frames: int) -> object:
    frame = None
    for _ in range(max(1, frames)):
        frame = stream.read_frame()
    return frame


def _capture_color_png(path: Path, *, width: int, height: int, fps: int, warmup: int, flip_vertical: bool) -> None:
    ensure_primesense_import_path()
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
        path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(arr.copy(), mode="RGB").save(path)
    finally:
        stream.stop()
        stream.close()
        openni2.unload()


def _capture_depth_assets(
    *,
    depth_png: Path,
    depth_raw_tiff: Path,
    ply_path: Path,
    width: int,
    height: int,
    fps: int,
    warmup: int,
    min_mm: int,
    max_mm: int,
) -> dict[str, int]:
    ensure_primesense_import_path()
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
        depth_raw_tiff.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(depth.copy(), mode="I;16").save(depth_raw_tiff)

        gray = normalize_depth_to_gray8(depth, min_mm=min_mm, max_mm=max_mm)
        visible = np.where(depth > 0, 256 - gray, 0).astype(np.uint8)
        depth_png.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(visible, mode="L").save(depth_png)

        points = depth_to_world_points(depth, openni2.convert_depth_to_world, depth_stream=stream)
        write_ascii_ply(points, ply_path)
        return {"points": int(len(points)), "width": int(frame.width), "height": int(frame.height)}
    finally:
        stream.stop()
        stream.close()
        openni2.unload()


def capture_rgb_depth_ply(
    *,
    rgb_path: Path,
    depth_path: Path,
    depth_raw_path: Path,
    ply_path: Path,
    color_width: int = 1280,
    color_height: int = 1024,
    depth_width: int = 640,
    depth_height: int = 480,
    fps: int = 30,
    warmup: int = 30,
    min_mm: int = 400,
    max_mm: int = 4000,
) -> dict[str, int]:
    """Capture one RGB/depth/PLY set from ASUS Xtion."""
    _capture_color_png(
        rgb_path,
        width=color_width,
        height=color_height,
        fps=fps,
        warmup=warmup,
        flip_vertical=True,
    )
    stats = _capture_depth_assets(
        depth_png=depth_path,
        depth_raw_tiff=depth_raw_path,
        ply_path=ply_path,
        width=depth_width,
        height=depth_height,
        fps=fps,
        warmup=warmup,
        min_mm=min_mm,
        max_mm=max_mm,
    )
    return stats


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Capture one Xtion RGB/depth/PLY set.")
    parser.add_argument("--rgb", type=Path, default=Path("rgb_000.png"))
    parser.add_argument("--depth", type=Path, default=Path("depth_000.png"))
    parser.add_argument("--depth-raw", type=Path, default=Path("depth_raw_000.tiff"))
    parser.add_argument("--ply", type=Path, default=Path("capture_000.ply"))
    parser.add_argument("--warmup", type=int, default=30)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    stats = capture_rgb_depth_ply(
        rgb_path=args.rgb,
        depth_path=args.depth,
        depth_raw_path=args.depth_raw,
        ply_path=args.ply,
        warmup=args.warmup,
    )
    print(f"rgb={args.rgb}")
    print(f"depth={args.depth}")
    print(f"depth_raw={args.depth_raw}")
    print(f"ply={args.ply}")
    print(f"points={stats['points']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
