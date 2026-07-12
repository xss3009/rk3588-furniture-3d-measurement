#!/usr/bin/env python3
"""Capture ASUS Xtion depth frames as millimetre point clouds."""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
from pathlib import Path
import site
import sys
import math
import time
from typing import Any, Callable, Sequence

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


def _frame_number(frame: object) -> int:
    value = getattr(frame, "frameIndex", None)
    if value is None:
        getter = getattr(frame, "get_frame_index", None)
        value = getter() if callable(getter) else None
    if isinstance(value, bool):
        raise RuntimeError("stream frame number is invalid")
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError("stream frame number is unavailable") from exc
    if result < 0:
        raise RuntimeError("stream frame number is invalid")
    return result


def _frame_timestamp_us(frame: object) -> int:
    value = getattr(frame, "timestamp", None)
    if value is None:
        getter = getattr(frame, "get_timestamp", None)
        value = getter() if callable(getter) else None
    if isinstance(value, bool):
        raise RuntimeError("stream hardware timestamp is invalid")
    try:
        numeric = float(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError("stream hardware timestamp is unavailable") from exc
    if not math.isfinite(numeric) or numeric < 0.0:
        raise RuntimeError("stream hardware timestamp must be finite and non-negative")
    return int(numeric)


def _read_stream_frame(stream: object, name: str) -> object:
    try:
        frame = stream.read_frame()
    except Exception as exc:
        raise RuntimeError(f"{name} stream is unreadable during synchronized RGB-D capture: {exc}") from exc
    if frame is None:
        raise RuntimeError(f"{name} stream is unreadable during synchronized RGB-D capture: empty frame")
    return frame


def _acquire_synchronized_pair(
    openni2: object,
    color_stream: object,
    depth_stream: object,
    *,
    warmup_pairs: int,
    max_sync_delta_ms: float,
    timeout_ms: int,
) -> tuple[object, object, dict[str, Any]]:
    if not math.isfinite(max_sync_delta_ms) or max_sync_delta_ms < 0.0:
        raise ValueError("max_sync_delta_ms must be finite and non-negative")
    if timeout_ms <= 0:
        raise ValueError("timeout_ms must be positive")

    streams = [color_stream, depth_stream]
    names = ("color", "depth")
    latest: list[object | None] = [None, None]
    completed_pairs = 0
    deadline = time.monotonic() + timeout_ms / 1000.0
    while time.monotonic() < deadline:
        remaining_ms = max(1, int((deadline - time.monotonic()) * 1000.0))
        try:
            changed = openni2.wait_for_any_stream(streams, remaining_ms)
        except Exception as exc:
            raise RuntimeError(f"waitForAnyStream failed during synchronized RGB-D capture: {exc}") from exc
        if isinstance(changed, int) and not isinstance(changed, bool):
            changed_index = changed
        else:
            changed_index = next(
                (index for index, stream in enumerate(streams) if changed is stream),
                -1,
            )
        if changed_index not in (0, 1):
            raise RuntimeError(f"waitForAnyStream returned invalid stream index {changed_index}")
        latest[changed_index] = _read_stream_frame(streams[changed_index], names[changed_index])
        if latest[0] is None or latest[1] is None:
            continue

        color_timestamp = _frame_timestamp_us(latest[0])
        depth_timestamp = _frame_timestamp_us(latest[1])
        delta_ms = abs(color_timestamp - depth_timestamp) / 1000.0
        if delta_ms > max_sync_delta_ms:
            latest[0 if color_timestamp < depth_timestamp else 1] = None
            continue
        if completed_pairs < max(0, int(warmup_pairs)):
            completed_pairs += 1
            latest = [None, None]
            continue
        metadata = {
            "rgb_hardware_timestamp_us": color_timestamp,
            "depth_hardware_timestamp_us": depth_timestamp,
            "rgb_frame_index": _frame_number(latest[0]),
            "depth_frame_index": _frame_number(latest[1]),
            "sync_delta_ms": delta_ms,
            "max_sync_delta_ms": float(max_sync_delta_ms),
        }
        return latest[0], latest[1], metadata

    raise TimeoutError(
        f"synchronized RGB-D capture timed out after {timeout_ms} ms "
        f"with maximum delta {max_sync_delta_ms:g} ms"
    )


def capture_rgb_depth_ply(
    *,
    rgb_path: Path,
    depth_path: Path,
    depth_raw_path: Path,
    ply_path: Path,
    color_width: int = 640,
    color_height: int = 480,
    depth_width: int = 640,
    depth_height: int = 480,
    color_fps: int = 15,
    depth_fps: int = 30,
    warmup: int = 10,
    min_mm: int = 400,
    max_mm: int = 4000,
    max_sync_delta_ms: float = 50.0,
    capture_timeout_ms: int = 15000,
) -> dict[str, Any]:
    """Capture a registered RGB-D pair from one OpenNI device session.

    OpenNI applies the device's factory depth-to-color calibration. The saved
    depth image therefore uses the color optical geometry; no identity
    extrinsic transform is assumed by this function.
    """
    ensure_primesense_import_path()
    from primesense import openni2
    from primesense import _openni2 as c_api

    openni2.initialize("/usr/lib/aarch64-linux-gnu")
    device = None
    color_stream = None
    depth_stream = None
    color_started = False
    depth_started = False
    try:
        device = openni2.Device.open_any()
        try:
            color_stream = device.create_color_stream()
        except Exception as exc:
            raise RuntimeError(f"color stream is unavailable for synchronized RGB-D capture: {exc}") from exc
        try:
            depth_stream = device.create_depth_stream()
        except Exception as exc:
            raise RuntimeError(f"depth stream is unreadable for synchronized RGB-D capture: {exc}") from exc
        color_stream.set_video_mode(
            openni2.VideoMode(
                pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_RGB888,
                resolutionX=color_width,
                resolutionY=color_height,
                fps=color_fps,
            )
        )
        try:
            depth_stream.set_video_mode(
                openni2.VideoMode(
                    pixelFormat=c_api.OniPixelFormat.ONI_PIXEL_FORMAT_DEPTH_1_MM,
                    resolutionX=depth_width,
                    resolutionY=depth_height,
                    fps=depth_fps,
                )
            )
        except Exception as exc:
            raise RuntimeError(f"depth stream mode is unavailable for synchronized RGB-D capture: {exc}") from exc

        registration_mode = openni2.IMAGE_REGISTRATION_DEPTH_TO_COLOR
        if not device.is_image_registration_mode_supported(registration_mode):
            raise RuntimeError("depth-to-color registration is not supported by this OpenNI device")
        device.set_image_registration_mode(registration_mode)
        set_sync = getattr(device, "set_depth_color_sync_enabled", None)
        if not callable(set_sync):
            raise RuntimeError("OpenNI device does not expose depth/color synchronization control")
        try:
            set_sync(True)
        except Exception as exc:
            raise RuntimeError(f"OpenNI depth/color synchronization could not be enabled: {exc}") from exc

        try:
            depth_stream.start()
        except Exception as exc:
            raise RuntimeError(f"depth stream is unreadable for synchronized RGB-D capture: {exc}") from exc
        depth_started = True
        color_stream.start()
        color_started = True
        color_frame, depth_frame, sync_metadata = _acquire_synchronized_pair(
            openni2,
            color_stream,
            depth_stream,
            warmup_pairs=warmup,
            max_sync_delta_ms=max_sync_delta_ms,
            timeout_ms=capture_timeout_ms,
        )

        color = np.frombuffer(color_frame.get_buffer_as_uint8(), dtype=np.uint8).reshape(
            color_frame.height, color_frame.width, 3
        )
        depth = np.frombuffer(depth_frame.get_buffer_as_uint16(), dtype=np.uint16).reshape(
            depth_frame.height, depth_frame.width
        )
        gray = normalize_depth_to_gray8(depth, min_mm=min_mm, max_mm=max_mm)
        visible = np.where(depth > 0, 256 - gray.astype(np.uint16), 0).astype(np.uint8)
        points = depth_to_world_points(depth, openni2.convert_depth_to_world, depth_stream=depth_stream)

        rgb_path.parent.mkdir(parents=True, exist_ok=True)
        depth_path.parent.mkdir(parents=True, exist_ok=True)
        depth_raw_path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(color.copy(), mode="RGB").save(rgb_path)
        Image.fromarray(visible, mode="L").save(depth_path)
        Image.fromarray(depth.copy()).save(depth_raw_path)
        write_ascii_ply(points, ply_path)

        valid_pixels = int(np.count_nonzero(depth))
        total_pixels = int(depth.size)
        return {
            "points": int(len(points)),
            "width": int(depth_frame.width),
            "height": int(depth_frame.height),
            "source": "formal_synchronized",
            "synchronized": True,
            "registration": "depth_to_color_openni",
            "coordinate_frame": "depth_registered_to_color_optical_frame",
            "extrinsics": "OpenNI device factory depth-to-color calibration",
            "roi_depth_scope": "registered_depth_frame",
            "roi_depth_valid_pixels": valid_pixels,
            "roi_depth_total_pixels": total_pixels,
            "roi_depth_valid_ratio": valid_pixels / total_pixels if total_pixels else 0.0,
            **sync_metadata,
        }
    finally:
        if color_started:
            color_stream.stop()
        if depth_started:
            depth_stream.stop()
        if color_stream is not None:
            color_stream.close()
        if depth_stream is not None:
            depth_stream.close()
        close_device = getattr(device, "close", None)
        if callable(close_device):
            close_device()
        openni2.unload()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Capture one Xtion RGB/depth/PLY set.")
    parser.add_argument("--rgb", type=Path, default=Path("rgb_000.png"))
    parser.add_argument("--depth", type=Path, default=Path("depth_000.png"))
    parser.add_argument("--depth-raw", type=Path, default=Path("depth_raw_000.tiff"))
    parser.add_argument("--ply", type=Path, default=Path("capture_000.ply"))
    parser.add_argument("--color-width", type=int, default=640)
    parser.add_argument("--color-height", type=int, default=480)
    parser.add_argument("--color-fps", type=int, default=15)
    parser.add_argument("--depth-width", type=int, default=640)
    parser.add_argument("--depth-height", type=int, default=480)
    parser.add_argument("--depth-fps", type=int, default=30)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--max-sync-delta-ms", type=float, default=50.0)
    parser.add_argument("--capture-timeout-ms", type=int, default=15000)
    parser.add_argument("--json", action="store_true", help="Print capture statistics as JSON.")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    stats = capture_rgb_depth_ply(
        rgb_path=args.rgb,
        depth_path=args.depth,
        depth_raw_path=args.depth_raw,
        ply_path=args.ply,
        color_width=args.color_width,
        color_height=args.color_height,
        depth_width=args.depth_width,
        depth_height=args.depth_height,
        color_fps=args.color_fps,
        depth_fps=args.depth_fps,
        warmup=args.warmup,
        max_sync_delta_ms=args.max_sync_delta_ms,
        capture_timeout_ms=args.capture_timeout_ms,
    )
    if args.json:
        print(json.dumps(stats, ensure_ascii=False))
    else:
        print(f"rgb={args.rgb}")
        print(f"depth={args.depth}")
        print(f"depth_raw={args.depth_raw}")
        print(f"ply={args.ply}")
        print(f"points={stats['points']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
