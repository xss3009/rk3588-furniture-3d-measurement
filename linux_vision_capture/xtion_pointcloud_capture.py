#!/usr/bin/env python3
"""Capture ASUS Xtion depth frames as millimetre point clouds."""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import site
import sys
import math
import time
from typing import Any, Callable, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw

from turntable_calibration import load_turntable_roi
from xtion_depth_view import normalize_depth_to_gray8

DepthConverter = Callable[[object, float, float, float], Tuple[float, float, float]]
WorldProjector = Callable[[object, float, float, float], Tuple[float, float, float]]

DEFAULT_TURNTABLE_ROI_PATH = Path(__file__).with_name("turntable_roi.json")
ROI_PROJECTION_SAMPLES = 72
MINIMUM_ROI_MASK_PIXELS = 64
OPENNI_DEPTH_WORLD_FRAME = "openni_depth_camera_world_mm"
DEPTH_SCALE_MM_PER_UNIT = 1.0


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


def depth_to_world_grid(
    depth_mm: np.ndarray,
    converter: DepthConverter,
    *,
    depth_stream: object,
) -> np.ndarray:
    """Convert a depth image to a dense HxWx3 world-point array.

    Invalid depth pixels remain NaN so downstream training and measurement
    code can distinguish missing samples from a real point at the origin.
    """
    depth = np.asarray(depth_mm)
    if depth.ndim != 2:
        raise ValueError("depth_mm must be a 2D array")

    grid = np.full(depth.shape + (3,), np.nan, dtype=np.float32)
    ys, xs = np.nonzero(depth > 0)
    for x, y in zip(xs, ys):
        z = float(depth[y, x])
        converted = np.asarray(
            converter(depth_stream, float(x), float(y), z),
            dtype=np.float32,
        )
        if converted.shape != (3,) or not np.isfinite(converted).all():
            raise ValueError("depth converter returned non-finite world coordinates")
        grid[y, x] = converted
    return grid


def _convex_hull(points: np.ndarray) -> list[tuple[float, float]]:
    unique = sorted({(float(point[0]), float(point[1])) for point in points})
    if len(unique) <= 1:
        return unique

    def cross(
        origin: tuple[float, float],
        first: tuple[float, float],
        second: tuple[float, float],
    ) -> float:
        return (first[0] - origin[0]) * (second[1] - origin[1]) - (
            first[1] - origin[1]
        ) * (second[0] - origin[0])

    lower: list[tuple[float, float]] = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)

    upper: list[tuple[float, float]] = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def _roi_projection_result(
    *,
    mask: np.ndarray | None,
    available: bool,
    reason: str | None,
    evidence: dict[str, Any],
) -> dict[str, Any]:
    evidence["rejection_reason"] = reason
    return {
        "mask": mask,
        "available": available,
        "reason": reason,
        "source": "turntable_roi_calibration",
        "evidence": evidence,
    }


def build_turntable_roi_projection_mask(
    *,
    image_shape: tuple[int, int],
    calibration_path: Path,
    projector: WorldProjector | None,
    depth_stream: object,
    minimum_mask_pixels: int = MINIMUM_ROI_MASK_PIXELS,
) -> dict[str, Any]:
    """Project the validated 250 mm turntable cylinder into a depth-image mask."""
    height, width = image_shape
    evidence: dict[str, Any] = {
        "calibration_path": str(calibration_path),
        "calibration_sha256": None,
        "frame_shape": [int(height), int(width)],
        "minimum_mask_pixels": int(minimum_mask_pixels),
        "calibration_valid": False,
        "projection_available": False,
        "projection_inside_frame": None,
        "mask_area_valid": False,
        "mask_pixels": 0,
        "projected_pixel_count": 0,
        "depth_valid_count": 0,
        "deprojection_valid_count": 0,
        "cylinder_valid_count": 0,
        "ratio_denominator": 0,
        "ratio_denominator_field": "projected_pixel_count",
        "rejected_pixel_counts": {
            "invalid_depth": 0,
            "invalid_world_point": 0,
            "outside_finite_cylinder": 0,
        },
        "rejection_reason": None,
    }
    if height <= 0 or width <= 0:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason=f"invalid_frame_shape: {height}x{width}",
            evidence=evidence,
        )
    if minimum_mask_pixels <= 0:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason="invalid_minimum_mask_pixels: must be positive",
            evidence=evidence,
        )

    if not calibration_path.is_file():
        return _roi_projection_result(
            mask=None,
            available=False,
            reason=f"calibration_unavailable: file does not exist: {calibration_path}",
            evidence=evidence,
        )
    try:
        evidence["calibration_sha256"] = hashlib.sha256(
            calibration_path.read_bytes()
        ).hexdigest()
    except OSError as exc:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason=f"calibration_unavailable: cannot read {calibration_path}: {exc}",
            evidence=evidence,
        )
    try:
        calibration = load_turntable_roi(calibration_path)
    except ValueError as exc:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason=f"calibration_invalid: {exc}",
            evidence=evidence,
        )

    evidence.update(
        {
            "schema": "turntable_roi",
            "schema_version": int(calibration.version),
            "diameter_mm": float(calibration.roi.diameter_mm),
            "radius_mm": float(calibration.roi.radius_mm),
            "effective_radius_mm": float(calibration.roi.effective_radius_mm),
            "height_range_mm": [
                float(calibration.roi.min_height_mm),
                float(calibration.roi.max_height_mm),
            ],
            "axis_point_mm": [float(value) for value in calibration.axis.point_mm],
            "axis_direction": [float(value) for value in calibration.axis.direction],
            "calibration_units": "mm",
            "calibration_coordinate_frame": OPENNI_DEPTH_WORLD_FRAME,
            "projection_geometry": "calibrated_cylindrical_roi",
            "calibration_valid": True,
        }
    )
    if not callable(projector):
        return _roi_projection_result(
            mask=None,
            available=False,
            reason="projection_unavailable: OpenNI world-to-depth converter is unavailable",
            evidence=evidence,
        )

    axis_point = np.asarray(calibration.axis.point_mm, dtype=np.float64)
    axis_direction = np.asarray(calibration.axis.direction, dtype=np.float64)
    reference = np.zeros(3, dtype=np.float64)
    reference[int(np.argmin(np.abs(axis_direction)))] = 1.0
    radial_first = np.cross(axis_direction, reference)
    radial_norm = float(np.linalg.norm(radial_first))
    if not math.isfinite(radial_norm) or radial_norm <= 1e-12:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason="calibration_invalid: cannot construct turntable radial basis",
            evidence=evidence,
        )
    radial_first /= radial_norm
    radial_second = np.cross(axis_direction, radial_first)

    angles = np.linspace(0.0, 2.0 * math.pi, ROI_PROJECTION_SAMPLES, endpoint=False)
    projected: list[tuple[float, float]] = []
    try:
        for roi_height in (calibration.roi.min_height_mm, calibration.roi.max_height_mm):
            ring_center = axis_point + axis_direction * roi_height
            for angle in angles:
                radial = math.cos(float(angle)) * radial_first + math.sin(float(angle)) * radial_second
                world = ring_center + calibration.roi.effective_radius_mm * radial
                converted = np.asarray(
                    projector(
                        depth_stream,
                        float(world[0]),
                        float(world[1]),
                        float(world[2]),
                    ),
                    dtype=np.float64,
                )
                if converted.shape != (3,) or not np.isfinite(converted).all() or converted[2] <= 0.0:
                    raise ValueError("converter returned invalid projected coordinates")
                projected.append((float(converted[0]), float(converted[1])))
    except Exception as exc:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason=f"projection_unavailable: {exc}",
            evidence=evidence,
        )

    projected_array = np.asarray(projected, dtype=np.float64)
    evidence["projection_available"] = True
    bounds = [
        float(np.min(projected_array[:, 0])),
        float(np.min(projected_array[:, 1])),
        float(np.max(projected_array[:, 0])),
        float(np.max(projected_array[:, 1])),
    ]
    inside_frame = (
        bounds[0] >= 0.0
        and bounds[1] >= 0.0
        and bounds[2] <= float(width - 1)
        and bounds[3] <= float(height - 1)
    )
    hull = _convex_hull(projected_array)
    evidence.update(
        {
            "projection_sample_count": len(projected),
            "polygon_vertex_count": len(hull),
            "projected_bounds_xyxy": bounds,
            "projection_inside_frame": bool(inside_frame),
        }
    )
    if not inside_frame:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason=(
                "projection_out_of_frame: projected bounds "
                f"{bounds} exceed {width}x{height}"
            ),
            evidence=evidence,
        )
    if len(hull) < 3:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason="projected_area_too_small: projection has fewer than three polygon vertices",
            evidence=evidence,
        )

    mask_image = Image.new("1", (width, height), 0)
    ImageDraw.Draw(mask_image).polygon(hull, fill=1)
    mask = np.asarray(mask_image, dtype=bool)
    mask_pixels = int(np.count_nonzero(mask))
    evidence["mask_pixels"] = mask_pixels
    evidence["projected_pixel_count"] = mask_pixels
    evidence["ratio_denominator"] = mask_pixels
    if mask_pixels < minimum_mask_pixels:
        return _roi_projection_result(
            mask=None,
            available=False,
            reason=(
                f"projected_area_too_small: {mask_pixels} pixels is below "
                f"minimum {minimum_mask_pixels}"
            ),
            evidence=evidence,
        )
    evidence["mask_area_valid"] = True
    return _roi_projection_result(
        mask=mask,
        available=True,
        reason=None,
        evidence=evidence,
    )


def evaluate_roi_depth_quality(
    depth_mm: np.ndarray,
    projection: dict[str, Any],
    *,
    world_points_mm: np.ndarray | None = None,
    depth_scale_mm_per_unit: float | None = None,
    world_points_coordinate_frame: str | None = None,
) -> dict[str, Any]:
    """Return fail-closed finite-cylinder depth quality fields."""
    evidence = projection["evidence"]
    result = {
        "roi_depth_scope": "turntable_roi_projection",
        "roi_depth_source": projection["source"],
        "roi_depth_available": bool(projection["available"]),
        "roi_depth_unavailable_reason": projection["reason"],
        "roi_depth_evidence": evidence,
        "roi_depth_valid_pixels": 0,
        "roi_depth_total_pixels": int(evidence.get("projected_pixel_count", 0)),
        "roi_depth_valid_ratio": None,
    }

    def unavailable(reason: str) -> dict[str, Any]:
        result["roi_depth_available"] = False
        result["roi_depth_unavailable_reason"] = reason
        evidence["rejection_reason"] = reason
        return result

    if not projection["available"]:
        return result

    depth = np.asarray(depth_mm)
    mask = np.asarray(projection["mask"], dtype=bool)
    if depth.ndim != 2 or mask.shape != depth.shape:
        return unavailable(
            f"mask_shape_mismatch: mask {list(mask.shape)} depth {list(depth.shape)}"
        )

    projected_pixel_count = int(np.count_nonzero(mask))
    depth_valid_mask = mask & np.isfinite(depth) & (depth > 0)
    depth_valid_count = int(np.count_nonzero(depth_valid_mask))
    evidence.update(
        {
            "projected_pixel_count": projected_pixel_count,
            "depth_valid_count": depth_valid_count,
            "deprojection_valid_count": 0,
            "cylinder_valid_count": 0,
            "ratio_denominator": projected_pixel_count,
            "ratio_denominator_field": "projected_pixel_count",
            "depth_units": "mm",
            "world_points_units": "mm",
            "world_points_coordinate_frame": world_points_coordinate_frame,
            "cylinder_membership_formula": (
                "h=dot(p-axis_point,axis_direction); "
                "min_height_mm<=h<=max_height_mm and "
                "norm((p-axis_point)-h*axis_direction)<=effective_radius_mm"
            ),
        }
    )
    evidence["rejected_pixel_counts"].update(
        {
            "invalid_depth": projected_pixel_count - depth_valid_count,
            "invalid_world_point": 0,
            "outside_finite_cylinder": 0,
        }
    )
    result["roi_depth_total_pixels"] = projected_pixel_count

    try:
        if isinstance(depth_scale_mm_per_unit, bool):
            raise TypeError
        depth_scale = float(depth_scale_mm_per_unit)
    except (TypeError, ValueError):
        depth_scale = math.nan
    evidence["depth_scale_mm_per_unit"] = (
        depth_scale if math.isfinite(depth_scale) else None
    )
    if not math.isfinite(depth_scale) or depth_scale <= 0.0:
        return unavailable(
            "depth_scale_invalid: depth scale must be finite and positive "
            f"millimetres per unit, got {depth_scale_mm_per_unit!r}"
        )
    if not math.isclose(
        depth_scale,
        DEPTH_SCALE_MM_PER_UNIT,
        rel_tol=0.0,
        abs_tol=1e-12,
    ):
        return unavailable(
            "depth_scale_mismatch: DEPTH_1_MM and turntable calibration require "
            f"1.0 mm per unit, got {depth_scale:g}"
        )

    calibration_coordinate_frame = evidence.get("calibration_coordinate_frame")
    if not isinstance(calibration_coordinate_frame, str) or not calibration_coordinate_frame:
        return unavailable(
            "calibration_coordinate_frame_unavailable: turntable calibration frame is missing"
        )
    if not isinstance(world_points_coordinate_frame, str) or not world_points_coordinate_frame:
        return unavailable(
            "camera_coordinate_frame_unavailable: deprojected point frame is missing"
        )
    if world_points_coordinate_frame != calibration_coordinate_frame:
        return unavailable(
            "coordinate_frame_mismatch: deprojected points use "
            f"{world_points_coordinate_frame!r}, calibration uses "
            f"{calibration_coordinate_frame!r}"
        )

    if world_points_mm is None:
        return unavailable(
            "camera_intrinsics_unavailable: OpenNI depth-to-world deprojection is unavailable"
        )
    world_points = np.asarray(world_points_mm)
    expected_world_shape = depth.shape + (3,)
    if world_points.shape != expected_world_shape:
        return unavailable(
            "deprojection_shape_mismatch: world points "
            f"{list(world_points.shape)} expected {list(expected_world_shape)}"
        )

    world_finite_mask = np.all(np.isfinite(world_points), axis=2)
    deprojection_valid_mask = depth_valid_mask & world_finite_mask
    deprojection_valid_count = int(np.count_nonzero(deprojection_valid_mask))
    evidence["deprojection_valid_count"] = deprojection_valid_count
    evidence["rejected_pixel_counts"]["invalid_world_point"] = (
        depth_valid_count - deprojection_valid_count
    )

    try:
        axis_point = np.asarray(evidence["axis_point_mm"], dtype=np.float64)
        axis_direction = np.asarray(evidence["axis_direction"], dtype=np.float64)
        min_height, max_height = (
            float(value) for value in evidence["height_range_mm"]
        )
        effective_radius = float(evidence["effective_radius_mm"])
    except (KeyError, TypeError, ValueError) as exc:
        return unavailable(f"calibration_geometry_unavailable: {exc}")
    if (
        axis_point.shape != (3,)
        or axis_direction.shape != (3,)
        or not np.isfinite(axis_point).all()
        or not np.isfinite(axis_direction).all()
        or not math.isfinite(min_height)
        or not math.isfinite(max_height)
        or not math.isfinite(effective_radius)
        or effective_radius <= 0.0
    ):
        return unavailable(
            "calibration_geometry_unavailable: finite cylinder geometry is invalid"
        )

    candidate_points = world_points[deprojection_valid_mask].astype(
        np.float64,
        copy=False,
    )
    offsets = candidate_points - axis_point
    axial_heights = offsets @ axis_direction
    radial_offsets = offsets - axial_heights[:, np.newaxis] * axis_direction
    radial_squared = np.einsum("ij,ij->i", radial_offsets, radial_offsets)
    inside_cylinder = (
        (axial_heights >= min_height)
        & (axial_heights <= max_height)
        & (radial_squared <= effective_radius * effective_radius)
    )
    cylinder_valid_count = int(np.count_nonzero(inside_cylinder))
    evidence["cylinder_valid_count"] = cylinder_valid_count
    evidence["rejected_pixel_counts"]["outside_finite_cylinder"] = (
        deprojection_valid_count - cylinder_valid_count
    )
    evidence["rejection_reason"] = None
    result["roi_depth_valid_pixels"] = cylinder_valid_count
    result["roi_depth_valid_ratio"] = (
        cylinder_valid_count / projected_pixel_count
        if projected_pixel_count
        else None
    )
    return result


def _apply_color_exposure(color_stream: object, exposure: object) -> None:
    """Apply one explicit exposure group through the OpenNI camera settings."""
    settings = getattr(color_stream, "camera", None)
    if settings is None:
        settings_getter = getattr(color_stream, "get_camera_settings", None)
        if callable(settings_getter):
            settings = settings_getter()
    if settings is None:
        raise RuntimeError("OpenNI color camera settings are unavailable")

    if isinstance(exposure, dict):
        auto = exposure.get("auto")
        value = exposure.get("value")
    elif isinstance(exposure, str) and exposure.strip().lower() == "auto":
        auto = True
        value = None
    else:
        auto = False
        value = exposure

    auto_setter = getattr(settings, "set_auto_exposure", None)
    if not callable(auto_setter):
        auto_setter = getattr(settings, "set_auto_exposure_enabled", None)
    if auto is not None:
        if not callable(auto_setter):
            raise RuntimeError("OpenNI color settings do not support auto-exposure control")
        auto_setter(bool(auto))
    if value is not None:
        if isinstance(value, bool):
            raise ValueError("exposure value must be numeric or 'auto'")
        try:
            numeric = int(value)
        except (TypeError, ValueError) as exc:
            raise ValueError("exposure value must be an integer or 'auto'") from exc
        if numeric < 0:
            raise ValueError("exposure value must be non-negative")
        setter = getattr(settings, "set_exposure", None)
        if not callable(setter):
            raise RuntimeError("OpenNI color settings do not support manual exposure")
        setter(numeric)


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
    dense_npz_path: Path | None = None,
    exposure: object | None = None,
    turntable_roi_path: Path | None = None,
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

        if exposure is not None:
            _apply_color_exposure(color_stream, exposure)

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
        world_points_mm = depth_to_world_grid(
            depth,
            openni2.convert_depth_to_world,
            depth_stream=depth_stream,
        )
        points = world_points_mm[np.all(np.isfinite(world_points_mm), axis=2)]
        roi_path = DEFAULT_TURNTABLE_ROI_PATH if turntable_roi_path is None else Path(turntable_roi_path)
        roi_projection = build_turntable_roi_projection_mask(
            image_shape=depth.shape,
            calibration_path=roi_path,
            projector=getattr(openni2, "convert_world_to_depth", None),
            depth_stream=depth_stream,
        )
        roi_depth_quality = evaluate_roi_depth_quality(
            depth,
            roi_projection,
            world_points_mm=world_points_mm,
            depth_scale_mm_per_unit=DEPTH_SCALE_MM_PER_UNIT,
            world_points_coordinate_frame=OPENNI_DEPTH_WORLD_FRAME,
        )

        rgb_path.parent.mkdir(parents=True, exist_ok=True)
        depth_path.parent.mkdir(parents=True, exist_ok=True)
        depth_raw_path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(color.copy(), mode="RGB").save(rgb_path)
        Image.fromarray(visible, mode="L").save(depth_path)
        Image.fromarray(depth.copy()).save(depth_raw_path)
        write_ascii_ply(points, ply_path)
        if dense_npz_path is not None:
            dense_npz_path.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(
                dense_npz_path,
                depth_mm=depth.astype(np.float32, copy=False),
                world_points_mm=world_points_mm,
            )

        return {
            "points": int(len(points)),
            "width": int(depth_frame.width),
            "height": int(depth_frame.height),
            "source": "formal_synchronized",
            "synchronized": True,
            "registration": "depth_to_color_openni",
            "coordinate_frame": "depth_registered_to_color_optical_frame",
            "extrinsics": "OpenNI device factory depth-to-color calibration",
            **roi_depth_quality,
            "dense_npz_path": str(dense_npz_path) if dense_npz_path is not None else None,
            "dense_depth_shape": list(depth.shape),
            "world_points_shape": list(world_points_mm.shape),
            "world_points_units": "mm",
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
    parser.add_argument("--dense-npz", type=Path, default=None)
    parser.add_argument("--exposure", default=None, help="Manual exposure integer, auto, or JSON object.")
    parser.add_argument("--turntable-roi", type=Path, default=DEFAULT_TURNTABLE_ROI_PATH)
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
    exposure = None
    if args.exposure is not None:
        try:
            exposure = json.loads(args.exposure)
        except json.JSONDecodeError:
            exposure = args.exposure
    stats = capture_rgb_depth_ply(
        rgb_path=args.rgb,
        depth_path=args.depth,
        depth_raw_path=args.depth_raw,
        ply_path=args.ply,
        dense_npz_path=args.dense_npz,
        exposure=exposure,
        turntable_roi_path=args.turntable_roi,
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
