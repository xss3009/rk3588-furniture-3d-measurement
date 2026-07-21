#!/usr/bin/env python3
"""
Turntable point-cloud cleanup and merge helper.

The calibrated turntable axis may have any 3D orientation. Legacy X/Z-center
functions remain available and map to a Y-axis turntable. PLY units are mm.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Sequence

import numpy as np
from PIL import Image

from turntable_calibration import load_turntable_roi


ROI_RADIUS_MM = 125.0
ROI_EDGE_MARGIN_MM = 3.0
ROI_MIN_HEIGHT_MM = 5.0
ROI_MAX_HEIGHT_MM = 400.0
COORDINATE_FRAME = "turntable_upright_xyz_mm"
AXIS_MAPPING = {"length": "X", "width": "Z", "height": "Y"}
FOREGROUND_MIN_DEPTH_COVERAGE = 0.002
FOREGROUND_MAX_DEPTH_COVERAGE = 0.75
FOREGROUND_MAX_EDGE_COVERAGE = 0.5
FOREGROUND_MIN_POINTS = 200
FOREGROUND_MIN_OBJECT_HEIGHT_MM = 5.0
FOREGROUND_MIN_RADIAL_SPAN_MM = 5.0
REGISTRATION_OVERLAP_DISTANCE_MM = 5.0
REGISTRATION_MIN_OVERLAP = 0.2
REGISTRATION_MAX_RMSE_MM = 3.0
REGISTRATION_GEOMETRY_MAX_RMSE_MM = 4.0
REGISTRATION_MAX_SAMPLE_POINTS = 4000
REGISTRATION_PAIR_MAX_SAMPLE_POINTS = 1000
REGISTRATION_MIN_PAIR_OVERLAP = 0.05
BASE_PLANE_CLEARANCE_MM = 5.0
BASE_PLANE_MIN_POINTS = 6
BASE_PLANE_MIN_OUTER_SUPPORT_FRACTION = 0.7
BASE_PLANE_MAX_RESIDUAL_MM = 2.5
BASE_PLANE_NOISY_MIN_POINTS = 100
BASE_PLANE_CALIBRATION_BAND_MM = 20.0
FOREGROUND_COMPONENT_RADIUS_MM = 2.5
FOREGROUND_COMPONENT_MIN_NEIGHBORS = 8
FOREGROUND_COMPONENT_MIN_POINTS = 200
FOREGROUND_COMPONENT_MIN_FRACTION = 0.6
FOREGROUND_COMPONENT_FRAGMENT_MIN_POINTS = 20
FOREGROUND_COMPONENT_HORIZONTAL_SUPPORT_MM = 2.5
WARP_MAX_PLANE_TILT_DEG = 10.0
HORIZONTAL_BOUNDS_PERCENTILE = 0.05
ANGLE_SIGN_MIN_OVERLAP_GAIN = 0.10
ANGLE_SIGN_MIN_RMSE_GAIN_MM = 0.50
ANGLE_SIGN_OVERLAP_TOLERANCE = 0.02
ANGLE_SIGN_RMSE_TOLERANCE_MM = 0.10
GEOMETRY_DEBUG_SUFFIX = "_geometry_debug"


def _points_array(points: np.ndarray) -> np.ndarray:
    pts = np.asarray(points)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("points must be an Nx3 array")
    return pts


def _vector3(value: Sequence[float], name: str) -> np.ndarray:
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must contain three finite numbers")
    return vector


def canonicalize_horizontal_axes(
    points: np.ndarray,
    *,
    percentile: float = HORIZONTAL_BOUNDS_PERCENTILE,
) -> tuple[np.ndarray, dict[str, object]]:
    """Rotate upright points by 90 degrees when Z is the longer horizontal axis."""
    pts = _points_array(points).astype(float, copy=False)
    q = float(percentile)
    if not math.isfinite(q) or q < 0.0 or q >= 50.0:
        raise ValueError("percentile must be finite and in [0, 50)")
    lower = q
    upper = 100.0 - q
    x_bounds = np.percentile(pts[:, 0], [lower, upper])
    z_bounds = np.percentile(pts[:, 2], [lower, upper])
    x_span = float(x_bounds[1] - x_bounds[0])
    z_span = float(z_bounds[1] - z_bounds[0])
    swapped = z_span > x_span
    aligned = pts.copy()
    if swapped:
        aligned[:, 0] = pts[:, 2]
        aligned[:, 2] = -pts[:, 0]
    return aligned, {
        "method": "major-horizontal-axis-to-x",
        "percentile": q,
        "swapped": swapped,
        "rotation_about_y_deg": 90.0 if swapped else 0.0,
        "input_x_span_mm": round(x_span, 3),
        "input_z_span_mm": round(z_span, 3),
    }


def _axis(
    axis_point_mm: Sequence[float],
    axis_direction: Sequence[float],
) -> tuple[np.ndarray, np.ndarray]:
    point = _vector3(axis_point_mm, "axis_point_mm")
    direction = _vector3(axis_direction, "axis_direction")
    norm = float(np.linalg.norm(direction))
    if norm <= 1e-12:
        raise ValueError("axis_direction must be non-zero")
    return point, direction / norm


def _angle_sign(value: int | float) -> int:
    if isinstance(value, bool) or float(value) not in (-1.0, 1.0):
        raise ValueError("angle_sign must be -1 or 1")
    return int(value)


def crop_cylindrical_roi(
    points: np.ndarray,
    *,
    axis_point_mm: Sequence[float],
    axis_direction: Sequence[float],
    radius_mm: float = ROI_RADIUS_MM,
    margin_mm: float = ROI_EDGE_MARGIN_MM,
    min_height_mm: float | None = ROI_MIN_HEIGHT_MM,
    max_height_mm: float | None = ROI_MAX_HEIGHT_MM,
) -> np.ndarray:
    """Keep points inside a finite cylinder around an arbitrary 3D axis."""
    pts = _points_array(points)
    axis_point, axis_unit = _axis(axis_point_mm, axis_direction)
    relative = pts.astype(float, copy=False) - axis_point
    axial_distance = relative @ axis_unit
    radial = relative - axial_distance[:, None] * axis_unit

    if float(radius_mm) <= 0.0:
        mask = np.ones(len(pts), dtype=bool)
    else:
        effective_radius = max(float(radius_mm) - float(margin_mm), 0.0)
        radial_distance_squared = np.einsum("ij,ij->i", radial, radial)
        mask = radial_distance_squared <= effective_radius * effective_radius
    if min_height_mm is not None:
        mask &= axial_distance >= float(min_height_mm) - 1e-9
    if max_height_mm is not None:
        mask &= axial_distance <= float(max_height_mm) + 1e-9
    return pts[mask]


def rotate_points_about_axis(
    points: np.ndarray,
    *,
    angle_deg: float,
    axis_point_mm: Sequence[float],
    axis_direction: Sequence[float],
) -> np.ndarray:
    """Rotate Nx3 points around an arbitrary axis using Rodrigues' formula."""
    pts = _points_array(points)
    axis_point, axis_unit = _axis(axis_point_mm, axis_direction)
    relative = pts.astype(float, copy=False) - axis_point
    rotation = _rotation_matrix(axis_unit, angle_deg)
    return relative @ rotation.T + axis_point


def _rotation_matrix(axis_unit: np.ndarray, angle_deg: float) -> np.ndarray:
    theta = math.radians(float(angle_deg))
    x, y, z = axis_unit
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(theta) * skew + (1.0 - math.cos(theta)) * (skew @ skew)


def _axis_alignment_rotation(axis_unit: np.ndarray) -> np.ndarray:
    target = np.array([0.0, 1.0, 0.0])
    dot = float(np.clip(np.dot(axis_unit, target), -1.0, 1.0))
    if dot >= 1.0 - 1e-12:
        return np.eye(3)
    if dot <= -1.0 + 1e-12:
        return np.diag([1.0, -1.0, -1.0])
    cross = np.cross(axis_unit, target)
    skew = np.array(
        [
            [0.0, -cross[2], cross[1]],
            [cross[2], 0.0, -cross[0]],
            [-cross[1], cross[0], 0.0],
        ]
    )
    return np.eye(3) + skew + (skew @ skew) / (1.0 + dot)


def align_points_to_axis_frame(
    points: np.ndarray,
    *,
    axis_point_mm: Sequence[float],
    axis_direction: Sequence[float],
) -> np.ndarray:
    """Translate the turntable center to the origin and align its axis to +Y."""
    pts = _points_array(points).astype(float, copy=False)
    axis_point, axis_unit = _axis(axis_point_mm, axis_direction)
    rotation = _axis_alignment_rotation(axis_unit)
    return (pts - axis_point) @ rotation.T


def remove_turntable_base_plane(
    points_upright: np.ndarray,
    *,
    clearance_mm: float = BASE_PLANE_CLEARANCE_MM,
    reference_radius_mm: float | None = None,
    reference_points_upright: np.ndarray | None = None,
) -> tuple[np.ndarray, dict[str, object]]:
    """Remove a calibrated, spatially supported low plane from upright points."""
    pts = _points_array(points_upright).astype(float, copy=False)
    reference = (
        pts
        if reference_points_upright is None
        else _points_array(reference_points_upright).astype(float, copy=False)
    )
    clearance = float(clearance_mm)
    if not math.isfinite(clearance) or clearance < 0.0:
        raise ValueError("clearance_mm must be finite and non-negative")

    finite = np.all(np.isfinite(pts), axis=1)
    finite_points = pts[finite]
    finite_reference = reference[np.all(np.isfinite(reference), axis=1)]
    evidence: dict[str, object] = {
        "source_frame": COORDINATE_FRAME,
        "method": "calibrated-outer-ring-reference-plane",
        "available": False,
        "reason": "",
        "plane_y_mm": None,
        "clearance_mm": clearance,
        "reference_radius_mm": reference_radius_mm,
        "reference_points": int(len(finite_reference)),
        "points_before": int(len(pts)),
        "points_removed": 0,
        "points_after": int(len(pts)),
    }

    if reference_radius_mm is None:
        evidence["reason"] = "reference_plane_radius_required"
        return pts, evidence
    reference_radius = float(reference_radius_mm)
    if not math.isfinite(reference_radius) or reference_radius <= 0.0:
        evidence["reason"] = "reference_plane_radius_invalid"
        return pts, evidence
    evidence["reference_radius_mm"] = reference_radius

    if len(finite_reference) < BASE_PLANE_MIN_POINTS:
        evidence["reason"] = "insufficient_reference_plane_points"
        return pts, evidence

    minimum_support_radius = reference_radius * BASE_PLANE_MIN_OUTER_SUPPORT_FRACTION
    radial_mm = np.hypot(finite_reference[:, 0], finite_reference[:, 2])
    calibration_band = max(BASE_PLANE_CALIBRATION_BAND_MM, clearance * 4.0)
    near_calibrated_plane = np.abs(finite_reference[:, 1]) <= calibration_band
    outer_ring = (
        near_calibrated_plane
        & (radial_mm >= minimum_support_radius)
        & (radial_mm <= reference_radius + 1e-9)
    )
    candidates = finite_reference[outer_ring]
    candidate_source = "outer_ring"
    if len(candidates) < BASE_PLANE_MIN_POINTS:
        candidates = finite_reference[near_calibrated_plane]
        candidate_source = "calibrated_band"
    if len(candidates) < BASE_PLANE_MIN_POINTS:
        low_count = max(3, int(math.ceil(len(finite_reference) * 0.5)))
        low_order = np.argsort(finite_reference[:, 1], kind="stable")[:low_count]
        candidates = finite_reference[low_order]
        candidate_source = "sparse_low_band_fallback"

    median_y = float(np.median(candidates[:, 1]))
    seed_half_width = max(BASE_PLANE_MAX_RESIDUAL_MM * 3.0, clearance * 1.5)
    fit_candidates = candidates[np.abs(candidates[:, 1] - median_y) <= seed_half_width]
    if len(fit_candidates) < BASE_PLANE_MIN_POINTS:
        fit_candidates = candidates

    evidence.update(
        {
            "candidate_source": candidate_source,
            "calibration_band_mm": calibration_band,
            "candidate_points_raw": int(len(candidates)),
            "seed_points": int(len(fit_candidates)),
        }
    )

    max_residual = max(0.5, clearance * 0.15)
    if len(finite_reference) >= BASE_PLANE_NOISY_MIN_POINTS:
        max_residual = max(max_residual, BASE_PLANE_MAX_RESIDUAL_MM)

    for _iteration in range(3):
        design = np.column_stack(
            (fit_candidates[:, 0], fit_candidates[:, 2], np.ones(len(fit_candidates)))
        )
        coefficients, _residuals, rank, _singular_values = np.linalg.lstsq(
            design,
            fit_candidates[:, 1],
            rcond=None,
        )
        if rank < 3:
            break
        fitted_plane_y = design @ coefficients
        fit_residuals = np.abs(fit_candidates[:, 1] - fitted_plane_y)
        if len(fit_candidates) < BASE_PLANE_NOISY_MIN_POINTS:
            break
        inliers = fit_residuals <= max_residual
        inlier_count = int(np.count_nonzero(inliers))
        minimum_inliers = max(
            BASE_PLANE_MIN_POINTS,
            int(math.ceil(len(fit_candidates) * 0.6)),
        )
        if inlier_count < minimum_inliers or inlier_count == len(fit_candidates):
            break
        fit_candidates = fit_candidates[inliers]

    design = np.column_stack(
        (fit_candidates[:, 0], fit_candidates[:, 2], np.ones(len(fit_candidates)))
    )
    coefficients, _residuals, rank, _singular_values = np.linalg.lstsq(
        design,
        fit_candidates[:, 1],
        rcond=None,
    )
    evidence["fit_inlier_points"] = int(len(fit_candidates))
    if rank < 3:
        evidence["reason"] = "reference_plane_span_too_small"
        return pts, evidence

    fitted_plane_y = design @ coefficients
    fit_residuals = np.abs(fit_candidates[:, 1] - fitted_plane_y)
    residual_p95 = float(np.percentile(fit_residuals, 95.0))
    if residual_p95 > max_residual:
        evidence["reason"] = "reference_plane_residual_too_large"
        evidence["fit_residual_p95_mm"] = residual_p95
        return pts, evidence

    support_radial_mm = np.hypot(fit_candidates[:, 0], fit_candidates[:, 2])
    support_radius_p95 = float(np.percentile(support_radial_mm, 95.0))
    evidence.update(
        {
            "candidate_points": int(len(fit_candidates)),
            "candidate_outer_radius_p95_mm": support_radius_p95,
            "minimum_outer_support_radius_mm": minimum_support_radius,
        }
    )
    if support_radius_p95 < minimum_support_radius:
        evidence["reason"] = "reference_plane_outer_support_too_small"
        return pts, evidence

    plane_y = finite_points[:, 0] * coefficients[0] + finite_points[:, 2] * coefficients[1] + coefficients[2]
    keep_finite = finite_points[:, 1] > plane_y + clearance
    keep = np.zeros(len(pts), dtype=bool)
    keep[np.flatnonzero(finite)] = keep_finite
    filtered = pts[keep]
    evidence.update(
        {
            "available": True,
            "plane_y_mm": float(coefficients[2]),
            "fit_residual_p95_mm": residual_p95,
            "points_removed": int(len(pts) - len(filtered)),
            "points_after": int(len(filtered)),
        }
    )
    return filtered, evidence


def keep_dominant_connected_foreground(
    points: np.ndarray,
    *,
    radius_mm: float = FOREGROUND_COMPONENT_RADIUS_MM,
    min_neighbors: int = FOREGROUND_COMPONENT_MIN_NEIGHBORS,
    min_points: int = FOREGROUND_COMPONENT_MIN_POINTS,
    min_fraction: float = FOREGROUND_COMPONENT_MIN_FRACTION,
    fragment_min_points: int = FOREGROUND_COMPONENT_FRAGMENT_MIN_POINTS,
    horizontal_support_mm: float = FOREGROUND_COMPONENT_HORIZONTAL_SUPPORT_MM,
) -> tuple[np.ndarray, dict[str, object]]:
    """Keep the dominant object plus supported fragments such as thin furniture legs."""
    pts = _points_array(points).astype(float, copy=False)
    radius = float(radius_mm)
    minimum_neighbors = int(min_neighbors)
    minimum_points = int(min_points)
    minimum_fraction = float(min_fraction)
    minimum_fragment_points = int(fragment_min_points)
    horizontal_support = float(horizontal_support_mm)
    if not math.isfinite(radius) or radius <= 0.0:
        raise ValueError("radius_mm must be finite and positive")
    if minimum_neighbors <= 0 or minimum_points <= 0 or minimum_fragment_points <= 0:
        raise ValueError("component point thresholds must be positive")
    if not math.isfinite(minimum_fraction) or not 0.0 < minimum_fraction <= 1.0:
        raise ValueError("min_fraction must be in (0, 1]")
    if not math.isfinite(horizontal_support) or horizontal_support <= 0.0:
        raise ValueError("horizontal_support_mm must be finite and positive")

    finite_mask = np.all(np.isfinite(pts), axis=1)
    finite = pts[finite_mask]
    evidence: dict[str, object] = {
        "available": False,
        "reason": "",
        "method": "dominant-component-with-supported-fragments",
        "radius_mm": radius,
        "min_neighbors": minimum_neighbors,
        "min_points": minimum_points,
        "min_fraction": minimum_fraction,
        "fragment_min_points": minimum_fragment_points,
        "horizontal_support_mm": horizontal_support,
        "points_before": int(len(pts)),
        "finite_points": int(len(finite)),
        "points_after": int(len(pts)),
        "points_removed": 0,
        "dominant_fraction": 0.0,
    }
    if len(finite) < minimum_points:
        evidence["reason"] = "insufficient_foreground_component_points"
        return pts, evidence

    cell_coordinates = np.floor(finite / radius).astype(np.int64)
    cells: dict[tuple[int, int, int], list[int]] = {}
    for index, cell in enumerate(cell_coordinates):
        cells.setdefault((int(cell[0]), int(cell[1]), int(cell[2])), []).append(index)

    offsets = tuple(
        (dx, dy, dz)
        for dx in (-1, 0, 1)
        for dy in (-1, 0, 1)
        for dz in (-1, 0, 1)
    )
    radius_squared = radius * radius
    neighborhoods: list[np.ndarray] = []
    core = np.zeros(len(finite), dtype=bool)
    for index, cell in enumerate(cell_coordinates):
        candidates: list[int] = []
        cx, cy, cz = int(cell[0]), int(cell[1]), int(cell[2])
        for dx, dy, dz in offsets:
            candidates.extend(cells.get((cx + dx, cy + dy, cz + dz), ()))
        candidate_array = np.asarray(candidates, dtype=np.int64)
        deltas = finite[candidate_array] - finite[index]
        neighbors = candidate_array[np.einsum("ij,ij->i", deltas, deltas) <= radius_squared + 1e-12]
        neighborhoods.append(neighbors)
        core[index] = len(neighbors) >= minimum_neighbors

    parent = np.arange(len(finite), dtype=np.int64)

    def find(index: int) -> int:
        while parent[index] != index:
            parent[index] = parent[int(parent[index])]
            index = int(parent[index])
        return index

    def union(left: int, right: int) -> None:
        left_root = find(left)
        right_root = find(right)
        if left_root != right_root:
            parent[right_root] = left_root

    for index, neighbors in enumerate(neighborhoods):
        if not core[index]:
            continue
        for neighbor in neighbors:
            neighbor_index = int(neighbor)
            if neighbor_index > index and core[neighbor_index]:
                union(index, neighbor_index)

    core_counts: dict[int, int] = {}
    for index in np.flatnonzero(core):
        root = find(int(index))
        core_counts[root] = core_counts.get(root, 0) + 1
    if not core_counts:
        evidence["reason"] = "foreground_component_has_no_dense_core"
        return pts, evidence

    labels = np.full(len(finite), -1, dtype=np.int64)
    for index in np.flatnonzero(core):
        labels[int(index)] = find(int(index))
    for index in np.flatnonzero(~core):
        roots = {find(int(neighbor)) for neighbor in neighborhoods[int(index)] if core[int(neighbor)]}
        if roots:
            labels[int(index)] = max(roots, key=lambda root: core_counts.get(root, 0))

    component_counts = {
        int(root): int(np.count_nonzero(labels == root))
        for root in set(int(value) for value in labels if value >= 0)
    }
    dominant_root, dominant_count = max(component_counts.items(), key=lambda item: item[1])
    dominant_fraction = float(dominant_count / len(finite))
    evidence.update(
        {
            "components": int(len(component_counts)),
            "noise_points": int(np.count_nonzero(labels < 0)),
            "dominant_points": int(dominant_count),
            "dominant_fraction": round(dominant_fraction, 6),
        }
    )
    if dominant_count < minimum_points:
        evidence["reason"] = "dominant_foreground_component_too_small"
        return pts, evidence
    if dominant_fraction < minimum_fraction:
        evidence["reason"] = "dominant_foreground_component_fraction_too_small"
        return pts, evidence

    dominant_indices = np.flatnonzero(labels == dominant_root)
    support_coordinates = np.floor(
        finite[dominant_indices][:, (0, 2)] / horizontal_support
    ).astype(np.int64)
    support_cells: dict[tuple[int, int], list[int]] = {}
    for index, cell in zip(dominant_indices, support_coordinates):
        support_cells.setdefault((int(cell[0]), int(cell[1])), []).append(int(index))

    support_squared = horizontal_support * horizontal_support
    retained_roots = {dominant_root}
    retained_fragment_points = 0
    for root, count in component_counts.items():
        if root == dominant_root or count < minimum_fragment_points:
            continue
        supported = False
        for index in np.flatnonzero(labels == root):
            xz = finite[int(index), (0, 2)]
            cell = np.floor(xz / horizontal_support).astype(np.int64)
            candidates: list[int] = []
            for dx in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    candidates.extend(
                        support_cells.get((int(cell[0]) + dx, int(cell[1]) + dz), ())
                    )
            if not candidates:
                continue
            deltas = finite[np.asarray(candidates, dtype=np.int64)][:, (0, 2)] - xz
            if np.any(np.einsum("ij,ij->i", deltas, deltas) <= support_squared + 1e-12):
                supported = True
                break
        if supported:
            retained_roots.add(root)
            retained_fragment_points += count

    retained = np.isin(labels, np.fromiter(retained_roots, dtype=np.int64))
    filtered = finite[retained]
    evidence.update(
        {
            "available": True,
            "points_after": int(len(filtered)),
            "points_removed": int(len(pts) - len(filtered)),
            "retained_components": int(len(retained_roots)),
            "retained_fragment_components": int(len(retained_roots) - 1),
            "retained_fragment_points": int(retained_fragment_points),
            "retained_fraction": round(float(len(filtered) / len(finite)), 6),
        }
    )
    return filtered, evidence


def registration_transform_matrix(
    *,
    registration_angle_deg: float,
    axis_point_mm: Sequence[float],
    axis_direction: Sequence[float],
    angle_sign: int = 1,
) -> np.ndarray:
    """Return a column-vector transform from a capture to the upright frame."""
    axis_point, axis_unit = _axis(axis_point_mm, axis_direction)
    inverse_rotation = _rotation_matrix(
        axis_unit,
        -float(registration_angle_deg) * _angle_sign(angle_sign),
    )
    linear = _axis_alignment_rotation(axis_unit) @ inverse_rotation
    transform = np.eye(4)
    transform[:3, :3] = linear
    transform[:3, 3] = -(linear @ axis_point)
    return transform


def evaluate_foreground_quality(
    foreground_mask: np.ndarray,
    depth_mm: np.ndarray,
    points_upright: np.ndarray,
    *,
    min_depth_coverage: float = FOREGROUND_MIN_DEPTH_COVERAGE,
    max_depth_coverage: float = FOREGROUND_MAX_DEPTH_COVERAGE,
    max_edge_coverage: float = FOREGROUND_MAX_EDGE_COVERAGE,
    min_points: int = FOREGROUND_MIN_POINTS,
    min_object_height_mm: float = FOREGROUND_MIN_OBJECT_HEIGHT_MM,
    min_radial_span_mm: float = FOREGROUND_MIN_RADIAL_SPAN_MM,
) -> dict[str, object]:
    """Validate that a registered mask describes a bounded 3D object."""
    depth = np.asarray(depth_mm)
    mask = np.asarray(foreground_mask)
    if depth.ndim != 2 or mask.ndim != 2:
        raise ValueError("depth and foreground mask must be 2D arrays")
    if mask.shape != depth.shape:
        resized = Image.fromarray(mask.astype(np.uint8), mode="L").resize(
            (depth.shape[1], depth.shape[0]),
            resample=Image.Resampling.NEAREST,
        )
        mask = np.asarray(resized)

    valid_depth = depth > 0
    valid_depth_count = int(np.count_nonzero(valid_depth))
    foreground = (mask > 0) & valid_depth
    foreground_count = int(np.count_nonzero(foreground))
    coverage = float(foreground_count / valid_depth_count) if valid_depth_count else 0.0

    border_width = max(1, min(depth.shape) // 16)
    border = np.zeros(depth.shape, dtype=bool)
    border[:border_width, :] = True
    border[-border_width:, :] = True
    border[:, :border_width] = True
    border[:, -border_width:] = True
    valid_border_count = int(np.count_nonzero(valid_depth & border))
    edge_coverage = (
        float(np.count_nonzero(foreground & border) / valid_border_count)
        if valid_border_count
        else 0.0
    )

    pts = _points_array(points_upright).astype(float, copy=False)
    finite = pts[np.all(np.isfinite(pts), axis=1)]
    if len(finite):
        low, high = np.percentile(finite, [2.0, 98.0], axis=0)
        robust_span = high - low
    else:
        robust_span = np.zeros(3, dtype=float)
    height_span = float(robust_span[1])
    radial_span = float(max(robust_span[0], robust_span[2]))

    result: dict[str, object] = {
        "available": True,
        "reason": "",
        "valid_depth_pixels": valid_depth_count,
        "foreground_depth_pixels": foreground_count,
        "foreground_depth_coverage": round(coverage, 6),
        "edge_foreground_coverage": round(edge_coverage, 6),
        "points_registered": int(len(finite)),
        "height_span_mm": round(height_span, 3),
        "radial_span_mm": round(radial_span, 3),
        "thresholds": {
            "min_depth_coverage": float(min_depth_coverage),
            "max_depth_coverage": float(max_depth_coverage),
            "max_edge_coverage": float(max_edge_coverage),
            "min_points": int(min_points),
            "min_object_height_mm": float(min_object_height_mm),
            "min_radial_span_mm": float(min_radial_span_mm),
        },
    }
    if valid_depth_count == 0:
        result.update(available=False, reason="valid_depth_unavailable")
    elif coverage < float(min_depth_coverage):
        result.update(available=False, reason="foreground_coverage_too_low")
    elif coverage > float(max_depth_coverage):
        result.update(available=False, reason="foreground_coverage_too_high")
    elif edge_coverage > float(max_edge_coverage):
        result.update(available=False, reason="foreground_touches_frame_edge")
    elif len(finite) < int(min_points):
        result.update(available=False, reason="foreground_points_insufficient")
    elif height_span < float(min_object_height_mm):
        result.update(available=False, reason="object_height_span_too_small")
    elif radial_span < float(min_radial_span_mm):
        result.update(available=False, reason="object_radial_span_too_small")
    return result


def _sample_points(points: np.ndarray, maximum: int) -> np.ndarray:
    pts = _points_array(points).astype(float, copy=False)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) <= int(maximum):
        return pts
    indices = np.linspace(0, len(pts) - 1, int(maximum), dtype=int)
    return pts[indices]


def _nearest_neighbor_distances(
    source: np.ndarray,
    target: np.ndarray,
    *,
    max_points: int,
) -> np.ndarray:
    src = _sample_points(source, max_points)
    dst = _sample_points(target, max_points * 2)
    if len(src) == 0 or len(dst) == 0:
        return np.empty(0, dtype=float)
    distances = np.empty(len(src), dtype=float)
    chunk_size = 128
    for start in range(0, len(src), chunk_size):
        chunk = src[start : start + chunk_size]
        delta = chunk[:, None, :] - dst[None, :, :]
        squared = np.einsum("ijk,ijk->ij", delta, delta)
        distances[start : start + len(chunk)] = np.sqrt(np.min(squared, axis=1))
    return distances


def evaluate_registration_quality(
    frames_upright: Sequence[np.ndarray],
    *,
    overlap_distance_mm: float = REGISTRATION_OVERLAP_DISTANCE_MM,
    min_overlap: float = REGISTRATION_MIN_OVERLAP,
    max_rmse_mm: float = REGISTRATION_MAX_RMSE_MM,
    max_sample_points: int = REGISTRATION_MAX_SAMPLE_POINTS,
    min_pair_overlap: float = REGISTRATION_MIN_PAIR_OVERLAP,
    pair_sample_points: int = REGISTRATION_PAIR_MAX_SAMPLE_POINTS,
) -> dict[str, object]:
    """Measure per-frame overlap and inlier RMSE against the other frames."""
    if len(frames_upright) != 4:
        raise ValueError("registration quality requires exactly four frames")
    if (
        overlap_distance_mm <= 0.0
        or not 0.0 < min_overlap <= 1.0
        or max_rmse_mm <= 0.0
        or not 0.0 < min_pair_overlap <= 1.0
        or int(pair_sample_points) <= 0
    ):
        raise ValueError("registration quality thresholds are invalid")

    frame_results: list[dict[str, object]] = []
    failed_frame: int | None = None
    failed_reason = ""
    for index, frame in enumerate(frames_upright):
        others = np.vstack([candidate for other_index, candidate in enumerate(frames_upright) if other_index != index])
        distances = _nearest_neighbor_distances(
            frame,
            others,
            max_points=int(max_sample_points),
        )
        inliers = distances <= float(overlap_distance_mm)
        overlap = float(np.count_nonzero(inliers) / len(distances)) if len(distances) else 0.0
        rmse = float(np.sqrt(np.mean(np.square(distances[inliers])))) if np.any(inliers) else None
        frame_results.append(
            {
                "frame_index": index,
                "points_sampled": int(len(distances)),
                "overlap": round(overlap, 6),
                "rmse_mm": round(rmse, 3) if rmse is not None else None,
            }
        )
        if failed_frame is None and overlap < float(min_overlap):
            failed_frame = index
            failed_reason = "registration_overlap_below_threshold"
        elif failed_frame is None and (rmse is None or rmse > float(max_rmse_mm)):
            failed_frame = index
            failed_reason = "registration_rmse_above_threshold"

    adjacency = [{index} for index in range(len(frames_upright))]
    pair_results: list[dict[str, object]] = []
    for first in range(len(frames_upright)):
        for second in range(first + 1, len(frames_upright)):
            forward = _nearest_neighbor_distances(
                frames_upright[first],
                frames_upright[second],
                max_points=int(pair_sample_points),
            )
            reverse = _nearest_neighbor_distances(
                frames_upright[second],
                frames_upright[first],
                max_points=int(pair_sample_points),
            )
            forward_inliers = forward <= float(overlap_distance_mm)
            reverse_inliers = reverse <= float(overlap_distance_mm)
            forward_overlap = float(np.count_nonzero(forward_inliers) / len(forward)) if len(forward) else 0.0
            reverse_overlap = float(np.count_nonzero(reverse_inliers) / len(reverse)) if len(reverse) else 0.0
            pair_overlap = min(forward_overlap, reverse_overlap)
            inlier_distances = np.concatenate((forward[forward_inliers], reverse[reverse_inliers]))
            pair_rmse = (
                float(np.sqrt(np.mean(np.square(inlier_distances))))
                if len(inlier_distances)
                else None
            )
            connected = pair_overlap >= float(min_pair_overlap)
            if connected:
                adjacency[first].add(second)
                adjacency[second].add(first)
            pair_results.append(
                {
                    "frames": [first, second],
                    "overlap": round(pair_overlap, 6),
                    "forward_overlap": round(forward_overlap, 6),
                    "reverse_overlap": round(reverse_overlap, 6),
                    "rmse_mm": round(pair_rmse, 3) if pair_rmse is not None else None,
                    "connected": connected,
                }
            )

    unvisited = set(range(len(frames_upright)))
    connected_components: list[list[int]] = []
    while unvisited:
        pending = [min(unvisited)]
        component: set[int] = set()
        while pending:
            current = pending.pop()
            if current in component:
                continue
            component.add(current)
            pending.extend(adjacency[current] - component)
        unvisited -= component
        connected_components.append(sorted(component))
    connected_components.sort(key=lambda component: component[0])
    if failed_frame is None and len(connected_components) > 1:
        failed_reason = "registration_frames_split_into_multiple_groups"

    return {
        "available": failed_frame is None and not failed_reason,
        "reason": failed_reason,
        "failed_frame_index": failed_frame,
        "frames": frame_results,
        "pairwise": pair_results,
        "connected_components": connected_components,
        "thresholds": {
            "overlap_distance_mm": float(overlap_distance_mm),
            "min_overlap": float(min_overlap),
            "max_rmse_mm": float(max_rmse_mm),
            "max_sample_points": int(max_sample_points),
            "min_pair_overlap": float(min_pair_overlap),
            "pair_sample_points": int(pair_sample_points),
        },
    }


def _registration_quality_metrics(quality: dict[str, object]) -> dict[str, object]:
    frames = quality.get("frames")
    rows = frames if isinstance(frames, list) else []
    overlaps: list[float] = []
    rmses: list[float] = []
    for row in rows:
        if not isinstance(row, dict):
            continue
        try:
            overlap = float(row["overlap"])
        except (KeyError, TypeError, ValueError):
            overlap = math.nan
        if math.isfinite(overlap):
            overlaps.append(overlap)
        try:
            rmse = float(row["rmse_mm"])
        except (KeyError, TypeError, ValueError):
            rmse = math.nan
        if math.isfinite(rmse):
            rmses.append(rmse)
    return {
        "available": quality.get("available") is True,
        "reason": str(quality.get("reason") or ""),
        "frames_evaluated": int(len(rows)),
        "minimum_overlap": round(min(overlaps), 6) if overlaps else None,
        "mean_overlap": round(float(np.mean(overlaps)), 6) if overlaps else None,
        "maximum_rmse_mm": round(max(rmses), 3) if rmses else None,
        "mean_rmse_mm": round(float(np.mean(rmses)), 3) if rmses else None,
    }


def evaluate_angle_sign_validation(
    selected_quality: dict[str, object],
    alternate_quality: dict[str, object],
    *,
    selected_sign: int,
) -> dict[str, object]:
    """Reject a configured angle sign only when the opposite is materially better."""
    sign = _angle_sign(selected_sign)
    selected = _registration_quality_metrics(selected_quality)
    alternate = _registration_quality_metrics(alternate_quality)
    selected_overlap = selected["mean_overlap"]
    alternate_overlap = alternate["mean_overlap"]
    selected_rmse = selected["mean_rmse_mm"]
    alternate_rmse = alternate["mean_rmse_mm"]

    alternate_materially_better = bool(alternate["available"] and not selected["available"])
    if (
        selected["available"]
        and alternate["available"]
        and isinstance(selected_overlap, float)
        and isinstance(alternate_overlap, float)
        and isinstance(selected_rmse, float)
        and isinstance(alternate_rmse, float)
    ):
        overlap_better = (
            alternate_overlap - selected_overlap >= ANGLE_SIGN_MIN_OVERLAP_GAIN
            and alternate_rmse <= selected_rmse + ANGLE_SIGN_RMSE_TOLERANCE_MM
        )
        rmse_better = (
            selected_rmse - alternate_rmse >= ANGLE_SIGN_MIN_RMSE_GAIN_MM
            and alternate_overlap >= selected_overlap - ANGLE_SIGN_OVERLAP_TOLERANCE
        )
        alternate_materially_better = overlap_better or rmse_better

    return {
        "available": bool(selected["available"] and not alternate_materially_better),
        "reason": "alternate_angle_sign_materially_better" if alternate_materially_better else (
            "" if selected["available"] else str(selected["reason"] or "selected_angle_sign_registration_unavailable")
        ),
        "selected_sign": sign,
        "alternate_sign": -sign,
        "alternate_materially_better": alternate_materially_better,
        "selected": selected,
        "alternate": alternate,
        "thresholds": {
            "minimum_overlap_gain": ANGLE_SIGN_MIN_OVERLAP_GAIN,
            "minimum_rmse_gain_mm": ANGLE_SIGN_MIN_RMSE_GAIN_MM,
            "overlap_tolerance": ANGLE_SIGN_OVERLAP_TOLERANCE,
            "rmse_tolerance_mm": ANGLE_SIGN_RMSE_TOLERANCE_MM,
        },
    }


def estimate_top_surface_warp(
    points: np.ndarray,
    *,
    top_band_mm: float = 20.0,
    min_points: int = 200,
) -> dict[str, object]:
    """Estimate top-surface warpage from robust signed plane residuals."""
    pts = _points_array(points).astype(float, copy=False)
    finite = pts[np.all(np.isfinite(pts), axis=1)]
    if len(finite) == 0:
        top = finite
    else:
        heights = finite[:, 1]
        top_level = float(np.percentile(heights, 95.0))
        top = finite[heights >= top_level - float(top_band_mm)]
    if len(top) < int(min_points):
        return {
            "available": False,
            "warp_mm": None,
            "flatness_mm": None,
            "points_used": int(len(top)),
            "method": "robust-top-plane-p95-p05",
            "reason": "insufficient_top_surface_points",
        }

    design = np.column_stack((top[:, 0], top[:, 2], np.ones(len(top))))
    keep = np.ones(len(top), dtype=bool)
    coefficients = np.zeros(3, dtype=float)
    for _ in range(4):
        if int(np.count_nonzero(keep)) < int(min_points):
            break
        coefficients, _residuals, rank, _singular_values = np.linalg.lstsq(
            design[keep],
            top[keep, 1],
            rcond=None,
        )
        if rank < 3:
            return {
                "available": False,
                "warp_mm": None,
                "flatness_mm": None,
                "points_used": int(np.count_nonzero(keep)),
                "method": "robust-top-plane-p95-p05",
                "reason": "top_surface_plane_rank_too_small",
            }
        residuals = top[:, 1] - design @ coefficients
        center = float(np.median(residuals[keep]))
        mad = float(np.median(np.abs(residuals[keep] - center)))
        limit = max(1.0, 4.5 * 1.4826 * mad)
        next_keep = np.abs(residuals - center) <= limit
        if np.array_equal(next_keep, keep):
            break
        keep = next_keep

    if int(np.count_nonzero(keep)) < int(min_points):
        return {
            "available": False,
            "warp_mm": None,
            "flatness_mm": None,
            "points_used": int(np.count_nonzero(keep)),
            "method": "robust-top-plane-p95-p05",
            "reason": "insufficient_plane_inliers",
        }
    coefficients, _residuals, rank, _singular_values = np.linalg.lstsq(
        design[keep],
        top[keep, 1],
        rcond=None,
    )
    if rank < 3:
        return {
            "available": False,
            "warp_mm": None,
            "flatness_mm": None,
            "points_used": int(np.count_nonzero(keep)),
            "method": "robust-top-plane-p95-p05",
            "reason": "top_surface_plane_rank_too_small",
        }
    plane_tilt_deg = math.degrees(
        math.atan(math.hypot(float(coefficients[0]), float(coefficients[1])))
    )
    if plane_tilt_deg > WARP_MAX_PLANE_TILT_DEG:
        return {
            "available": False,
            "warp_mm": None,
            "flatness_mm": None,
            "points_used": int(np.count_nonzero(keep)),
            "method": "robust-top-plane-p95-p05",
            "reason": "top_surface_plane_tilt_too_large",
            "plane_tilt_deg": round(plane_tilt_deg, 3),
            "maximum_plane_tilt_deg": WARP_MAX_PLANE_TILT_DEG,
            "reference_plane_y": {
                "x_coefficient": float(coefficients[0]),
                "z_coefficient": float(coefficients[1]),
                "offset_mm": float(coefficients[2]),
            },
        }
    residuals = top[keep, 1] - design[keep] @ coefficients
    p05, p95 = np.percentile(residuals, [5.0, 95.0])
    warp = float(max(p95 - p05, 0.0))
    return {
        "available": True,
        "warp_mm": round(warp, 3),
        "flatness_mm": round(warp, 3),
        "points_used": int(len(residuals)),
        "method": "robust-top-plane-p95-p05",
        "reason": "",
        "top_band_mm": float(top_band_mm),
        "residual_p05_mm": round(float(p05), 3),
        "residual_p95_mm": round(float(p95), 3),
        "plane_tilt_deg": round(plane_tilt_deg, 3),
        "maximum_plane_tilt_deg": WARP_MAX_PLANE_TILT_DEG,
        "reference_plane_y": {
            "x_coefficient": float(coefficients[0]),
            "z_coefficient": float(coefficients[1]),
            "offset_mm": float(coefficients[2]),
        },
    }


def build_measurement_summary(
    points: np.ndarray,
    *,
    method: str = "open3d-aabb",
    aabb_min_mm: Sequence[float] | None = None,
    aabb_max_mm: Sequence[float] | None = None,
    points_raw: int | None = None,
    registration: dict[str, object] | None = None,
    reference_plane_y_mm: float | None = None,
    horizontal_percentile: float | None = None,
) -> dict[str, object]:
    """Build the shared, validated measurement.json contract."""
    pts = _points_array(points).astype(float, copy=False)
    if len(pts) == 0:
        raise ValueError("point cloud is empty")
    if not np.all(np.isfinite(pts)):
        raise ValueError("point cloud must contain only finite coordinates")

    if horizontal_percentile is not None and (aabb_min_mm is not None or aabb_max_mm is not None):
        raise ValueError("horizontal_percentile cannot be combined with explicit AABB bounds")
    minimum = pts.min(axis=0) if aabb_min_mm is None else _vector3(aabb_min_mm, "aabb_min_mm")
    maximum = pts.max(axis=0) if aabb_max_mm is None else _vector3(aabb_max_mm, "aabb_max_mm")
    horizontal_bounds_method = "aabb"
    measurement_method = method
    if horizontal_percentile is not None:
        percentile = float(horizontal_percentile)
        if not math.isfinite(percentile) or percentile < 0.0 or percentile >= 50.0:
            raise ValueError("horizontal_percentile must be finite and in [0, 50)")
        minimum = np.asarray(minimum, dtype=float).copy()
        maximum = np.asarray(maximum, dtype=float).copy()
        for axis in (0, 2):
            if aabb_min_mm is None:
                minimum[axis] = float(np.percentile(pts[:, axis], percentile))
            if aabb_max_mm is None:
                maximum[axis] = float(np.percentile(pts[:, axis], 100.0 - percentile))
        horizontal_bounds_method = "percentile"
        measurement_method = "horizontal-percentile-aabb"
    height_reference = "observed_point_minimum_y"
    if reference_plane_y_mm is not None:
        reference_y = float(reference_plane_y_mm)
        if not math.isfinite(reference_y):
            raise ValueError("reference_plane_y_mm must be finite")
        if reference_y > float(pts[:, 1].min()) + 1e-9:
            raise ValueError("reference_plane_y_mm must not be above observed object points")
        minimum = np.asarray(minimum, dtype=float).copy()
        minimum[1] = reference_y
        height_reference = "calibrated_turntable_plane_y"
    extent = maximum - minimum
    if np.any(extent <= 1e-9):
        raise ValueError("point cloud has zero size in at least one axis")

    warp = estimate_top_surface_warp(pts)
    size_xyz = np.round(extent, 3).tolist()
    summary: dict[str, object] = {
        "schema_version": 1,
        "method": measurement_method,
        "units": "mm",
        "coordinate_frame": COORDINATE_FRAME,
        "axis_mapping": dict(AXIS_MAPPING),
        "points_filtered": int(len(pts)),
        "aabb_min_mm": np.round(minimum, 3).tolist(),
        "aabb_max_mm": np.round(maximum, 3).tolist(),
        "size_mm": size_xyz,
        "size_mm_xyz": size_xyz,
        "length_mm": size_xyz[0],
        "width_mm": size_xyz[2],
        "height_mm": size_xyz[1],
        "height_reference": height_reference,
        "reference_plane_y_mm": float(reference_plane_y_mm) if reference_plane_y_mm is not None else None,
        "horizontal_bounds_method": horizontal_bounds_method,
        "horizontal_percentile": float(horizontal_percentile) if horizontal_percentile is not None else None,
        "state": "ready",
        "flatness_mm": warp["flatness_mm"],
        "warp_mm": warp["warp_mm"],
        "warpage": warp,
        "registration": registration
        or {
            "frames": [],
            "result_axis_direction": [0.0, 1.0, 0.0],
            "assumption": "input_points_already_in_turntable_upright_frame",
        },
    }
    if points_raw is not None:
        summary["points_raw"] = int(points_raw)
    return summary


def build_unavailable_measurement_summary(
    reason: str,
    *,
    measurement_quality: dict[str, object] | None = None,
) -> dict[str, object]:
    """Build a persisted fail-closed result without publishing dimensions."""
    return {
        "schema_version": 1,
        "method": "open3d-aabb",
        "units": "mm",
        "coordinate_frame": COORDINATE_FRAME,
        "axis_mapping": dict(AXIS_MAPPING),
        "state": "unavailable",
        "unavailable_reason": str(reason),
        "points_filtered": 0,
        "aabb_min_mm": None,
        "aabb_max_mm": None,
        "size_mm": None,
        "size_mm_xyz": None,
        "length_mm": None,
        "width_mm": None,
        "height_mm": None,
        "flatness_mm": None,
        "warp_mm": None,
        "warpage": {
            "available": False,
            "warp_mm": None,
            "flatness_mm": None,
            "points_used": 0,
            "method": "robust-top-plane-p95-p05",
            "reason": f"measurement_unavailable:{reason}",
        },
        "measurement_quality": measurement_quality or {},
    }


def crop_circular_platform(
    points: np.ndarray,
    *,
    center_xz: tuple[float, float],
    radius_mm: float = 50.0,
    margin_mm: float = 5.0,
    min_height_mm: float | None = None,
    max_height_mm: float | None = None,
) -> np.ndarray:
    """Keep points inside the circular platform and optional height window."""
    cx, cz = center_xz
    return crop_cylindrical_roi(
        points,
        axis_point_mm=(cx, 0.0, cz),
        axis_direction=(0.0, 1.0, 0.0),
        radius_mm=radius_mm,
        margin_mm=margin_mm,
        min_height_mm=min_height_mm,
        max_height_mm=max_height_mm,
    )


def inverse_turntable_rotation(
    points: np.ndarray,
    *,
    angle_deg: float,
    center_xz: tuple[float, float],
) -> np.ndarray:
    """Rotate points around the Y axis by angle_deg to map a capture to the zero frame."""
    cx, cz = center_xz
    return rotate_points_about_axis(
        points,
        angle_deg=-float(angle_deg),
        axis_point_mm=(cx, 0.0, cz),
        axis_direction=(0.0, 1.0, 0.0),
    )


def _load_open3d():
    import open3d as o3d

    return o3d


def apply_registered_foreground_mask(
    points: np.ndarray,
    depth_mm: np.ndarray,
    foreground_mask: np.ndarray,
) -> np.ndarray:
    """Filter row-major depth-derived PLY points with a registered 2D mask."""
    pts = _points_array(points)
    depth = np.asarray(depth_mm)
    mask = np.asarray(foreground_mask)
    if depth.ndim != 2 or mask.ndim != 2:
        raise ValueError("depth and foreground mask must be 2D arrays")
    valid_depth = depth > 0
    if int(np.count_nonzero(valid_depth)) != len(pts):
        raise ValueError("PLY point count does not match valid registered depth pixels")
    if mask.shape != depth.shape:
        resized = Image.fromarray(mask.astype(np.uint8), mode="L").resize(
            (depth.shape[1], depth.shape[0]),
            resample=Image.Resampling.NEAREST,
        )
        mask = np.asarray(resized)
    selected = mask[valid_depth] > 0
    return pts[selected]


def read_points(path: Path) -> tuple[np.ndarray, np.ndarray | None]:
    o3d = _load_open3d()
    pcd = o3d.io.read_point_cloud(str(path))
    if not pcd.has_points():
        raise ValueError(f"empty point cloud: {path}")
    points = np.asarray(pcd.points)
    colors = np.asarray(pcd.colors) if pcd.has_colors() else None
    return points, colors


def make_point_cloud(points: np.ndarray, colors: np.ndarray | None = None):
    o3d = _load_open3d()
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    if colors is not None and len(colors) == len(points):
        pcd.colors = o3d.utility.Vector3dVector(colors)
    return pcd


def filter_cloud(points: np.ndarray, *, voxel_mm: float, neighbors: int, std_ratio: float) -> np.ndarray:
    o3d = _load_open3d()
    pcd = make_point_cloud(points)
    if voxel_mm > 0:
        pcd = pcd.voxel_down_sample(float(voxel_mm))
    if neighbors > 0:
        pcd, _ = pcd.remove_statistical_outlier(
            nb_neighbors=int(neighbors),
            std_ratio=float(std_ratio),
        )
    return np.asarray(pcd.points)


def process_capture(
    path: Path,
    *,
    angle_deg: float,
    center_xz: tuple[float, float] | None = None,
    radius_mm: float = ROI_RADIUS_MM,
    margin_mm: float = ROI_EDGE_MARGIN_MM,
    min_height_mm: float | None = ROI_MIN_HEIGHT_MM,
    max_height_mm: float | None = ROI_MAX_HEIGHT_MM,
    axis_point_mm: Sequence[float] | None = None,
    axis_direction: Sequence[float] | None = None,
    angle_sign: int = 1,
    voxel_mm: float = 1.0,
    neighbors: int = 30,
    std_ratio: float = 2.0,
) -> np.ndarray:
    points, _ = read_points(path)
    return process_capture_geometry(
        points,
        angle_deg=angle_deg,
        center_xz=center_xz,
        radius_mm=radius_mm,
        margin_mm=margin_mm,
        min_height_mm=min_height_mm,
        max_height_mm=max_height_mm,
        axis_point_mm=axis_point_mm,
        axis_direction=axis_direction,
        angle_sign=angle_sign,
        voxel_mm=voxel_mm,
        neighbors=neighbors,
        std_ratio=std_ratio,
    )


def process_capture_geometry(
    points: np.ndarray,
    *,
    angle_deg: float,
    center_xz: tuple[float, float] | None = None,
    radius_mm: float = ROI_RADIUS_MM,
    margin_mm: float = ROI_EDGE_MARGIN_MM,
    min_height_mm: float | None = ROI_MIN_HEIGHT_MM,
    max_height_mm: float | None = ROI_MAX_HEIGHT_MM,
    axis_point_mm: Sequence[float] | None = None,
    axis_direction: Sequence[float] | None = None,
    angle_sign: int = 1,
    voxel_mm: float = 1.0,
    neighbors: int = 30,
    std_ratio: float = 2.0,
) -> np.ndarray:
    if axis_point_mm is None and axis_direction is None:
        cx, cz = center_xz if center_xz is not None else (0.0, 0.0)
        axis_point_mm = (cx, 0.0, cz)
        axis_direction = (0.0, 1.0, 0.0)
    elif axis_point_mm is None or axis_direction is None:
        raise ValueError("axis_point_mm and axis_direction must be provided together")

    cropped = crop_cylindrical_roi(
        points,
        axis_point_mm=axis_point_mm,
        axis_direction=axis_direction,
        radius_mm=radius_mm,
        margin_mm=margin_mm,
        min_height_mm=min_height_mm,
        max_height_mm=max_height_mm,
    )
    if len(cropped) == 0:
        raise ValueError(
            "turntable ROI kept zero points; verify axis direction, axis point, "
            "camera pose, and height limits"
        )
    rotated = rotate_points_about_axis(
        cropped,
        angle_deg=-float(angle_deg) * _angle_sign(angle_sign),
        axis_point_mm=axis_point_mm,
        axis_direction=axis_direction,
    )
    if voxel_mm <= 0 and neighbors <= 0:
        return rotated
    return filter_cloud(
        rotated,
        voxel_mm=voxel_mm,
        neighbors=neighbors,
        std_ratio=std_ratio,
    )


def parse_center(value: str) -> tuple[float, float]:
    parts = [p.strip() for p in value.split(",")]
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("center must be X,Z, for example 0,0")
    return float(parts[0]), float(parts[1])


def parse_vector3(value: str) -> tuple[float, float, float]:
    parts = [part.strip() for part in value.split(",")]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("vector must be X,Y,Z, for example 0,1,0")
    return float(parts[0]), float(parts[1]), float(parts[2])


def parse_angle_input(value: str) -> tuple[float, Path]:
    if "=" not in value:
        raise argparse.ArgumentTypeError("capture must be ANGLE=PLY_PATH")
    angle, path = value.split("=", 1)
    return float(angle), Path(path)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Crop circular turntable captures and merge them into one PLY.")
    parser.add_argument(
        "--capture",
        action="append",
        type=parse_angle_input,
        required=True,
        help="One capture as ANGLE_DEG=PLY_PATH. Repeat for 0/90/180/270.",
    )
    parser.add_argument(
        "--mask",
        action="append",
        type=parse_angle_input,
        default=[],
        help="Optional NPU foreground mask as ANGLE_DEG=MASK_PATH.",
    )
    parser.add_argument(
        "--depth-raw",
        action="append",
        type=parse_angle_input,
        default=[],
        help="Registered uint16 depth image paired with --mask.",
    )
    parser.add_argument(
        "--turntable-roi",
        type=Path,
        default=None,
        help="Strict turntable_roi.json used by production merges.",
    )
    parser.add_argument("--center-xz", type=parse_center, default=(0.0, 0.0), help="Turntable center in mm as X,Z.")
    parser.add_argument("--axis-point-mm", type=parse_vector3, default=None, help="A point on the 3D turntable axis in mm as X,Y,Z.")
    parser.add_argument("--axis-direction", type=parse_vector3, default=None, help="Turntable axis direction as X,Y,Z.")
    parser.add_argument(
        "--angle-sign",
        type=int,
        choices=(-1, 1),
        default=None,
        help="Physical positive turntable angle sign relative to axis.direction.",
    )
    parser.add_argument("--radius-mm", type=float, default=ROI_RADIUS_MM, help="Cylindrical ROI radius in mm.")
    parser.add_argument("--margin-mm", type=float, default=ROI_EDGE_MARGIN_MM, help="Safety margin subtracted from ROI radius.")
    parser.add_argument("--min-height-mm", type=float, default=ROI_MIN_HEIGHT_MM, help="Minimum axial height to keep.")
    parser.add_argument("--max-height-mm", type=float, default=ROI_MAX_HEIGHT_MM, help="Maximum axial height to keep.")
    parser.add_argument("--voxel-mm", type=float, default=1.0, help="Voxel down-sampling size after crop/rotation.")
    parser.add_argument("--neighbors", type=int, default=30, help="Statistical outlier neighbor count.")
    parser.add_argument("--std-ratio", type=float, default=2.0, help="Statistical outlier standard deviation ratio.")
    parser.add_argument("--output", type=Path, default=Path("merged_turntable.ply"), help="Output merged PLY path.")
    parser.add_argument("--summary-json", type=Path, default=None, help="Write a structured measurement summary atomically.")
    parser.add_argument(
        "--allow-geometry-measurement",
        action="store_true",
        help="Allow a validated 3D cylinder and base-plane foreground to produce measurements.",
    )
    return parser


def write_measurement_summary(path: Path, payload: dict[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def geometry_debug_output_path(path: Path) -> Path:
    """Return an explicitly diagnostic PLY path for geometry-only merges."""
    if "debug" in path.stem.lower() or "intermediate" in path.stem.lower():
        return path
    return path.with_name(f"{path.stem}{GEOMETRY_DEBUG_SUFFIX}{path.suffix}")


def _raise_measurement_unavailable(
    summary_path: Path | None,
    reason: str,
    *,
    measurement_quality: dict[str, object],
    output_path: Path,
) -> None:
    summary = build_unavailable_measurement_summary(
        reason,
        measurement_quality=measurement_quality,
    )
    summary["output_ply"] = str(output_path)
    if summary_path is not None:
        write_measurement_summary(summary_path, summary)
    raise ValueError(f"measurement unavailable: {reason}")


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if (args.axis_point_mm is None) != (args.axis_direction is None):
        parser.error("--axis-point-mm and --axis-direction must be provided together")
    if args.turntable_roi is not None:
        calibration = load_turntable_roi(args.turntable_roi)
        args.axis_point_mm = calibration.axis.point_mm
        args.axis_direction = calibration.axis.direction
        if args.angle_sign is None:
            args.angle_sign = calibration.axis.angle_sign
        args.radius_mm = calibration.roi.radius_mm
        args.margin_mm = calibration.roi.edge_margin_mm
        args.min_height_mm = calibration.roi.min_height_mm
        args.max_height_mm = calibration.roi.max_height_mm
    if args.angle_sign is None:
        args.angle_sign = 1
    if args.radius_mm <= 0.0:
        parser.error("--radius-mm must be positive; full-frame production merges are forbidden")
    all_points: list[np.ndarray] = []
    alternate_sign_points: list[np.ndarray] = []
    registration_frames: list[dict[str, object]] = []
    if args.axis_point_mm is None:
        resolved_axis_point = (float(args.center_xz[0]), 0.0, float(args.center_xz[1]))
        resolved_axis_direction = (0.0, 1.0, 0.0)
    else:
        resolved_axis_point = args.axis_point_mm
        resolved_axis_direction = args.axis_direction
    _, resolved_axis_unit = _axis(resolved_axis_point, resolved_axis_direction)
    effective_reference_radius_mm = max(float(args.radius_mm) - float(args.margin_mm), 0.0)
    mask_paths = {float(angle): path for angle, path in args.mask}
    depth_paths = {float(angle): path for angle, path in args.depth_raw}
    if bool(mask_paths) != bool(depth_paths) or set(mask_paths) != set(depth_paths):
        parser.error("--mask and --depth-raw must provide the same capture angles")
    capture_angles = {float(angle) for angle, _path in args.capture}
    four_frame_scan = len(args.capture) == 4
    foreground_results: list[dict[str, object]] = []
    base_filter_results: list[dict[str, object]] = []
    geometry_foreground_available = False
    measurement_unavailable_reason: str | None = None
    if four_frame_scan and not mask_paths and not args.allow_geometry_measurement:
        measurement_unavailable_reason = "foreground_segmentation_unavailable"
    if four_frame_scan and mask_paths and set(mask_paths) != capture_angles:
        measurement_unavailable_reason = "foreground_segmentation_incomplete"
        mask_paths = {}
        depth_paths = {}
    for frame_index, (angle, path) in enumerate(args.capture):
        raw_points, _ = read_points(path)
        points = raw_points
        depth: np.ndarray | None = None
        mask: np.ndarray | None = None
        if float(angle) in mask_paths:
            depth = np.asarray(Image.open(depth_paths[float(angle)]))
            mask = np.fromfile(mask_paths[float(angle)], dtype=np.uint8)
            if mask.size != 320 * 320:
                raise ValueError(f"NPU mask must contain 102400 bytes: {mask_paths[float(angle)]}")
            points = apply_registered_foreground_mask(points, depth, mask.reshape(320, 320))
            if len(points) == 0:
                if four_frame_scan:
                    foreground_quality = evaluate_foreground_quality(
                        mask.reshape(320, 320),
                        depth,
                        np.empty((0, 3), dtype=float),
                    )
                    foreground_quality.update(
                        {
                            "frame_index": frame_index,
                            "registration_angle_deg": float(angle),
                            "source_ply": str(path),
                        }
                    )
                    reason = str(foreground_quality["reason"])
                    _raise_measurement_unavailable(
                        args.summary_json,
                        reason,
                        measurement_quality={
                            "foreground": {
                                "available": False,
                                "reason": reason,
                                "failed_frame_index": frame_index,
                                "frames": [foreground_quality],
                            }
                        },
                        output_path=args.output,
                    )
                raise ValueError(f"NPU foreground mask kept zero points at angle {angle:g}")
        source_points = points
        reference_points_upright: np.ndarray | None = None
        if four_frame_scan:
            reference_points = process_capture_geometry(
                raw_points,
                angle_deg=angle,
                center_xz=args.center_xz,
                radius_mm=args.radius_mm,
                margin_mm=args.margin_mm,
                min_height_mm=None,
                max_height_mm=args.max_height_mm,
                axis_point_mm=args.axis_point_mm,
                axis_direction=args.axis_direction,
                angle_sign=args.angle_sign,
                voxel_mm=args.voxel_mm,
                neighbors=args.neighbors,
                std_ratio=args.std_ratio,
            )
            reference_points_upright = align_points_to_axis_frame(
                reference_points,
                axis_point_mm=resolved_axis_point,
                axis_direction=resolved_axis_direction,
            )
        points = process_capture_geometry(
            source_points,
            angle_deg=angle,
            center_xz=args.center_xz,
            radius_mm=args.radius_mm,
            margin_mm=args.margin_mm,
            min_height_mm=args.min_height_mm,
            max_height_mm=args.max_height_mm,
            axis_point_mm=args.axis_point_mm,
            axis_direction=args.axis_direction,
            angle_sign=args.angle_sign,
            voxel_mm=args.voxel_mm,
            neighbors=args.neighbors,
            std_ratio=args.std_ratio,
        )
        points_upright = align_points_to_axis_frame(
            points,
            axis_point_mm=resolved_axis_point,
            axis_direction=resolved_axis_direction,
        )
        if four_frame_scan:
            points_upright, base_filter = remove_turntable_base_plane(
                points_upright,
                reference_radius_mm=effective_reference_radius_mm,
                reference_points_upright=reference_points_upright,
            )
            base_filter.update(
                {
                    "frame_index": frame_index,
                    "registration_angle_deg": float(angle),
                    "source_ply": str(path),
                }
            )
            base_filter_results.append(base_filter)
            if mask_paths and not base_filter["available"]:
                reason = str(base_filter["reason"])
                _raise_measurement_unavailable(
                    args.summary_json,
                    reason,
                    measurement_quality={
                        "foreground": {
                            "available": bool(mask_paths),
                            "reason": "" if mask_paths else "foreground_segmentation_unavailable",
                            "frames": foreground_results,
                        },
                        "background_filter": {
                            "base_plane_removed": False,
                            "foreground_segmentation_available": bool(mask_paths),
                            "reason": reason,
                            "frames": base_filter_results,
                        },
                    },
                    output_path=args.output,
                )
            if len(points_upright) == 0:
                _raise_measurement_unavailable(
                    args.summary_json,
                    "turntable_base_filter_removed_all_points",
                    measurement_quality={
                        "foreground": {
                            "available": bool(mask_paths),
                            "reason": "" if mask_paths else "foreground_segmentation_unavailable",
                            "frames": foreground_results,
                        },
                        "background_filter": {
                            "base_plane_removed": True,
                            "foreground_segmentation_available": bool(mask_paths),
                            "frames": base_filter_results,
                        },
                    },
                    output_path=args.output,
                )
        if mask is not None and depth is not None:
            foreground_quality = evaluate_foreground_quality(
                mask.reshape(320, 320),
                depth,
                points_upright,
            )
            foreground_quality.update(
                {
                    "frame_index": frame_index,
                    "registration_angle_deg": float(angle),
                    "source_ply": str(path),
                }
            )
            foreground_results.append(foreground_quality)
            if four_frame_scan and not foreground_quality["available"]:
                reason = str(foreground_quality["reason"])
                _raise_measurement_unavailable(
                    args.summary_json,
                    reason,
                    measurement_quality={
                        "foreground": {
                            "available": False,
                            "reason": reason,
                            "failed_frame_index": frame_index,
                            "frames": foreground_results,
                        }
                    },
                    output_path=args.output,
                )
        all_points.append(points_upright)
        if four_frame_scan:
            alternate_points = process_capture_geometry(
                source_points,
                angle_deg=angle,
                center_xz=args.center_xz,
                radius_mm=args.radius_mm,
                margin_mm=args.margin_mm,
                min_height_mm=args.min_height_mm,
                max_height_mm=args.max_height_mm,
                axis_point_mm=args.axis_point_mm,
                axis_direction=args.axis_direction,
                angle_sign=-_angle_sign(args.angle_sign),
                voxel_mm=args.voxel_mm,
                neighbors=args.neighbors,
                std_ratio=args.std_ratio,
            )
            alternate_reference_points = process_capture_geometry(
                raw_points,
                angle_deg=angle,
                center_xz=args.center_xz,
                radius_mm=args.radius_mm,
                margin_mm=args.margin_mm,
                min_height_mm=None,
                max_height_mm=args.max_height_mm,
                axis_point_mm=args.axis_point_mm,
                axis_direction=args.axis_direction,
                angle_sign=-_angle_sign(args.angle_sign),
                voxel_mm=args.voxel_mm,
                neighbors=args.neighbors,
                std_ratio=args.std_ratio,
            )
            alternate_points_upright = align_points_to_axis_frame(
                alternate_points,
                axis_point_mm=resolved_axis_point,
                axis_direction=resolved_axis_direction,
            )
            alternate_reference_upright = align_points_to_axis_frame(
                alternate_reference_points,
                axis_point_mm=resolved_axis_point,
                axis_direction=resolved_axis_direction,
            )
            alternate_filtered, _alternate_base_filter = remove_turntable_base_plane(
                alternate_points_upright,
                reference_radius_mm=effective_reference_radius_mm,
                reference_points_upright=alternate_reference_upright,
            )
            alternate_sign_points.append(alternate_filtered)
        transform = registration_transform_matrix(
            registration_angle_deg=angle,
            axis_point_mm=resolved_axis_point,
            axis_direction=resolved_axis_direction,
            angle_sign=args.angle_sign,
        )
        registration_frames.append(
            {
                "source_ply": str(path),
                "registration_angle_deg": float(angle),
                "inverse_rotation_deg": -float(angle) * _angle_sign(args.angle_sign),
                "angle_sign": _angle_sign(args.angle_sign),
                "points_registered": int(len(points)),
                "transform_convention": "column_vector_4x4",
                "transform_to_turntable_upright": np.round(transform, 12).tolist(),
            }
        )
        print(f"capture angle={angle:g} path={path} kept={len(points)}")

    if not all_points:
        raise ValueError("no captures processed")

    if four_frame_scan and not mask_paths and args.allow_geometry_measurement:
        failed_base_frames = [
            frame for frame in base_filter_results if frame.get("available") is not True
        ]
        if failed_base_frames:
            detail = str(failed_base_frames[0].get("reason") or "base_plane_unavailable")
            measurement_unavailable_reason = f"geometry_base_plane_unavailable:{detail}"
        else:
            geometry_foreground_available = True

    if four_frame_scan:
        registration_rmse_limit = (
            REGISTRATION_MAX_RMSE_MM
            if mask_paths
            else REGISTRATION_GEOMETRY_MAX_RMSE_MM
        )
        registration_quality = evaluate_registration_quality(
            all_points,
            max_rmse_mm=registration_rmse_limit,
        )
        alternate_sign_quality = evaluate_registration_quality(
            alternate_sign_points,
            max_rmse_mm=registration_rmse_limit,
        )
        angle_sign_validation = evaluate_angle_sign_validation(
            registration_quality,
            alternate_sign_quality,
            selected_sign=args.angle_sign,
        )
        if angle_sign_validation["reason"] == "alternate_angle_sign_materially_better":
            _raise_measurement_unavailable(
                args.summary_json,
                "alternate_angle_sign_materially_better",
                measurement_quality={
                    "foreground": {
                        "available": True,
                        "reason": "",
                        "frames": foreground_results,
                    },
                    "registration": registration_quality,
                    "angle_sign_validation": angle_sign_validation,
                    "background_filter": {
                        "base_plane_removed": True,
                        "foreground_segmentation_available": bool(mask_paths),
                        "frames": base_filter_results,
                    },
                },
                output_path=args.output,
            )
        if not registration_quality["available"]:
            reason = str(registration_quality["reason"])
            _raise_measurement_unavailable(
                args.summary_json,
                reason,
                measurement_quality={
                    "foreground": {
                        "available": True,
                        "reason": "",
                        "frames": foreground_results,
                    },
                    "registration": registration_quality,
                    "angle_sign_validation": angle_sign_validation,
                    "background_filter": {
                        "base_plane_removed": True,
                        "foreground_segmentation_available": bool(mask_paths),
                        "frames": base_filter_results,
                    },
                },
                output_path=args.output,
            )
    else:
        registration_quality = {
            "available": False,
            "reason": "four_frame_registration_not_applicable",
            "frames": [],
        }
        angle_sign_validation = {
            "available": False,
            "reason": "four_frame_registration_not_applicable",
            "selected_sign": _angle_sign(args.angle_sign),
            "alternate_sign": -_angle_sign(args.angle_sign),
            "alternate_materially_better": False,
            "selected": {},
            "alternate": {},
            "thresholds": {},
        }

    merged = np.vstack(all_points)
    merged = filter_cloud(
        merged,
        voxel_mm=args.voxel_mm,
        neighbors=args.neighbors,
        std_ratio=args.std_ratio,
    )
    if len(merged) == 0:
        raise ValueError("turntable merge kept zero points after filtering")
    component_filter: dict[str, object] = {
        "available": False,
        "reason": "four_frame_component_filter_not_applicable",
        "method": "dominant-density-connected-component",
    }
    if four_frame_scan and not mask_paths:
        component_points, component_filter = keep_dominant_connected_foreground(merged)
        if component_filter["available"]:
            merged = component_points
        else:
            component_reason = str(
                component_filter.get("reason") or "foreground_component_unavailable"
            )
            if measurement_unavailable_reason is None:
                measurement_unavailable_reason = f"foreground_component_unavailable:{component_reason}"
            geometry_foreground_available = False
    elif four_frame_scan:
        component_filter = {
            "available": True,
            "reason": "npu_foreground_component_filter_not_required",
            "method": "npu-mask",
        }
    horizontal_axis_canonicalization = {
        "method": "major-horizontal-axis-to-x",
        "percentile": HORIZONTAL_BOUNDS_PERCENTILE,
        "swapped": False,
        "rotation_about_y_deg": 0.0,
    }
    if four_frame_scan:
        merged, horizontal_axis_canonicalization = canonicalize_horizontal_axes(
            merged,
            percentile=HORIZONTAL_BOUNDS_PERCENTILE,
        )
    registration = {
        "input_axis_point_mm": [float(value) for value in resolved_axis_point],
        "input_axis_direction": np.round(resolved_axis_unit, 12).tolist(),
        "angle_sign": _angle_sign(args.angle_sign),
        "result_axis_direction": [0.0, 1.0, 0.0],
        "frames": registration_frames,
        "quality": registration_quality,
        "angle_sign_validation": angle_sign_validation,
        "horizontal_axis_canonicalization": horizontal_axis_canonicalization,
    }
    component_foreground_available = bool(component_filter.get("available")) if four_frame_scan else True
    trusted_foreground_available = (
        (bool(mask_paths) or geometry_foreground_available)
        and component_foreground_available
    )
    foreground_source = (
        "npu_mask" if mask_paths else (
            "geometry_cylinder_base_removed" if geometry_foreground_available else None
        )
    )
    measurement_quality = {
        "foreground": {
            "available": trusted_foreground_available,
            "source": foreground_source,
            "reason": "" if trusted_foreground_available else (
                measurement_unavailable_reason or "foreground_quality_not_applicable"
            ),
            "frames": foreground_results,
            "component_filter": component_filter,
        },
        "registration": registration_quality,
        "angle_sign_validation": angle_sign_validation,
        "background_filter": {
            "base_plane_removed": four_frame_scan,
            "foreground_segmentation_available": bool(mask_paths),
            "foreground_source": foreground_source,
            "reason": "" if trusted_foreground_available else (
                measurement_unavailable_reason or "foreground_segmentation_not_applicable"
            ),
            "frames": base_filter_results,
            "component_filter": component_filter,
        },
    }
    if measurement_unavailable_reason is None:
        summary = build_measurement_summary(
            merged,
            registration=registration,
            reference_plane_y_mm=0.0 if four_frame_scan else None,
            horizontal_percentile=HORIZONTAL_BOUNDS_PERCENTILE if four_frame_scan else None,
        )
    else:
        summary = build_unavailable_measurement_summary(
            measurement_unavailable_reason,
            measurement_quality=measurement_quality,
        )
        args.output = geometry_debug_output_path(args.output)
    pcd = make_point_cloud(merged)
    o3d = _load_open3d()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    temporary_output = args.output.with_name(f".{args.output.stem}.tmp{args.output.suffix}")
    if not o3d.io.write_point_cloud(str(temporary_output), pcd):
        raise OSError(f"failed to write merged point cloud: {args.output}")
    temporary_output.replace(args.output)

    summary.update({
        "filter_mode": "npu_mask" if mask_paths else (
            "geometry_cylinder_base_removed" if geometry_foreground_available else "geometry_roi"
        ),
        "pointcloud_source": "npu_mask" if mask_paths else (
            "geometry_cylinder_base_removed" if geometry_foreground_available else "geometry_roi"
        ),
        "foreground_available": trusted_foreground_available,
        "final_result_available": trusted_foreground_available,
        "final_result_reason": "" if trusted_foreground_available else measurement_unavailable_reason,
        "measurement_quality": measurement_quality,
        "output_ply": str(args.output),
        "roi": {
            "radius_mm": float(args.radius_mm),
            "edge_margin_mm": float(args.margin_mm),
            "effective_radius_mm": max(float(args.radius_mm) - float(args.margin_mm), 0.0),
            "min_height_mm": float(args.min_height_mm),
            "max_height_mm": float(args.max_height_mm),
            "axis_point_mm": [float(value) for value in resolved_axis_point],
            "axis_direction": np.round(resolved_axis_unit, 12).tolist(),
        },
    })
    if measurement_unavailable_reason is not None:
        summary["pointcloud"] = {
            "available": True,
            "source": "geometry_roi",
            "points_filtered": int(len(merged)),
            "reason": "",
        }
    if args.summary_json is not None:
        write_measurement_summary(args.summary_json, summary)
    print(f"merged_points={len(merged)}")
    print(f"aabb_min_mm={summary['aabb_min_mm']}")
    print(f"aabb_max_mm={summary['aabb_max_mm']}")
    print(f"aabb_size_mm_xyz={summary['size_mm_xyz']}")
    if args.summary_json is not None:
        print(f"summary_json={args.summary_json}")
    print(f"output={args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
