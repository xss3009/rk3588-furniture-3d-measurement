"""Generate binary segmentation pseudo-labels from registered world points."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

import numpy as np


@dataclass(frozen=True)
class TurntableCalibration:
    """Turntable plane in the same millimetre world frame as the input points."""

    center_world_mm: tuple[float, float, float]
    plane_normal_world: tuple[float, float, float]
    radius_mm: float = 122.0

    def __post_init__(self) -> None:
        center = np.asarray(self.center_world_mm, dtype=np.float64)
        normal = np.asarray(self.plane_normal_world, dtype=np.float64)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError("center_world_mm must contain three finite values")
        if normal.shape != (3,) or not np.isfinite(normal).all():
            raise ValueError("plane_normal_world must contain three finite values")
        norm = float(np.linalg.norm(normal))
        if norm == 0.0:
            raise ValueError("plane_normal_world must be non-zero")
        if not np.isfinite(self.radius_mm) or self.radius_mm <= 0.0:
            raise ValueError("radius_mm must be positive")
        object.__setattr__(self, "center_world_mm", tuple(float(value) for value in center))
        object.__setattr__(self, "plane_normal_world", tuple(float(value) for value in normal / norm))
        object.__setattr__(self, "radius_mm", float(self.radius_mm))

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "TurntableCalibration":
        return cls(
            center_world_mm=tuple(value["center_world_mm"]),
            plane_normal_world=tuple(value["plane_normal_world"]),
            radius_mm=float(value.get("radius_mm", 122.0)),
        )


@dataclass(frozen=True)
class PseudoLabels:
    background: np.ndarray
    foreground: np.ndarray
    ignore: np.ndarray
    class_ids: np.ndarray


def _cross_dilate(mask: np.ndarray, radius: int) -> np.ndarray:
    result = mask.copy()
    frontier = mask.copy()
    for _ in range(radius):
        expanded = frontier.copy()
        expanded[1:, :] |= frontier[:-1, :]
        expanded[:-1, :] |= frontier[1:, :]
        expanded[:, 1:] |= frontier[:, :-1]
        expanded[:, :-1] |= frontier[:, 1:]
        frontier = expanded & ~result
        result |= expanded
    return result


def _depth_jump_boundaries(depth_mm: np.ndarray, valid: np.ndarray, threshold_mm: float) -> np.ndarray:
    boundary = np.zeros(depth_mm.shape, dtype=bool)
    if threshold_mm <= 0.0:
        return boundary

    horizontal = valid[:, 1:] & valid[:, :-1]
    horizontal &= np.abs(depth_mm[:, 1:] - depth_mm[:, :-1]) > threshold_mm
    boundary[:, 1:] |= horizontal
    boundary[:, :-1] |= horizontal

    vertical = valid[1:, :] & valid[:-1, :]
    vertical &= np.abs(depth_mm[1:, :] - depth_mm[:-1, :]) > threshold_mm
    boundary[1:, :] |= vertical
    boundary[:-1, :] |= vertical
    return boundary


def generate_pseudo_labels(
    depth_mm: np.ndarray,
    world_points_mm: np.ndarray,
    calibration: TurntableCalibration,
    *,
    min_height_mm: float = 2.0,
    max_height_mm: float = 400.0,
    boundary_depth_jump_mm: float = 20.0,
    boundary_dilation_px: int = 1,
) -> PseudoLabels:
    """Classify pixels as background, foreground, or ignore."""
    depth = np.asarray(depth_mm)
    points = np.asarray(world_points_mm)
    if depth.ndim != 2:
        raise ValueError("depth_mm must be an HxW array")
    if points.shape != depth.shape + (3,):
        raise ValueError("world_points_mm must have shape HxWx3 matching depth_mm")
    if min_height_mm > max_height_mm:
        raise ValueError("min_height_mm must not exceed max_height_mm")
    if boundary_depth_jump_mm < 0.0:
        raise ValueError("boundary_depth_jump_mm must be non-negative")
    if boundary_dilation_px < 0:
        raise ValueError("boundary_dilation_px must be non-negative")

    valid_depth = np.isfinite(depth) & (depth > 0.0)
    valid_points = np.isfinite(points).all(axis=2)
    valid = valid_depth & valid_points

    center = np.asarray(calibration.center_world_mm, dtype=np.float64)
    normal = np.asarray(calibration.plane_normal_world, dtype=np.float64)
    relative = points.astype(np.float64, copy=False) - center
    height = np.einsum("ijk,k->ij", relative, normal)
    radial_vector = relative - height[..., None] * normal
    radial_distance = np.linalg.norm(radial_vector, axis=2)

    geometric_foreground = (
        (radial_distance <= calibration.radius_mm)
        & (height >= float(min_height_mm))
        & (height <= float(max_height_mm))
    )
    invalid = ~valid
    ignore = _cross_dilate(invalid, int(boundary_dilation_px))
    ignore |= _depth_jump_boundaries(depth, valid, float(boundary_depth_jump_mm))
    foreground = valid & geometric_foreground & ~ignore
    background = ~foreground & ~ignore

    class_ids = np.zeros(depth.shape, dtype=np.uint8)
    class_ids[foreground] = 1
    class_ids[ignore] = 255
    return PseudoLabels(
        background=background,
        foreground=foreground,
        ignore=ignore,
        class_ids=class_ids,
    )
