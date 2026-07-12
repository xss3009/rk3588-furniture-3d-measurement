#!/usr/bin/env python3
"""
Turntable point-cloud cleanup and merge helper.

The calibrated turntable axis may have any 3D orientation. Legacy X/Z-center
functions remain available and map to a Y-axis turntable. PLY units are mm.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Sequence

import numpy as np

from turntable_calibration import load_turntable_roi


ROI_RADIUS_MM = 125.0
ROI_EDGE_MARGIN_MM = 3.0
ROI_MIN_HEIGHT_MM = 2.0
ROI_MAX_HEIGHT_MM = 400.0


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
        mask &= axial_distance >= float(min_height_mm)
    if max_height_mm is not None:
        mask &= axial_distance <= float(max_height_mm)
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
    theta = math.radians(float(angle_deg))
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    parallel_scale = relative @ axis_unit
    return (
        relative * cos_t
        + np.cross(axis_unit, relative) * sin_t
        + parallel_scale[:, None] * axis_unit * (1.0 - cos_t)
        + axis_point
    )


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
        angle_deg=-float(angle_deg),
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
        "--turntable-roi",
        type=Path,
        default=None,
        help="Strict turntable_roi.json used by production merges.",
    )
    parser.add_argument("--center-xz", type=parse_center, default=(0.0, 0.0), help="Turntable center in mm as X,Z.")
    parser.add_argument("--axis-point-mm", type=parse_vector3, default=None, help="A point on the 3D turntable axis in mm as X,Y,Z.")
    parser.add_argument("--axis-direction", type=parse_vector3, default=None, help="Turntable axis direction as X,Y,Z.")
    parser.add_argument("--radius-mm", type=float, default=ROI_RADIUS_MM, help="Cylindrical ROI radius in mm.")
    parser.add_argument("--margin-mm", type=float, default=ROI_EDGE_MARGIN_MM, help="Safety margin subtracted from ROI radius.")
    parser.add_argument("--min-height-mm", type=float, default=ROI_MIN_HEIGHT_MM, help="Minimum axial height to keep.")
    parser.add_argument("--max-height-mm", type=float, default=ROI_MAX_HEIGHT_MM, help="Maximum axial height to keep.")
    parser.add_argument("--voxel-mm", type=float, default=1.0, help="Voxel down-sampling size after crop/rotation.")
    parser.add_argument("--neighbors", type=int, default=30, help="Statistical outlier neighbor count.")
    parser.add_argument("--std-ratio", type=float, default=2.0, help="Statistical outlier standard deviation ratio.")
    parser.add_argument("--output", type=Path, default=Path("merged_turntable.ply"), help="Output merged PLY path.")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if (args.axis_point_mm is None) != (args.axis_direction is None):
        parser.error("--axis-point-mm and --axis-direction must be provided together")
    if args.turntable_roi is not None:
        calibration = load_turntable_roi(args.turntable_roi)
        args.axis_point_mm = calibration.axis.point_mm
        args.axis_direction = calibration.axis.direction
        args.radius_mm = calibration.roi.radius_mm
        args.margin_mm = calibration.roi.edge_margin_mm
        args.min_height_mm = calibration.roi.min_height_mm
        args.max_height_mm = calibration.roi.max_height_mm
    if args.radius_mm <= 0.0:
        parser.error("--radius-mm must be positive; full-frame production merges are forbidden")
    all_points: list[np.ndarray] = []

    for angle, path in args.capture:
        points, _ = read_points(path)
        points = process_capture_geometry(
            points,
            angle_deg=angle,
            center_xz=args.center_xz,
            radius_mm=args.radius_mm,
            margin_mm=args.margin_mm,
            min_height_mm=args.min_height_mm,
            max_height_mm=args.max_height_mm,
            axis_point_mm=args.axis_point_mm,
            axis_direction=args.axis_direction,
            voxel_mm=args.voxel_mm,
            neighbors=args.neighbors,
            std_ratio=args.std_ratio,
        )
        all_points.append(points)
        print(f"capture angle={angle:g} path={path} kept={len(points)}")

    if not all_points:
        raise ValueError("no captures processed")

    merged = np.vstack(all_points)
    merged = filter_cloud(
        merged,
        voxel_mm=args.voxel_mm,
        neighbors=args.neighbors,
        std_ratio=args.std_ratio,
    )
    if len(merged) == 0:
        raise ValueError("turntable merge kept zero points after filtering")
    pcd = make_point_cloud(merged)
    o3d = _load_open3d()
    if not o3d.io.write_point_cloud(str(args.output), pcd):
        raise OSError(f"failed to write merged point cloud: {args.output}")

    mins = merged.min(axis=0)
    maxs = merged.max(axis=0)
    extent = maxs - mins
    print(f"merged_points={len(merged)}")
    print(f"aabb_min_mm={np.round(mins, 3).tolist()}")
    print(f"aabb_max_mm={np.round(maxs, 3).tolist()}")
    print(f"aabb_size_mm_xyz={np.round(extent, 3).tolist()}")
    print(f"output={args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
