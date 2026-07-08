#!/usr/bin/env python3
"""
Turntable point-cloud cleanup and merge helper.

Coordinate convention:
- X/Z are the turntable plane axes.
- Y is the height axis.
- PLY units are millimetres.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Sequence

import numpy as np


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
    pts = np.asarray(points)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("points must be an Nx3 array")

    if float(radius_mm) <= 0:
        mask = np.ones(len(pts), dtype=bool)
    else:
        cx, cz = center_xz
        effective_radius = max(float(radius_mm) - float(margin_mm), 0.0)
        dx = pts[:, 0] - cx
        dz = pts[:, 2] - cz
        mask = (dx * dx + dz * dz) <= effective_radius * effective_radius

    if min_height_mm is not None:
        mask &= pts[:, 1] >= float(min_height_mm)
    if max_height_mm is not None:
        mask &= pts[:, 1] <= float(max_height_mm)
    return pts[mask]


def inverse_turntable_rotation(
    points: np.ndarray,
    *,
    angle_deg: float,
    center_xz: tuple[float, float],
) -> np.ndarray:
    """Rotate points around the Y axis by angle_deg to map a capture to the zero frame."""
    pts = np.asarray(points)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("points must be an Nx3 array")

    theta = math.radians(float(angle_deg))
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    cx, cz = center_xz

    out = pts.copy()
    x = pts[:, 0] - cx
    z = pts[:, 2] - cz
    out[:, 0] = x * cos_t - z * sin_t + cx
    out[:, 2] = x * sin_t + z * cos_t + cz
    return out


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
    center_xz: tuple[float, float],
    radius_mm: float,
    margin_mm: float,
    min_height_mm: float | None,
    max_height_mm: float | None,
    voxel_mm: float,
    neighbors: int,
    std_ratio: float,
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
        voxel_mm=voxel_mm,
        neighbors=neighbors,
        std_ratio=std_ratio,
    )


def process_capture_geometry(
    points: np.ndarray,
    *,
    angle_deg: float,
    center_xz: tuple[float, float],
    radius_mm: float,
    margin_mm: float,
    min_height_mm: float | None,
    max_height_mm: float | None,
    voxel_mm: float = 1.0,
    neighbors: int = 30,
    std_ratio: float = 2.0,
) -> np.ndarray:
    cropped = crop_circular_platform(
        points,
        center_xz=center_xz,
        radius_mm=radius_mm,
        margin_mm=margin_mm,
        min_height_mm=min_height_mm,
        max_height_mm=max_height_mm,
    )
    rotated = inverse_turntable_rotation(
        cropped,
        angle_deg=-float(angle_deg),
        center_xz=center_xz,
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
    parser.add_argument("--center-xz", type=parse_center, default=(0.0, 0.0), help="Turntable center in mm as X,Z.")
    parser.add_argument("--radius-mm", type=float, default=0.0, help="Circular platform radius in mm. Set <=0 to disable X/Z circular crop.")
    parser.add_argument("--margin-mm", type=float, default=5.0, help="Safety margin subtracted from platform radius.")
    parser.add_argument("--min-height-mm", type=float, default=None, help="Minimum Y height to keep.")
    parser.add_argument("--max-height-mm", type=float, default=None, help="Maximum Y height to keep.")
    parser.add_argument("--voxel-mm", type=float, default=1.0, help="Voxel down-sampling size after crop/rotation.")
    parser.add_argument("--neighbors", type=int, default=30, help="Statistical outlier neighbor count.")
    parser.add_argument("--std-ratio", type=float, default=2.0, help="Statistical outlier standard deviation ratio.")
    parser.add_argument("--output", type=Path, default=Path("merged_turntable.ply"), help="Output merged PLY path.")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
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
    pcd = make_point_cloud(merged)
    o3d = _load_open3d()
    o3d.io.write_point_cloud(str(args.output), pcd)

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
