#!/usr/bin/env python3
"""Measure an upright turntable point cloud and emit measurement.json data."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence

import numpy as np

from turntable_scan import build_measurement_summary, write_measurement_summary


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("ply", type=Path)
    parser.add_argument(
        "--voxel",
        type=float,
        default=5.0,
        help="voxel size in mm",
    )
    parser.add_argument("--neighbors", type=int, default=30)
    parser.add_argument("--std", type=float, default=2.0)
    parser.add_argument("--percentile", type=float, default=0.99)
    parser.add_argument("--summary-json", type=Path, default=None)
    return parser


def _load_open3d():
    import open3d as o3d

    return o3d


def load_filtered_points(
    path: Path,
    *,
    voxel_mm: float,
    neighbors: int,
    std_ratio: float,
) -> tuple[np.ndarray, dict[str, int]]:
    o3d = _load_open3d()
    point_cloud = o3d.io.read_point_cloud(str(path))
    points_raw = len(point_cloud.points)
    if voxel_mm > 0:
        point_cloud = point_cloud.voxel_down_sample(float(voxel_mm))
    points_voxel = len(point_cloud.points)
    if neighbors > 0 and points_voxel > 0:
        point_cloud, _ = point_cloud.remove_statistical_outlier(
            nb_neighbors=int(neighbors),
            std_ratio=float(std_ratio),
        )
    points = np.asarray(point_cloud.points)
    return points, {
        "points_raw": int(points_raw),
        "points_voxel": int(points_voxel),
        "points_filtered": int(len(points)),
    }


def measure_point_cloud(
    points: np.ndarray,
    *,
    points_raw: int,
    percentile: float = 0.99,
) -> dict[str, object]:
    keep = float(percentile)
    if not math_is_finite(keep) or not 0.0 < keep <= 1.0:
        raise ValueError("percentile must be finite and in the interval (0, 1]")
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("points must be an Nx3 array")
    if len(pts) == 0:
        return build_measurement_summary(pts, points_raw=points_raw)
    if not np.all(np.isfinite(pts)):
        return build_measurement_summary(pts, points_raw=points_raw)

    low_quantile = (1.0 - keep) / 2.0
    high_quantile = 1.0 - low_quantile
    minimum = np.quantile(pts, low_quantile, axis=0)
    maximum = np.quantile(pts, high_quantile, axis=0)
    summary = build_measurement_summary(
        pts,
        method="percentile-aabb" if keep < 1.0 else "open3d-aabb",
        aabb_min_mm=minimum,
        aabb_max_mm=maximum,
        points_raw=points_raw,
    )
    summary["percentile_keep"] = keep
    return summary


def math_is_finite(value: float) -> bool:
    return bool(np.isfinite(value))


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.voxel < 0.0:
        raise ValueError("voxel must be non-negative")
    if args.neighbors < 0:
        raise ValueError("neighbors must be non-negative")
    if not np.isfinite(args.std) or args.std <= 0.0:
        raise ValueError("std must be finite and positive")

    points, filter_evidence = load_filtered_points(
        args.ply,
        voxel_mm=args.voxel,
        neighbors=args.neighbors,
        std_ratio=args.std,
    )
    summary = measure_point_cloud(
        points,
        points_raw=filter_evidence["points_raw"],
        percentile=args.percentile,
    )
    summary.update(
        {
            "source_ply": str(args.ply),
            "points_voxel": filter_evidence["points_voxel"],
            "filter": {
                "voxel_mm": float(args.voxel),
                "neighbors": int(args.neighbors),
                "std_ratio": float(args.std),
            },
        }
    )
    if args.summary_json is not None:
        write_measurement_summary(args.summary_json, summary)
    print(json.dumps(summary, ensure_ascii=False, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
