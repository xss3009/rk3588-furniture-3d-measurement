#!/usr/bin/env python3
"""CLI for depth/world-point pseudo-label generation."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence

import numpy as np

from npu.pseudo_labels import TurntableCalibration, generate_pseudo_labels


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Generate binary pseudo-labels from registered depth and world points.")
    parser.add_argument("--input", type=Path, required=True, help="NPZ containing depth_mm and world_points_mm arrays.")
    parser.add_argument("--calibration", type=Path, required=True, help="Turntable calibration JSON.")
    parser.add_argument("--output", type=Path, required=True, help="Output NPZ path.")
    parser.add_argument("--min-height-mm", type=float, default=5.0)
    parser.add_argument("--max-height-mm", type=float, default=400.0)
    parser.add_argument("--boundary-depth-jump-mm", type=float, default=20.0)
    parser.add_argument("--boundary-dilation-px", type=int, default=1)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    calibration_data = json.loads(args.calibration.read_text(encoding="utf-8"))
    calibration = TurntableCalibration.from_mapping(calibration_data)
    with np.load(args.input) as input_data:
        if "depth_mm" not in input_data or "world_points_mm" not in input_data:
            raise ValueError("input NPZ must contain depth_mm and world_points_mm")
        labels = generate_pseudo_labels(
            input_data["depth_mm"],
            input_data["world_points_mm"],
            calibration,
            min_height_mm=args.min_height_mm,
            max_height_mm=args.max_height_mm,
            boundary_depth_jump_mm=args.boundary_depth_jump_mm,
            boundary_dilation_px=args.boundary_dilation_px,
        )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        args.output,
        background=labels.background,
        foreground=labels.foreground,
        ignore=labels.ignore,
        class_ids=labels.class_ids,
    )
    print(
        f"output={args.output} background={int(labels.background.sum())} "
        f"foreground={int(labels.foreground.sum())} ignore={int(labels.ignore.sum())}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
