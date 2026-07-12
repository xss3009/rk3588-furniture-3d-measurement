#!/usr/bin/env python3
"""Validate capture quality metadata without modifying source data."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any, Sequence

from npu.model_toolchain import DEFAULT_CONFIG_PATH, load_config, require_artifact
from npu.quality_gates import QualityGateError, validate_capture_records


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Validate depth, pose, stationary, and source gates in a dataset JSONL.")
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    parser.add_argument(
        "--allow-legacy-smoke",
        action="store_true",
        help="Allow legacy_unsynchronized source for pipeline smoke tests only.",
    )
    return parser


def _read_records(path: Path) -> list[dict[str, Any]]:
    records = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if not line.strip():
            continue
        value = json.loads(line)
        if not isinstance(value, dict):
            raise ValueError(f"manifest line {line_number} must be a JSON object")
        records.append(value)
    return records


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        manifest = require_artifact(args.manifest, "dataset manifest")
        config = load_config(args.config)
        summary = validate_capture_records(
            _read_records(manifest),
            minimum_depth_valid_ratio=float(config["quality_gates"]["roi_depth_valid_ratio_min"]),
            formal=not args.allow_legacy_smoke,
            formal_record_count_range=config["formal_data_collection"]["target_total_frames"],
            empty_turntable_record_count_range=config["formal_data_collection"]["empty_turntable_frames_range"],
            maximum_sync_delta_ms=float(config["quality_gates"]["rgb_depth_sync_delta_ms_max"]),
            base_dir=manifest.parent,
        )
        mode = "legacy-smoke" if args.allow_legacy_smoke else "formal"
        print(
            f"dataset quality OK: mode={mode} records={summary['records']} "
            f"sessions={summary['sessions']} empty={summary['empty_turntable_records']}"
        )
        return 0
    except (FileNotFoundError, ValueError, QualityGateError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
