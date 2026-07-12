#!/usr/bin/env python3
"""CLI for leakage-free session-level dataset splitting."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Sequence

from npu.dataset_split import split_records_by_session


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Split a JSONL manifest by session into train/val/test sets.")
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--seed", default="2026")
    return parser


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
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
    splits = split_records_by_session(_read_jsonl(args.manifest), seed=args.seed)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    summary: dict[str, dict[str, int]] = {}
    for split_name, records in splits.items():
        output_path = args.output_dir / f"{split_name}.jsonl"
        output_path.write_text(
            "".join(json.dumps(record, ensure_ascii=True, sort_keys=True) + "\n" for record in records),
            encoding="utf-8",
        )
        summary[split_name] = {
            "records": len(records),
            "sessions": len({record["session_id"] for record in records}),
        }
    (args.output_dir / "split_summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
