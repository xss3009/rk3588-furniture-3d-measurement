#!/usr/bin/env python3
"""CLI for leakage-free session-level dataset splitting."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
from typing import Any, Mapping, Sequence

from npu.dataset_split import split_records_by_session
from npu.quality_gates import (
    FORMAL_ARTIFACT_PATH_FIELDS,
    FORMAL_CONTENT_HASH_FIELDS,
    QualityGateError,
    SESSION_CONTRACT_PATH_FIELD,
    load_formal_session_contract,
    validate_formal_training_provenance,
)
from npu.segmentation_data import ManifestRecord, validate_split_leakage


MANIFEST_PATH_FIELDS = FORMAL_ARTIFACT_PATH_FIELDS
_SOURCE_ENTRY_FIELD = "__npu_split_source_entry__"
_SESSION_CONTRACT_ENTRY_FIELD = "__npu_split_session_contract__"


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Split a JSONL manifest by session into train/val/test sets.")
    parser.add_argument(
        "--manifest",
        type=Path,
        action="append",
        required=True,
        help="Source JSONL manifest. Repeat once per formal capture session.",
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--seed", default="2026")
    return parser


def _read_jsonl(path: Path) -> list[ManifestRecord]:
    manifest_path = path.resolve()
    records: list[ManifestRecord] = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if not line.strip():
            continue
        try:
            value = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(
                f"manifest {manifest_path} line {line_number} is not valid JSON: {exc.msg}"
            ) from exc
        if not isinstance(value, dict):
            raise ValueError(f"manifest {manifest_path} line {line_number} must be a JSON object")
        records.append(
            ManifestRecord(
                manifest_path=manifest_path,
                line_number=line_number,
                root=manifest_path.parent,
                record=value,
            )
        )
    return records


def _resolve_source_record(entry: ManifestRecord, source_index: int) -> dict[str, Any]:
    for field in (
        _SOURCE_ENTRY_FIELD,
        _SESSION_CONTRACT_ENTRY_FIELD,
        SESSION_CONTRACT_PATH_FIELD,
    ):
        if field in entry.record:
            raise ValueError(f"{entry.context(field)} uses a reserved field name")
    resolved = dict(entry.record)
    for field in MANIFEST_PATH_FIELDS:
        resolved[field] = str(entry.resolve(field))
    resolved[_SOURCE_ENTRY_FIELD] = source_index
    resolved[_SESSION_CONTRACT_ENTRY_FIELD] = str(
        (entry.manifest_path.parent / "session.json").resolve()
    )
    return resolved


def _rebase_manifest_paths(
    records: Sequence[dict[str, Any]],
    *,
    output_manifest: Path,
    source_manifest: Path | None = None,
) -> list[dict[str, Any]]:
    """Keep relative artifact paths anchored to the manifest that contains them."""
    source_root = source_manifest.resolve().parent if source_manifest is not None else None
    output_root = output_manifest.resolve().parent
    rebased = []
    for record_index, record in enumerate(records, start=1):
        updated = {
            key: value
            for key, value in record.items()
            if key not in (_SOURCE_ENTRY_FIELD, _SESSION_CONTRACT_ENTRY_FIELD)
        }
        for field in MANIFEST_PATH_FIELDS:
            value = updated[field]
            if not isinstance(value, str) or not value.strip():
                raise ValueError(
                    f"manifest record {record_index} path field {field} must be a non-empty string"
                )
            source_path = Path(value)
            if source_path.is_absolute():
                artifact_path = source_path
            elif source_root is not None:
                artifact_path = source_root / source_path
            else:
                raise ValueError(
                    f"manifest record {record_index} path field {field} was not resolved before split"
                )
            try:
                relative_path = os.path.relpath(artifact_path.resolve(), start=output_root)
            except ValueError as exc:
                raise ValueError(
                    f"manifest record {record_index} path field {field} cannot be made relative "
                    f"to split manifest {output_manifest}: {value}"
                ) from exc
            updated[field] = Path(relative_path).as_posix()
        contract_path = Path(str(record[_SESSION_CONTRACT_ENTRY_FIELD])).resolve()
        updated[SESSION_CONTRACT_PATH_FIELD] = Path(
            os.path.relpath(contract_path, start=output_root)
        ).as_posix()
        rebased.append(updated)
    return rebased


def _load_source_session_contract_bindings(
    entries: Sequence[ManifestRecord],
) -> list[Any]:
    contracts = {}
    bindings = []
    for entry in entries:
        path = (entry.manifest_path.parent / "session.json").resolve()
        contract = contracts.get(path)
        if contract is None:
            contract = load_formal_session_contract(
                path,
                session_id=entry.record.get("session_id"),
            )
            contracts[path] = contract
        bindings.append((entry.record, contract, path))
    return bindings


def _validate_output_contract_paths(records: Sequence[Mapping[str, Any]], output_dir: Path) -> None:
    dataset_root = output_dir.resolve().parent
    for index, record in enumerate(records, start=1):
        contract_path = Path(str(record[_SESSION_CONTRACT_ENTRY_FIELD])).resolve()
        session_id = record.get("session_id")
        if contract_path.name != "session.json":
            raise QualityGateError(
                f"record {index} session_id={session_id!r} field=session_contract_path "
                f"actual={str(contract_path)!r}: contract filename must be session.json"
            )
        try:
            contract_path.relative_to(dataset_root)
        except ValueError as exc:
            raise QualityGateError(
                f"record {index} session_id={session_id!r} field=session_contract_path "
                f"actual={str(contract_path)!r}: contract is outside controlled dataset root "
                f"{dataset_root}"
            ) from exc


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    source_entries = [entry for manifest in args.manifest for entry in _read_jsonl(manifest)]
    resolved_records = [
        _resolve_source_record(entry, source_index)
        for source_index, entry in enumerate(source_entries)
    ]
    splits = split_records_by_session(resolved_records, seed=args.seed)
    split_entries = {
        split_name: [
            ManifestRecord(
                manifest_path=source_entries[int(record[_SOURCE_ENTRY_FIELD])].manifest_path,
                line_number=source_entries[int(record[_SOURCE_ENTRY_FIELD])].line_number,
                root=source_entries[int(record[_SOURCE_ENTRY_FIELD])].root,
                record=record,
            )
            for record in records
        ]
        for split_name, records in splits.items()
    }
    validate_split_leakage(
        split_entries,
        artifact_fields=MANIFEST_PATH_FIELDS,
        content_fields=FORMAL_CONTENT_HASH_FIELDS,
        shared_within_session_fields=("calibration_path",),
    )
    try:
        _validate_output_contract_paths(resolved_records, args.output_dir)
        validate_formal_training_provenance(
            _load_source_session_contract_bindings(source_entries),
        )
    except QualityGateError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    args.output_dir.mkdir(parents=True, exist_ok=True)
    summary: dict[str, dict[str, int]] = {}
    for split_name, records in splits.items():
        output_path = args.output_dir / f"{split_name}.jsonl"
        output_records = _rebase_manifest_paths(
            records,
            output_manifest=output_path,
        )
        output_path.write_text(
            "".join(
                json.dumps(record, ensure_ascii=True, sort_keys=True) + "\n"
                for record in output_records
            ),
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
