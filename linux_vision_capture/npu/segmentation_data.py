"""JSONL-backed image and segmentation-label dataset."""

from __future__ import annotations

from dataclasses import dataclass
import json
import os
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
from PIL import Image
import torch
from torch.utils.data import Dataset

from npu.quality_gates import cached_file_sha256


@dataclass(frozen=True)
class ManifestRecord:
    manifest_path: Path
    line_number: int
    root: Path
    record: Mapping[str, Any]

    @property
    def session_id(self) -> str:
        value = self.record.get("session_id")
        return value if isinstance(value, str) and value.strip() else "<missing>"

    def context(self, field: str) -> str:
        return (
            f"manifest {self.manifest_path} line {self.line_number} "
            f"session {self.session_id!r} field {field}"
        )

    def resolve(self, field: str) -> Path:
        value = self.record.get(field)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{self.context(field)} must be a non-empty string")
        path = Path(value)
        resolved = (path if path.is_absolute() else self.root / path).resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"{self.context(field)} does not exist: {resolved}")
        return resolved


def validate_split_leakage(
    splits: Mapping[str, Sequence[ManifestRecord]],
    *,
    artifact_fields: Sequence[str] = ("image_path", "label_path"),
    content_fields: Sequence[str] = ("image_path",),
    shared_within_session_fields: Sequence[str] = (),
    hash_cache: dict[str, str] | None = None,
) -> dict[str, int]:
    """Reject duplicate sessions, paths, and content within or across splits."""
    artifact_fields = tuple(artifact_fields)
    content_fields = tuple(content_fields)
    shared_fields = set(shared_within_session_fields)
    missing_content_fields = set(content_fields) - set(artifact_fields)
    if missing_content_fields:
        raise ValueError(
            f"content_fields must also be artifact_fields: {sorted(missing_content_fields)}"
        )
    if not content_fields:
        raise ValueError("content_fields must not be empty")
    missing_shared_fields = shared_fields - set(artifact_fields)
    if missing_shared_fields:
        raise ValueError(
            "shared_within_session_fields must also be artifact_fields: "
            f"{sorted(missing_shared_fields)}"
        )

    session_owners: dict[str, tuple[str, ManifestRecord]] = {}
    resolved_records: list[tuple[str, ManifestRecord, dict[str, Path]]] = []
    split_record_count = 0

    for split_name, entries in splits.items():
        for entry in entries:
            split_record_count += 1
            session_id = entry.session_id
            if session_id == "<missing>":
                raise ValueError(f"{entry.context('session_id')} must be a non-empty string")
            owner = session_owners.get(session_id)
            if owner is not None and owner[0] != split_name:
                raise ValueError(
                    "session leakage across splits: "
                    f"{owner[1].context('session_id')} belongs to {owner[0]!r} and conflicts with "
                    f"{entry.context('session_id')} in {split_name!r}"
                )
            session_owners.setdefault(session_id, (split_name, entry))
            resolved_records.append(
                (
                    split_name,
                    entry,
                    {field: entry.resolve(field) for field in artifact_fields},
                )
            )

    path_owners: dict[str, tuple[str, ManifestRecord, str, Path]] = {}
    for split_name, entry, paths in resolved_records:
        for field, path in paths.items():
            identity = os.path.normcase(str(path.resolve()))
            owner = path_owners.get(identity)
            if owner is not None:
                shared_in_session = (
                    field == owner[2]
                    and field in shared_fields
                    and entry.session_id == owner[1].session_id
                )
                if not shared_in_session:
                    raise ValueError(
                        f"resolved artifact duplicate for {field}: conflict owner "
                        f"{owner[1].context(owner[2])} resolves to {owner[3]} in "
                        f"{owner[0]!r}; conflicts with {entry.context(field)} resolving "
                        f"to {path} in {split_name!r}"
                    )
            else:
                path_owners[identity] = (split_name, entry, field, path)

    content_hash_cache = hash_cache if hash_cache is not None else {}
    hashed_identities: set[str] = set()
    hash_owners: dict[tuple[str, str], tuple[str, ManifestRecord, Path]] = {}
    content_combinations: set[tuple[str, ...]] = set()
    duplicate_stats = {field: 0 for field in content_fields}
    duplicate_combinations = 0
    content_conflict: tuple[
        str,
        str,
        ManifestRecord,
        Path,
        str,
        ManifestRecord,
        Path,
        str,
    ] | None = None
    for split_name, entry, paths in resolved_records:
        content_paths = tuple(paths[field] for field in content_fields)
        digests = []
        for field, path in zip(content_fields, content_paths):
            identity = os.path.normcase(str(path.resolve()))
            hashed_identities.add(identity)
            digest = cached_file_sha256(path, content_hash_cache)
            digests.append(digest)
            owner = hash_owners.get((field, digest))
            if owner is not None:
                duplicate_stats[field] += 1
                if content_conflict is None:
                    content_conflict = (
                        field,
                        owner[0],
                        owner[1],
                        owner[2],
                        split_name,
                        entry,
                        path,
                        digest,
                    )
            else:
                hash_owners[(field, digest)] = (split_name, entry, path)

        combination = tuple(digests)
        if combination in content_combinations:
            duplicate_combinations += 1
        else:
            content_combinations.add(combination)

    if content_conflict is not None:
        field, owner_split, owner_entry, owner_path, split_name, entry, path, digest = content_conflict
        stats_text = ", ".join(
            f"{field}={duplicate_stats[field]}" for field in content_fields
        ) + f", combinations={duplicate_combinations}"
        content_name = (
            "RGB+depth+dense"
            if content_fields == ("image_path", "depth_path", "dense_npz_path")
            else "+".join(content_fields)
        )
        raise ValueError(
            f"SHA256 {content_name} duplicate content for {field}: conflict owner "
            f"{owner_entry.context(field)} at {owner_path} in {owner_split!r}; conflicts with "
            f"{entry.context(field)} at {path} in {split_name!r}; "
            f"sha256={digest}; duplicate_stats={{{stats_text}}}"
        )

    summary = {
        "splits": len(splits),
        "records": split_record_count,
        "sessions": len(session_owners),
        "artifacts_hashed": len(hashed_identities),
        "duplicate_content_combinations": duplicate_combinations,
    }
    summary.update(
        {
            f"duplicate_{field}_content_hashes": count
            for field, count in duplicate_stats.items()
        }
    )
    return summary


class SegmentationManifestDataset(Dataset):
    def __init__(
        self,
        manifest_path: Path,
        *,
        input_size: Sequence[int],
        mean: Sequence[float],
        std: Sequence[float],
        image_field: str = "image_path",
        label_field: str = "label_path",
    ) -> None:
        self.manifest_path = Path(manifest_path)
        self.root = self.manifest_path.parent
        self.input_size = (int(input_size[0]), int(input_size[1]))
        self.mean = np.asarray(mean, dtype=np.float32).reshape(1, 1, 3)
        self.std = np.asarray(std, dtype=np.float32).reshape(1, 1, 3)
        self.image_field = image_field
        self.label_field = label_field
        self.record_line_numbers: list[int] = []
        self.entries: list[ManifestRecord] = []
        self.records = self._read_manifest()
        if not self.records:
            raise ValueError(f"empty training manifest: {self.manifest_path}")

    def _read_manifest(self) -> list[dict[str, Any]]:
        records = []
        for line_number, line in enumerate(self.manifest_path.read_text(encoding="utf-8").splitlines(), start=1):
            if not line.strip():
                continue
            record = json.loads(line)
            if not isinstance(record, dict) or self.image_field not in record or self.label_field not in record:
                raise ValueError(
                    f"manifest line {line_number} must contain {self.image_field} and {self.label_field}"
                )
            for field in (self.image_field, self.label_field):
                if not isinstance(record[field], str) or not record[field].strip():
                    raise ValueError(
                        f"manifest {self.manifest_path} line {line_number} path field {field} "
                        "must be a non-empty string"
                    )
            records.append(record)
            self.record_line_numbers.append(line_number)
            self.entries.append(
                ManifestRecord(
                    manifest_path=self.manifest_path,
                    line_number=line_number,
                    root=self.root,
                    record=record,
                )
            )
        return records

    def _resolve(self, value: str, *, field: str, line_number: int) -> Path:
        del value
        entry = self.entries[self.record_line_numbers.index(line_number)]
        return entry.resolve(field)

    @staticmethod
    def _load_label(path: Path) -> np.ndarray:
        suffix = path.suffix.lower()
        if suffix == ".npy":
            return np.load(path)
        if suffix == ".npz":
            with np.load(path) as values:
                if "class_ids" not in values:
                    raise ValueError(f"label NPZ has no class_ids array: {path}")
                return values["class_ids"]
        with Image.open(path) as image:
            return np.asarray(image)

    def __len__(self) -> int:
        return len(self.records)

    def __getitem__(self, index: int) -> tuple[torch.Tensor, torch.Tensor]:
        record = self.records[index]
        entry = self.entries[index]
        image_path = entry.resolve(self.image_field)
        label_path = entry.resolve(self.label_field)
        height, width = self.input_size
        with Image.open(image_path) as image_file:
            image = image_file.convert("RGB").resize((width, height), Image.Resampling.BILINEAR)
            image_array = np.asarray(image, dtype=np.float32) / 255.0
        label_array = self._load_label(label_path)
        label_image = Image.fromarray(np.asarray(label_array, dtype=np.uint8)).resize(
            (width, height), Image.Resampling.NEAREST
        )
        label_array = np.asarray(label_image, dtype=np.int64)
        unexpected = set(np.unique(label_array).tolist()) - {0, 1, 255}
        if unexpected:
            raise ValueError(f"label contains unsupported class ids {sorted(unexpected)}: {label_path}")
        image_array = (image_array - self.mean) / self.std
        image_tensor = torch.from_numpy(np.ascontiguousarray(image_array.transpose(2, 0, 1)))
        label_tensor = torch.from_numpy(np.ascontiguousarray(label_array))
        return image_tensor, label_tensor
