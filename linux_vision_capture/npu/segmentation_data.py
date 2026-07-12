"""JSONL-backed image and segmentation-label dataset."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Sequence

import numpy as np
from PIL import Image
import torch
from torch.utils.data import Dataset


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
            records.append(record)
        return records

    def _resolve(self, value: str) -> Path:
        path = Path(value)
        return path if path.is_absolute() else self.root / path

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
        image_path = self._resolve(str(record[self.image_field]))
        label_path = self._resolve(str(record[self.label_field]))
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
