from __future__ import annotations

from contextlib import redirect_stderr
import hashlib
import io
import inspect
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np
from PIL import Image


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from npu.segmentation_data import SegmentationManifestDataset
import npu.segmentation_data as segmentation_data
from npu.dataset_split import split_records_by_session
from npu.export_onnx import main as export_onnx_main
from npu.fast_scnn import FastSCNN
from npu.model_toolchain import DEFAULT_CONFIG_PATH
from npu.quality_gates import (
    FORMAL_ARTIFACT_PATH_FIELDS,
    QualityGateError,
    validate_capture_records,
)
from npu.split_dataset import main as split_dataset_main
from npu.train_fast_scnn import main as train_main


PATH_FIELDS = (
    "image_path",
    "depth_path",
    "depth_preview_path",
    "ply_path",
    "dense_npz_path",
    "label_path",
    "calibration_path",
)

TRUSTED_FORMAL_PROVENANCE = {
    "formal_training_eligible": True,
    "formal_training_eligibility_reason": "trusted production CLI motion and capture adapters",
    "evidence_trust": "trusted_production",
    "evidence_source": "production_cli",
    "dashboard_url": "http://127.0.0.1:8080",
    "dashboard_resolved_host": "127.0.0.1",
    "dashboard_source_mode": "trusted_loopback",
}
UNTRUSTED_CALLBACK_PROVENANCE = {
    "formal_training_eligible": False,
    "formal_training_eligibility_reason": (
        "injected callbacks are untrusted test evidence and cannot produce formal training data"
    ),
    "evidence_trust": "untrusted",
    "evidence_source": "callback_injection",
    "dashboard_url": None,
    "dashboard_resolved_host": None,
    "dashboard_source_mode": "injected_callbacks",
}


def _write_session_contract(
    session_dir: Path,
    session_id: str,
    provenance: dict[str, object],
) -> None:
    (session_dir / "session.json").write_text(
        json.dumps(
            {
                "session_id": session_id,
                "state": "complete",
                **provenance,
            }
        ),
        encoding="utf-8",
    )


def _write_formal_session(
    dataset_root: Path,
    session_id: str,
    *,
    frame_count: int = 532,
    empty_count: int = 100,
    provenance=None,
) -> list[dict[str, object]]:
    provenance_fields = dict(provenance or TRUSTED_FORMAL_PROVENANCE)
    session_dir = dataset_root / "sessions" / session_id
    session_dir.mkdir(parents=True)
    _write_session_contract(session_dir, session_id, provenance_fields)
    calibration_path = session_dir / "calibration.json"
    session_digest = hashlib.sha256(session_id.encode("utf-8")).digest()
    label_values = np.unpackbits(np.frombuffer(session_digest, dtype=np.uint8)).reshape(16, 16)
    label_buffer = io.BytesIO()
    np.savez_compressed(label_buffer, class_ids=label_values.astype(np.uint8))
    label_bytes = label_buffer.getvalue()
    calibration_path.write_text(json.dumps({"session_id": session_id}), encoding="utf-8")
    stationary = {
        "motion": {
            "turntable": {"moving": False, "fault": False},
            "height": {"moving": False, "fault": False},
            "pan": {"moving": False, "fault": False},
            "tilt": {"moving": False, "fault": False},
        }
    }

    def relative(path: Path) -> str:
        return path.relative_to(dataset_root).as_posix()

    records = []
    for frame_index in range(frame_count):
        stem = f"frame_{frame_index:04d}"
        image_path = session_dir / f"{stem}.png"
        depth_path = session_dir / f"{stem}_depth.tiff"
        depth_preview_path = session_dir / f"{stem}_depth.png"
        ply_path = session_dir / f"{stem}.ply"
        dense_path = session_dir / f"{stem}.npz"
        label_path = session_dir / f"{stem}_labels.npz"
        frame_digest = hashlib.sha256(
            f"{session_id}:{frame_index}".encode("utf-8")
        ).digest()
        image = np.resize(np.frombuffer(frame_digest, dtype=np.uint8), 16 * 16 * 3).reshape(
            16, 16, 3
        )
        Image.fromarray(image, mode="RGB").save(image_path)
        depth_path.write_bytes(f"depth:{session_id}:{frame_index}".encode("utf-8"))
        Image.fromarray(image, mode="RGB").save(depth_preview_path)
        ply_path.write_text(f"ply\ncomment {frame_index}\n", encoding="ascii")
        dense_value = int.from_bytes(session_digest[:4], "little") + frame_index
        np.savez_compressed(
            dense_path,
            depth_mm=np.full((1, 1), dense_value, dtype=np.float64),
            world_points_mm=np.array(
                [[[dense_value, frame_index, session_digest[4]]]], dtype=np.float64
            ),
        )
        label_path.write_bytes(label_bytes)

        is_empty = frame_index < empty_count
        object_index = frame_index - empty_count
        exposure_index = 0 if is_empty else object_index // (2 * 72)
        revolution_index = 0 if is_empty else (object_index % (2 * 72)) // 72
        angle_index = 0 if is_empty else object_index % 72
        requested_angle = float(angle_index * 5)
        actual_angle = (requested_angle + 0.2) % 360.0
        rgb_timestamp = 1_000_000 + frame_index * 33_333
        records.append(
            {
                "session_id": session_id,
                **provenance_fields,
                "sample_type": "empty_turntable" if is_empty else "object",
                "source": "formal_synchronized",
                "synchronized": True,
                "sequence_index": frame_index,
                "exposure_index": exposure_index,
                "exposure": [100, 200, 300][exposure_index],
                "revolution_index": revolution_index,
                "angle_index": angle_index,
                "angle_deg": requested_angle,
                "requested_angle_deg": requested_angle,
                "actual_angle_deg": actual_angle,
                "error_deg": 0.2,
                "actual_angle_after_deg": actual_angle,
                "error_after_deg": 0.2,
                "angle_tolerance_deg": 0.3,
                "image_path": relative(image_path),
                "depth_path": relative(depth_path),
                "depth_preview_path": relative(depth_preview_path),
                "ply_path": relative(ply_path),
                "dense_npz_path": relative(dense_path),
                "label_path": relative(label_path),
                "calibration_path": relative(calibration_path),
                "roi_depth_valid_pixels": 80,
                "roi_depth_total_pixels": 100,
                "roi_depth_valid_ratio": 0.8,
                "pose_matched": True,
                "pose_error": {"height_mm": 0.1, "pan_deg": 0.1, "tilt_deg": 0.1},
                "pose_tolerance": {"height_mm": 0.5, "pan_deg": 0.5, "tilt_deg": 0.5},
                "stationary": True,
                "motion_before": stationary,
                "motion_after": stationary,
                "rgb_hardware_timestamp_us": rgb_timestamp,
                "depth_hardware_timestamp_us": rgb_timestamp + 5_000,
                "rgb_frame_index": frame_index,
                "depth_frame_index": frame_index,
                "sync_delta_ms": 5.0,
                "max_sync_delta_ms": 40.0,
                "registration": "depth_to_color_openni",
            }
        )
    return records


def _write_session_manifests(
    dataset_root: Path,
    records: list[dict[str, object]],
) -> list[Path]:
    grouped = {}
    for record in records:
        grouped.setdefault(str(record["session_id"]), []).append(record)

    manifests = []
    for session_id, session_records in grouped.items():
        session_dir = dataset_root / "sessions" / session_id
        manifest_path = session_dir / "manifest.jsonl"
        rebased_records = []
        for record in session_records:
            rebased = dict(record)
            for field in PATH_FIELDS:
                rebased[field] = Path(
                    os.path.relpath(dataset_root / str(record[field]), start=session_dir)
                ).as_posix()
            rebased_records.append(rebased)
        manifest_path.write_text(
            "".join(json.dumps(record) + "\n" for record in rebased_records),
            encoding="utf-8",
        )
        manifests.append(manifest_path)
    return manifests


class SplitManifestPathContractTests(unittest.TestCase):
    def test_split_requires_all_seven_paths_with_source_context(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest = root / "missing-label.jsonl"
            record = {"session_id": "session-missing-label"}
            for field in PATH_FIELDS:
                if field == "label_path":
                    continue
                path = root / f"{field}.bin"
                path.write_bytes(field.encode("ascii"))
                record[field] = path.name
            manifest.write_text(json.dumps(record) + "\n", encoding="utf-8")

            with self.assertRaisesRegex(
                ValueError,
                r"missing-label\.jsonl.*line 1.*session 'session-missing-label'.*label_path",
            ):
                split_dataset_main(
                    ["--manifest", str(manifest), "--output-dir", str(root / "splits")]
                )

    def test_split_rejects_copied_content_before_writing_outputs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_ids = [f"session-{index}" for index in range(5)]
            probe = split_records_by_session(
                [{"session_id": session_id} for session_id in session_ids]
            )
            copied_sessions = {
                probe["train"][0]["session_id"],
                probe["val"][0]["session_id"],
            }
            manifests = []
            for session_index, session_id in enumerate(session_ids):
                source_root = root / session_id
                source_root.mkdir()
                record = {"session_id": session_id}
                for field in PATH_FIELDS:
                    path = source_root / f"{field}.bin"
                    if field == "image_path" and session_id in copied_sessions:
                        content = b"copied-image-content"
                    else:
                        content = f"{field}-{session_index}".encode("ascii")
                    path.write_bytes(content)
                    record[field] = path.name
                manifest = source_root / "manifest.jsonl"
                manifest.write_text(json.dumps(record) + "\n", encoding="utf-8")
                manifests.append(manifest)

            output_dir = root / "splits"
            argv = ["--output-dir", str(output_dir)]
            for manifest in manifests:
                argv.extend(("--manifest", str(manifest)))

            with self.assertRaisesRegex(
                ValueError,
                r"SHA256.*image_path.*manifest\.jsonl.*line 1.*session-.*manifest\.jsonl.*line 1",
            ):
                split_dataset_main(argv)
            self.assertFalse(output_dir.exists())

    def test_repeated_manifest_arguments_resolve_each_source_root_before_split(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifests = []
            expected_images = set()
            for session_index in range(5):
                source_root = root / f"source-{session_index}"
                source_root.mkdir()
                paths = {}
                for field, name in zip(
                    PATH_FIELDS,
                    (
                        "frame.png",
                        "depth.tiff",
                        "depth.png",
                        "frame.ply",
                        "dense.npz",
                        "label.npy",
                        "calibration.json",
                    ),
                ):
                    path = source_root / name
                    if field == "image_path":
                        Image.new("RGB", (8, 8), (session_index, 10, 20)).save(path)
                        expected_images.add(path.resolve())
                    elif field == "label_path":
                        label = np.zeros((8, 8), dtype=np.uint8)
                        label.flat[: session_index + 1] = 1
                        np.save(path, label)
                    else:
                        path.write_bytes(f"{field}-{session_index}".encode("ascii"))
                    paths[field] = name
                manifest = source_root / "manifest.jsonl"
                manifest.write_text(
                    json.dumps(
                        {
                            "session_id": f"session-{session_index}",
                            **TRUSTED_FORMAL_PROVENANCE,
                            **paths,
                        }
                    )
                    + "\n",
                    encoding="utf-8",
                )
                _write_session_contract(
                    source_root,
                    f"session-{session_index}",
                    TRUSTED_FORMAL_PROVENANCE,
                )
                manifests.append(manifest)

            output_dir = root / "splits"
            argv = ["--output-dir", str(output_dir)]
            for manifest in manifests:
                argv.extend(("--manifest", str(manifest)))

            self.assertEqual(split_dataset_main(argv), 0)

            resolved_images = set()
            for split_name in ("train", "val", "test"):
                split_manifest = output_dir / f"{split_name}.jsonl"
                for line in split_manifest.read_text(encoding="utf-8").splitlines():
                    row = json.loads(line)
                    resolved_images.add((split_manifest.parent / row["image_path"]).resolve())
            self.assertEqual(resolved_images, expected_images)

    def test_split_paths_remain_relative_and_load_after_dataset_tree_moves(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset_root = root / "dataset"
            sessions_root = dataset_root / "sessions"
            manifests = []
            for session_index in range(5):
                session_dir = sessions_root / f"session-{session_index}"
                session_dir.mkdir(parents=True)
                image_path = session_dir / "frame.png"
                label_path = session_dir / "label.npy"
                Image.new("RGB", (8, 8), (session_index, 20, 40)).save(image_path)
                label = np.zeros((8, 8), dtype=np.uint8)
                label.flat[: session_index + 1] = 1
                np.save(label_path, label)
                for name in (
                    "depth.tiff",
                    "depth_preview.png",
                    "frame.ply",
                    "dense.npz",
                    "calibration.json",
                ):
                    (session_dir / name).write_bytes(
                        f"{session_dir.name}:{name}".encode("ascii")
                    )
                record = {
                    "session_id": session_dir.name,
                    **TRUSTED_FORMAL_PROVENANCE,
                    "image_path": image_path.name,
                    "depth_path": "depth.tiff",
                    "depth_preview_path": "depth_preview.png",
                    "ply_path": "frame.ply",
                    "dense_npz_path": "dense.npz",
                    "label_path": label_path.name,
                    "calibration_path": "calibration.json",
                }
                manifest_path = session_dir / "manifest.jsonl"
                manifest_path.write_text(
                    json.dumps(record) + "\n",
                    encoding="utf-8",
                )
                _write_session_contract(
                    session_dir,
                    session_dir.name,
                    TRUSTED_FORMAL_PROVENANCE,
                )
                manifests.append(manifest_path)

            output_dir = dataset_root / "splits"
            argv = ["--output-dir", str(output_dir)]
            for manifest in manifests:
                argv.extend(("--manifest", str(manifest)))
            self.assertEqual(
                split_dataset_main(argv),
                0,
            )

            moved_root = root / "moved-dataset"
            shutil.move(str(dataset_root), moved_root)
            for split_name in ("train", "val", "test"):
                split_manifest = moved_root / "splits" / f"{split_name}.jsonl"
                rows = [
                    json.loads(line)
                    for line in split_manifest.read_text(encoding="utf-8").splitlines()
                ]
                for row in rows:
                    for field in PATH_FIELDS:
                        self.assertFalse(Path(row[field]).is_absolute(), field)
                        self.assertTrue(
                            (split_manifest.parent / row[field]).is_file(),
                            f"{field} must resolve relative to {split_manifest}",
                        )
                    self.assertTrue(
                        (split_manifest.parent / row["session_contract_path"]).is_file()
                    )

                dataset = SegmentationManifestDataset(
                    split_manifest,
                    input_size=(16, 16),
                    mean=(0.0, 0.0, 0.0),
                    std=(1.0, 1.0, 1.0),
                )
                image, label = dataset[0]
                self.assertEqual(tuple(image.shape), (3, 16, 16))
                self.assertEqual(tuple(label.shape), (16, 16))

    def test_missing_dataset_path_error_names_field_manifest_line_and_resolved_path(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            label_path = root / "label.npy"
            np.save(label_path, np.zeros((8, 8), dtype=np.uint8))
            manifest_path = root / "train.jsonl"
            manifest_path.write_text(
                json.dumps(
                    {"image_path": "missing.png", "label_path": label_path.name}
                )
                + "\n",
                encoding="utf-8",
            )
            dataset = SegmentationManifestDataset(
                manifest_path,
                input_size=(16, 16),
                mean=(0.0, 0.0, 0.0),
                std=(1.0, 1.0, 1.0),
            )

            with self.assertRaisesRegex(
                FileNotFoundError,
                r"train\.jsonl.*line 1.*session '<missing>'.*image_path.*missing\.png",
            ):
                dataset[0]


class SessionQualityGateTests(unittest.TestCase):
    def test_valid_formal_ranges_are_checked_per_session_not_merged_split(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = []
            for session_index in range(2):
                records.extend(_write_formal_session(root, f"session-{session_index}"))

            summary = validate_capture_records(records, formal=True, base_dir=root)

            self.assertEqual(
                summary,
                {"records": 1064, "sessions": 2, "empty_turntable_records": 200},
            )

    def test_invalid_formal_range_names_the_original_session(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = _write_formal_session(root, "valid-session")
            records.extend(
                _write_formal_session(root, "short-session", frame_count=499)
            )

            with self.assertRaisesRegex(
                QualityGateError,
                r"session 'short-session'.*record count 499.*500\.\.800",
            ):
                validate_capture_records(records, formal=True, base_dir=root)

    def test_formal_session_rejects_duplicate_schedule_frames_and_paths(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = _write_formal_session(root, "duplicate-session")
            first = records[0]
            for record in records[1:]:
                for field in (
                    "sequence_index",
                    "rgb_frame_index",
                    "depth_frame_index",
                    "image_path",
                    "depth_path",
                    "depth_preview_path",
                    "ply_path",
                    "dense_npz_path",
                    "label_path",
                ):
                    record[field] = first[field]

            with self.assertRaisesRegex(
                QualityGateError,
                r"session 'duplicate-session'.*(sequence_index|image_path)",
            ):
                validate_capture_records(records, formal=True, base_dir=root)

    def test_formal_session_rejects_actual_angle_outside_point_three_degrees(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = _write_formal_session(root, "angle-session")
            records[100]["actual_angle_deg"] = 0.31

            with self.assertRaisesRegex(
                QualityGateError,
                r"session 'angle-session'.*actual_angle_deg.*0\.3",
            ):
                validate_capture_records(records, formal=True, base_dir=root)

    def test_formal_session_rejects_after_capture_angle_outside_tolerance(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = _write_formal_session(root, "after-angle-session")
            records[100]["actual_angle_after_deg"] = 0.31
            records[100]["error_after_deg"] = 0.31

            with self.assertRaisesRegex(
                QualityGateError,
                r"session 'after-angle-session'.*actual_angle_after_deg.*0\.3",
            ):
                validate_capture_records(records, formal=True, base_dir=root)


class SplitLeakageTests(unittest.TestCase):
    def _dataset(
        self,
        root: Path,
        name: str,
        session_id: str,
        *,
        image_bytes: bytes,
        image_path: Path | None = None,
        depth_bytes: bytes | None = None,
        dense_bytes: bytes | None = None,
    ) -> SegmentationManifestDataset:
        root.mkdir(parents=True, exist_ok=True)
        if image_path is None:
            image_path = root / f"{name}.png"
            image_path.write_bytes(image_bytes)
        label_path = root / f"{name}.npy"
        np.save(label_path, np.zeros((8, 8), dtype=np.uint8))
        depth_path = root / f"{name}_depth.tiff"
        depth_path.write_bytes(depth_bytes if depth_bytes is not None else f"depth-{name}".encode("ascii"))
        depth_preview_path = root / f"{name}_depth.png"
        depth_preview_path.write_bytes(f"preview-{name}".encode("ascii"))
        ply_path = root / f"{name}.ply"
        ply_path.write_bytes(f"ply-{name}".encode("ascii"))
        dense_path = root / f"{name}_dense.npz"
        dense_path.write_bytes(dense_bytes if dense_bytes is not None else f"dense-{name}".encode("ascii"))
        calibration_path = root / f"{name}_calibration.json"
        calibration_path.write_bytes(f"calibration-{name}".encode("ascii"))
        manifest_path = root / f"{name}.jsonl"
        manifest_path.write_text(
            json.dumps(
                {
                    "session_id": session_id,
                    "image_path": os.path.relpath(image_path, manifest_path.parent),
                    "depth_path": depth_path.name,
                    "depth_preview_path": depth_preview_path.name,
                    "ply_path": ply_path.name,
                    "dense_npz_path": dense_path.name,
                    "label_path": label_path.name,
                    "calibration_path": calibration_path.name,
                }
            )
            + "\n",
            encoding="utf-8",
        )
        return SegmentationManifestDataset(
            manifest_path,
            input_size=(16, 16),
            mean=(0.0, 0.0, 0.0),
            std=(1.0, 1.0, 1.0),
        )

    def _validator(self):
        validator = getattr(segmentation_data, "validate_split_leakage", None)
        self.assertTrue(callable(validator), "segmentation_data.validate_split_leakage is required")
        return validator

    @staticmethod
    def _png_bytes(color: tuple[int, int, int]) -> bytes:
        output = io.BytesIO()
        Image.new("RGB", (8, 8), color).save(output, format="PNG")
        return output.getvalue()

    def test_session_ids_must_be_disjoint_with_full_record_context(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            train = self._dataset(root / "train", "train", "shared-session", image_bytes=self._png_bytes((1, 2, 3)))
            val = self._dataset(root / "val", "val", "shared-session", image_bytes=self._png_bytes((4, 5, 6)))

            with self.assertRaisesRegex(
                ValueError,
                r"train\.jsonl.*line 1.*session 'shared-session'.*session_id.*val\.jsonl.*line 1",
            ):
                self._validator()({"train": train.entries, "val": val.entries})

    def test_resolved_artifact_paths_must_be_disjoint(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shared_image = root / "shared.png"
            shared_image.write_bytes(self._png_bytes((1, 2, 3)))
            train = self._dataset(root / "train", "train", "train-session", image_bytes=b"", image_path=shared_image)
            val = self._dataset(root / "val", "val", "val-session", image_bytes=b"", image_path=shared_image)

            with self.assertRaisesRegex(
                ValueError,
                r"image_path.*train\.jsonl.*line 1.*train-session.*val\.jsonl.*line 1.*val-session",
            ):
                self._validator()({"train": train.entries, "val": val.entries})

    def test_resolved_artifact_paths_are_rejected_within_one_split(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shared_image = root / "shared.png"
            shared_image.write_bytes(self._png_bytes((1, 2, 3)))
            first = self._dataset(
                root / "first",
                "first",
                "session-first",
                image_bytes=b"",
                image_path=shared_image,
            )
            second = self._dataset(
                root / "second",
                "second",
                "session-second",
                image_bytes=b"",
                image_path=shared_image,
            )

            with self.assertRaisesRegex(
                ValueError,
                r"resolved artifact duplicate.*conflict owner.*session-first.*session-second.*'train'",
            ):
                self._validator()({"train": first.entries + second.entries})

    def test_copied_artifacts_are_rejected_by_sha256(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            duplicate_content = self._png_bytes((9, 8, 7))
            train = self._dataset(root / "train", "train", "train-session", image_bytes=duplicate_content)
            val = self._dataset(root / "val", "val", "val-session", image_bytes=duplicate_content)

            with self.assertRaisesRegex(
                ValueError,
                r"SHA256.*image_path.*train\.jsonl.*line 1.*train-session.*val\.jsonl.*line 1.*val-session",
            ):
                self._validator()({"train": train.entries, "val": val.entries})

    def test_copied_rgb_depth_dense_content_is_rejected_within_one_split(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image_bytes = self._png_bytes((9, 8, 7))
            first = self._dataset(
                root / "first",
                "first",
                "session-first",
                image_bytes=image_bytes,
                depth_bytes=b"copied-depth",
                dense_bytes=b"copied-dense",
            )
            second = self._dataset(
                root / "second",
                "second",
                "session-second",
                image_bytes=image_bytes,
                depth_bytes=b"copied-depth",
                dense_bytes=b"copied-dense",
            )

            with self.assertRaisesRegex(
                ValueError,
                r"SHA256.*RGB\+depth\+dense.*conflict owner.*session-first.*session-second.*"
                r"'train'.*duplicate_stats",
            ):
                self._validator()(
                    {"train": first.entries + second.entries},
                    artifact_fields=FORMAL_ARTIFACT_PATH_FIELDS,
                    content_fields=("image_path", "depth_path", "dense_npz_path"),
                    shared_within_session_fields=("calibration_path",),
                )

    def test_unique_frame_content_allows_repeated_segmentation_labels(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            first = self._dataset(
                root / "first",
                "first",
                "session-first",
                image_bytes=self._png_bytes((1, 2, 3)),
            )
            second = self._dataset(
                root / "second",
                "second",
                "session-second",
                image_bytes=self._png_bytes((4, 5, 6)),
            )

            summary = self._validator()(
                {"train": first.entries + second.entries},
                artifact_fields=FORMAL_ARTIFACT_PATH_FIELDS,
                content_fields=("image_path", "depth_path", "dense_npz_path"),
                shared_within_session_fields=("calibration_path",),
            )

            self.assertEqual(summary["duplicate_content_combinations"], 0)

    def test_training_rejects_leakage_before_dataloader_construction(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            train = self._dataset(root / "train", "train", "shared-session", image_bytes=self._png_bytes((1, 2, 3)))
            val = self._dataset(root / "val", "val", "shared-session", image_bytes=self._png_bytes((4, 5, 6)))
            errors = io.StringIO()
            with mock.patch("npu.quality_gates.validate_capture_records"), mock.patch(
                "torch.utils.data.DataLoader",
                side_effect=RuntimeError("DataLoader was constructed"),
            ):
                with redirect_stderr(errors):
                    result = train_main(
                        [
                            "--config",
                            str(DEFAULT_CONFIG_PATH),
                            "--train-manifest",
                            str(train.manifest_path),
                            "--val-manifest",
                            str(val.manifest_path),
                            "--output-dir",
                            str(root / "forbidden-output"),
                            "--device",
                            "cpu",
                            "--epochs",
                            "1",
                        ]
                    )

            self.assertEqual(result, 2)
            self.assertRegex(
                errors.getvalue(),
                r"train\.jsonl.*line 1.*session 'shared-session'.*session_id.*val\.jsonl.*line 1",
            )
            self.assertNotIn("DataLoader was constructed", errors.getvalue())
            self.assertFalse((root / "forbidden-output").exists())


class FormalTrainingProvenanceGateTests(unittest.TestCase):
    def _write_small_formal_dataset(
        self,
        root: Path,
        *,
        first_session_frames: int = 1,
        provenance=None,
    ) -> tuple[Path, list[dict[str, object]]]:
        dataset_root = root / "dataset"
        records = []
        for session_index in range(5):
            records.extend(
                _write_formal_session(
                    dataset_root,
                    f"session-{session_index}",
                    frame_count=first_session_frames if session_index == 0 else 1,
                    empty_count=0,
                    provenance=provenance,
                )
            )
        return dataset_root, records

    def _assert_split_rejects(
        self,
        records: list[dict[str, object]],
        dataset_root: Path,
        expected_error: str,
    ) -> None:
        manifests = _write_session_manifests(dataset_root, records)
        output_dir = dataset_root / "splits"
        errors = io.StringIO()
        argv = ["--output-dir", str(output_dir)]
        for manifest in manifests:
            argv.extend(("--manifest", str(manifest)))

        with redirect_stderr(errors):
            result = split_dataset_main(argv)

        self.assertEqual(result, 2)
        self.assertRegex(errors.getvalue(), expected_error)
        self.assertFalse(output_dir.exists())

    def test_split_rejects_callback_records_before_writing_outputs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            dataset_root, records = self._write_small_formal_dataset(
                Path(tmp),
                provenance=UNTRUSTED_CALLBACK_PROVENANCE,
            )

            self._assert_split_rejects(
                records,
                dataset_root,
                r"session-0.*formal_training_eligible.*actual=False.*evidence_trust.*actual='untrusted'",
            )

    def test_train_rejects_callback_records_before_dataloader_or_output(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            dataset_root = Path(tmp) / "dataset"
            train_records = _write_formal_session(
                dataset_root,
                "session-train",
                provenance=UNTRUSTED_CALLBACK_PROVENANCE,
            )
            val_records = _write_formal_session(
                dataset_root,
                "session-val",
                provenance=UNTRUSTED_CALLBACK_PROVENANCE,
            )
            manifests = _write_session_manifests(
                dataset_root,
                train_records + val_records,
            )
            train_manifest = next(path for path in manifests if path.parent.name == "session-train")
            val_manifest = next(path for path in manifests if path.parent.name == "session-val")

            config = json.loads(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8"))
            config["training"]["batch_size"] = 1
            config["training"]["num_workers"] = 0
            config_path = dataset_root / "small_config.json"
            config_path.write_text(json.dumps(config), encoding="utf-8")
            output_dir = dataset_root / "artifacts"
            errors = io.StringIO()

            with mock.patch(
                "torch.utils.data.DataLoader",
                side_effect=RuntimeError("DataLoader was constructed"),
            ), redirect_stderr(errors):
                result = train_main(
                    [
                        "--config",
                        str(config_path),
                        "--train-manifest",
                        str(train_manifest),
                        "--val-manifest",
                        str(val_manifest),
                        "--output-dir",
                        str(output_dir),
                        "--device",
                        "cpu",
                        "--epochs",
                        "1",
                    ]
                )

            self.assertEqual(result, 2)
            self.assertRegex(
                errors.getvalue(),
                r"session-.*formal_training_eligible.*actual=False.*evidence_trust.*actual='untrusted'",
            )
            self.assertNotIn("DataLoader was constructed", errors.getvalue())
            self.assertFalse(output_dir.exists())

    def test_split_fails_closed_when_provenance_field_is_missing(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            dataset_root, records = self._write_small_formal_dataset(Path(tmp))
            records[0].pop("evidence_trust")

            self._assert_split_rejects(
                records,
                dataset_root,
                r"session-0.*evidence_trust.*actual=<missing>",
            )

    def test_split_rejects_inconsistent_trusted_modes_within_session(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            dataset_root, records = self._write_small_formal_dataset(
                Path(tmp),
                first_session_frames=2,
            )
            records[1]["dashboard_source_mode"] = "trusted_project_host"

            self._assert_split_rejects(
                records,
                dataset_root,
                r"session-0.*dashboard_source_mode.*actual='trusted_project_host'.*expected='trusted_loopback'",
            )


class SplitTrainingExportEndToEndTests(unittest.TestCase):
    def test_five_sessions_split_load_train_on_cpu_and_export_onnx(self) -> None:
        import torch

        with tempfile.TemporaryDirectory() as tmp:
            dataset_root = Path(tmp) / "dataset"
            records = []
            for session_index in range(5):
                records.extend(
                    _write_formal_session(dataset_root, f"session-{session_index}")
                )
            manifests = _write_session_manifests(dataset_root, records)
            for field in ("image_path", "depth_path", "dense_npz_path"):
                content_hashes = {
                    hashlib.sha256((dataset_root / str(record[field])).read_bytes()).hexdigest()
                    for record in records
                }
                self.assertEqual(
                    len(content_hashes),
                    len(records),
                    f"the E2E fixture must write unique {field} content for every frame",
                )
            splits_dir = dataset_root / "splits"
            split_args = ["--output-dir", str(splits_dir)]
            for manifest in manifests:
                split_args.extend(("--manifest", str(manifest)))
            self.assertEqual(
                split_dataset_main(split_args),
                0,
            )
            split_summary = json.loads(
                (splits_dir / "split_summary.json").read_text(encoding="utf-8")
            )
            self.assertEqual(
                {name: values["sessions"] for name, values in split_summary.items()},
                {"train": 3, "val": 1, "test": 1},
            )

            config = json.loads(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8"))
            config["training"]["batch_size"] = 1
            config["training"]["num_workers"] = 0
            config["formal_data_collection"].pop("empty_turntable_frames_range")
            config["quality_gates"].pop("rgb_depth_sync_delta_ms_max")
            config_path = dataset_root / "smoke_config.json"
            config_path.write_text(json.dumps(config), encoding="utf-8")
            dataset = SegmentationManifestDataset(
                splits_dir / "train.jsonl",
                input_size=config["model"]["input_size"],
                mean=config["dataset"]["mean"],
                std=config["dataset"]["std"],
            )
            image, label = dataset[0]
            self.assertEqual(tuple(image.shape), (3, 320, 320))
            self.assertEqual(tuple(label.shape), (320, 320))

            torch.manual_seed(int(config["training"]["seed"]))
            initial_model = FastSCNN(num_classes=2)
            weight_name = "learning_to_downsample.0.0.weight"
            initial_weight = initial_model.state_dict()[weight_name].clone()
            output_dir = dataset_root / "artifacts"
            errors = io.StringIO()
            with redirect_stderr(errors):
                train_result = train_main(
                    [
                        "--config",
                        str(config_path),
                        "--train-manifest",
                        str(splits_dir / "train.jsonl"),
                        "--val-manifest",
                        str(splits_dir / "val.jsonl"),
                        "--output-dir",
                        str(output_dir),
                        "--device",
                        "cpu",
                        "--epochs",
                        "1",
                        "--smoke-batches",
                        "1",
                    ]
                )
            self.assertEqual(train_result, 0, errors.getvalue())
            checkpoint_path = output_dir / "best.pt"
            load_kwargs = {"map_location": "cpu"}
            if "weights_only" in inspect.signature(torch.load).parameters:
                load_kwargs["weights_only"] = False
            checkpoint = torch.load(checkpoint_path, **load_kwargs)
            self.assertEqual(checkpoint["epoch"], 1)
            self.assertFalse(
                torch.equal(initial_weight, checkpoint["model_state_dict"][weight_name]),
                "a real backward/optimizer step must update model weights",
            )

            onnx_path = output_dir / "fast_scnn_smoke.onnx"
            export_args = [
                "--config",
                str(config_path),
                "--checkpoint",
                str(checkpoint_path),
                "--output",
                str(onnx_path),
            ]
            with redirect_stderr(errors):
                if "weights_only" in inspect.signature(torch.load).parameters:
                    export_result = export_onnx_main(export_args)
                else:
                    native_torch_load = torch.load

                    def legacy_torch_load(*args, **kwargs):
                        kwargs.pop("weights_only", None)
                        return native_torch_load(*args, **kwargs)

                    with mock.patch.object(torch, "load", side_effect=legacy_torch_load):
                        export_result = export_onnx_main(export_args)
            self.assertEqual(export_result, 0, errors.getvalue())
            self.assertTrue(onnx_path.is_file())
            self.assertGreater(onnx_path.stat().st_size, 0)


if __name__ == "__main__":
    unittest.main()
