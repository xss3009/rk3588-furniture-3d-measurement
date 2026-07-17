from __future__ import annotations

from pathlib import Path
import hashlib
import json
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from npu.dataset_split import split_records_by_session
from npu.generate_pseudo_labels import main as generate_labels_main
from npu.pseudo_labels import TurntableCalibration, generate_pseudo_labels
from npu.quality_gates import cached_file_sha256, QualityGateError, validate_capture_records
from npu.split_dataset import main as split_dataset_main


def formal_capture_record(
    root: Path,
    *,
    index: int = 0,
    session_id: str = "formal-001",
    sample_type: str = "object",
) -> dict[str, object]:
    image_path = root / f"rgb_{index:03d}.png"
    depth_path = root / f"depth_{index:03d}.tiff"
    depth_preview_path = root / f"depth_{index:03d}.png"
    ply_path = root / f"frame_{index:03d}.ply"
    dense_path = root / f"frame_{index:03d}.npz"
    label_path = root / f"label_{index:03d}.npz"
    calibration_path = root / "npu_calibration.json"
    image_path.write_bytes(f"rgb-{index}".encode("ascii"))
    depth_path.write_bytes(f"depth-{index}".encode("ascii"))
    depth_preview_path.write_bytes(b"preview")
    ply_path.write_text("ply\n", encoding="ascii")
    np.savez_compressed(
        dense_path,
        depth_mm=np.full((1, 1), index + 1, dtype=np.float32),
        world_points_mm=np.full((1, 1, 3), index + 1, dtype=np.float32),
    )
    np.savez_compressed(label_path, class_ids=np.ones((1, 1), dtype=np.uint8))
    calibration_path.write_text("{}", encoding="utf-8")
    stationary_snapshot = {
        "motion": {
            "turntable": {"moving": False, "fault": False},
            "height": {"moving": False, "fault": False},
            "pan": {"moving": False, "fault": False},
            "tilt": {"moving": False, "fault": False},
        }
    }
    return {
        "session_id": session_id,
        "sample_type": sample_type,
        "source": "formal_synchronized",
        "synchronized": True,
        "sequence_index": index,
        "exposure_index": 0,
        "exposure": 100,
        "revolution_index": 0,
        "angle_index": index % 72,
        "angle_deg": float((index % 72) * 5),
        "requested_angle_deg": float((index % 72) * 5),
        "actual_angle_deg": float((index % 72) * 5),
        "error_deg": 0.0,
        "image_path": str(image_path),
        "depth_path": str(depth_path),
        "depth_preview_path": str(depth_preview_path),
        "ply_path": str(ply_path),
        "dense_npz_path": str(dense_path),
        "label_path": str(label_path),
        "calibration_path": str(calibration_path),
        "roi_depth_valid_pixels": 70,
        "roi_depth_total_pixels": 100,
        "roi_depth_valid_ratio": 0.70,
        "pose_matched": True,
        "pose_error": {"height_mm": 0.1, "pan_deg": 0.1, "tilt_deg": 0.1},
        "pose_tolerance": {"height_mm": 0.5, "pan_deg": 0.5, "tilt_deg": 0.5},
        "stationary": True,
        "motion_before": stationary_snapshot,
        "motion_after": stationary_snapshot,
        "rgb_hardware_timestamp_us": 1_000_000 + index * 33_333,
        "depth_hardware_timestamp_us": 1_005_000 + index * 33_333,
        "rgb_frame_index": 100 + index,
        "depth_frame_index": 200 + index,
        "sync_delta_ms": 5.0,
        "max_sync_delta_ms": 40.0,
        "registration": "depth_to_color_openni",
    }


class PseudoLabelTests(unittest.TestCase):
    def setUp(self) -> None:
        self.calibration = TurntableCalibration(
            center_world_mm=(0.0, 0.0, 0.0),
            plane_normal_world=(0.0, 1.0, 0.0),
            radius_mm=122.0,
        )

    def test_base_clearance_is_exclusive_and_outer_thresholds_are_inclusive(self) -> None:
        depth = np.full((2, 3), 1000.0, dtype=np.float32)
        points = np.array(
            [
                [[0.0, 5.0, 0.0], [122.0, 400.0, 0.0], [122.01, 20.0, 0.0]],
                [[0.0, 4.99, 0.0], [0.0, 400.01, 0.0], [30.0, 50.0, 40.0]],
            ],
            dtype=np.float32,
        )

        labels = generate_pseudo_labels(
            depth,
            points,
            self.calibration,
            boundary_depth_jump_mm=0.0,
            boundary_dilation_px=0,
        )

        expected_foreground = np.array(
            [[False, True, False], [False, False, True]],
            dtype=bool,
        )
        np.testing.assert_array_equal(labels.foreground, expected_foreground)
        np.testing.assert_array_equal(labels.background, ~expected_foreground)
        self.assertFalse(labels.ignore.any())
        np.testing.assert_array_equal(labels.class_ids, expected_foreground.astype(np.uint8))

    def test_depth_holes_and_invalid_world_points_are_ignore(self) -> None:
        depth = np.full((2, 2), 1000.0, dtype=np.float32)
        depth[0, 0] = 0.0
        points = np.zeros((2, 2, 3), dtype=np.float32)
        points[..., 1] = 20.0
        points[1, 1, 0] = np.nan

        labels = generate_pseudo_labels(
            depth,
            points,
            self.calibration,
            boundary_depth_jump_mm=0.0,
            boundary_dilation_px=0,
        )

        np.testing.assert_array_equal(
            labels.ignore,
            np.array([[True, False], [False, True]], dtype=bool),
        )
        self.assertEqual(labels.class_ids[0, 0], 255)
        self.assertEqual(labels.class_ids[1, 1], 255)

    def test_hole_neighbours_and_both_sides_of_depth_jump_are_ignore_boundaries(self) -> None:
        depth = np.full((3, 5), 1000.0, dtype=np.float32)
        depth[1, 1] = 0.0
        depth[:, 4] = 1040.0
        points = np.zeros((3, 5, 3), dtype=np.float32)
        points[..., 1] = 20.0

        labels = generate_pseudo_labels(
            depth,
            points,
            self.calibration,
            boundary_depth_jump_mm=20.0,
            boundary_dilation_px=1,
        )

        expected_ignore = np.zeros((3, 5), dtype=bool)
        expected_ignore[1, 1] = True
        expected_ignore[0, 1] = True
        expected_ignore[2, 1] = True
        expected_ignore[1, 0] = True
        expected_ignore[1, 2] = True
        expected_ignore[:, 3:5] = True
        np.testing.assert_array_equal(labels.ignore, expected_ignore)

    def test_masks_are_mutually_exclusive_and_cover_every_pixel(self) -> None:
        depth = np.array([[1000.0, 0.0, 1000.0]], dtype=np.float32)
        points = np.array([[[0.0, 10.0, 0.0], [0.0, 10.0, 0.0], [200.0, 10.0, 0.0]]])

        labels = generate_pseudo_labels(
            depth,
            points,
            self.calibration,
            boundary_depth_jump_mm=0.0,
            boundary_dilation_px=0,
        )

        stacked = np.stack((labels.background, labels.foreground, labels.ignore))
        np.testing.assert_array_equal(stacked.sum(axis=0), np.ones(depth.shape, dtype=np.int64))


class SessionSplitTests(unittest.TestCase):
    def test_split_is_deterministic_70_15_15_and_never_leaks_a_session(self) -> None:
        records = [
            {"session_id": f"session-{session:02d}", "frame": frame}
            for session in range(20)
            for frame in range(2)
        ]

        first = split_records_by_session(records, seed="competition-2026")
        second = split_records_by_session(list(reversed(records)), seed="competition-2026")

        first_sessions = {
            split: {record["session_id"] for record in split_records}
            for split, split_records in first.items()
        }
        second_sessions = {
            split: {record["session_id"] for record in split_records}
            for split, split_records in second.items()
        }
        self.assertEqual(first_sessions, second_sessions)
        self.assertEqual({split: len(ids) for split, ids in first_sessions.items()}, {"train": 14, "val": 3, "test": 3})
        self.assertTrue(first_sessions["train"].isdisjoint(first_sessions["val"]))
        self.assertTrue(first_sessions["train"].isdisjoint(first_sessions["test"]))
        self.assertTrue(first_sessions["val"].isdisjoint(first_sessions["test"]))

    def test_missing_session_id_is_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "session_id"):
            split_records_by_session([{"image_path": "frame.png"}])

    def test_split_rejects_too_few_sessions_instead_of_creating_empty_outputs(self) -> None:
        records = [{"session_id": f"session-{index}"} for index in range(3)]

        with self.assertRaisesRegex(ValueError, "at least 4 sessions"):
            split_records_by_session(records)


class DatasetCliTests(unittest.TestCase):
    def test_generate_cli_writes_masks_and_class_ids_to_npz(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            input_path = root / "frame.npz"
            calibration_path = root / "turntable.json"
            output_path = root / "labels.npz"
            depth = np.array([[1000.0, 0.0]], dtype=np.float32)
            points = np.array([[[0.0, 20.0, 0.0], [0.0, 20.0, 0.0]]], dtype=np.float32)
            np.savez(input_path, depth_mm=depth, world_points_mm=points)
            calibration_path.write_text(
                json.dumps(
                    {
                        "center_world_mm": [0.0, 0.0, 0.0],
                        "plane_normal_world": [0.0, 1.0, 0.0],
                        "radius_mm": 122.0,
                    }
                ),
                encoding="utf-8",
            )

            result = generate_labels_main(
                [
                    "--input",
                    str(input_path),
                    "--calibration",
                    str(calibration_path),
                    "--output",
                    str(output_path),
                    "--boundary-depth-jump-mm",
                    "0",
                    "--boundary-dilation-px",
                    "0",
                ]
            )

            self.assertEqual(result, 0)
            with np.load(output_path) as output:
                np.testing.assert_array_equal(output["foreground"], np.array([[True, False]]))
                np.testing.assert_array_equal(output["ignore"], np.array([[False, True]]))
                np.testing.assert_array_equal(output["class_ids"], np.array([[1, 255]], dtype=np.uint8))

    def test_split_cli_writes_three_manifests_without_session_leakage(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_dir = root / "splits"
            trusted_provenance = {
                "formal_training_eligible": True,
                "formal_training_eligibility_reason": (
                    "trusted production CLI motion and capture adapters"
                ),
                "evidence_trust": "trusted_production",
                "evidence_source": "production_cli",
                "dashboard_url": "http://127.0.0.1:8080",
                "dashboard_resolved_host": "127.0.0.1",
                "dashboard_source_mode": "trusted_loopback",
            }
            manifests = []
            for session in range(20):
                session_id = f"s{session:02d}"
                session_dir = root / session_id
                session_dir.mkdir()
                records = []
                for frame in range(2):
                    prefix = f"frame_{frame}"
                    paths = {}
                    for field, suffix in (
                        ("image_path", ".png"),
                        ("depth_path", "_depth.tiff"),
                        ("depth_preview_path", "_depth.png"),
                        ("ply_path", ".ply"),
                        ("dense_npz_path", ".npz"),
                        ("label_path", "_label.npy"),
                        ("calibration_path", "_calibration.json"),
                    ):
                        path = session_dir / f"{prefix}{suffix}"
                        path.write_bytes(f"{field}-{session}-{frame}".encode("ascii"))
                        paths[field] = path.name
                    records.append(
                        {
                            "session_id": session_id,
                            **trusted_provenance,
                            **paths,
                        }
                    )
                manifest_path = session_dir / "manifest.jsonl"
                manifest_path.write_text(
                    "".join(json.dumps(record) + "\n" for record in records),
                    encoding="utf-8",
                )
                (session_dir / "session.json").write_text(
                    json.dumps(
                        {
                            "session_id": session_id,
                            "state": "complete",
                            **trusted_provenance,
                        }
                    ),
                    encoding="utf-8",
                )
                manifests.append(manifest_path)

            argv = ["--output-dir", str(output_dir), "--seed", "fixed"]
            for manifest in manifests:
                argv.extend(("--manifest", str(manifest)))
            result = split_dataset_main(argv)

            self.assertEqual(result, 0)
            split_sessions = {}
            for split in ("train", "val", "test"):
                rows = [json.loads(line) for line in (output_dir / f"{split}.jsonl").read_text(encoding="utf-8").splitlines()]
                split_sessions[split] = {row["session_id"] for row in rows}
            self.assertEqual({name: len(ids) for name, ids in split_sessions.items()}, {"train": 14, "val": 3, "test": 3})
            self.assertEqual(len(set.union(*split_sessions.values())), 20)


class CaptureQualityGateTests(unittest.TestCase):
    def test_formal_records_must_have_valid_depth_matched_pose_and_stationary_capture(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            valid = formal_capture_record(Path(tmp))
            summary = validate_capture_records(
                [valid],
                minimum_depth_valid_ratio=0.70,
                formal=True,
                formal_record_count_range=(1, 1),
                empty_turntable_record_count_range=(0, 0),
            )
            self.assertEqual(summary, {"records": 1, "sessions": 1, "empty_turntable_records": 0})

            failing = dict(valid, roi_depth_valid_ratio=0.699, pose_matched=False, stationary=False)
            with self.assertRaisesRegex(QualityGateError, "depth.*pose.*stationary"):
                validate_capture_records(
                    [failing],
                    minimum_depth_valid_ratio=0.70,
                    formal=True,
                    formal_record_count_range=(1, 1),
                    empty_turntable_record_count_range=(0, 0),
                )

    def test_legacy_unsynchronized_samples_are_rejected_from_formal_dataset(self) -> None:
        legacy = {
            "session_id": "legacy-001",
            "source": "legacy_unsynchronized",
            "roi_depth_valid_ratio": 0.99,
            "pose_matched": True,
            "stationary": True,
        }
        with self.assertRaisesRegex(QualityGateError, "legacy_unsynchronized"):
            validate_capture_records([legacy], minimum_depth_valid_ratio=0.70, formal=True)

    def test_formal_dataset_requires_explicit_synchronized_source(self) -> None:
        record = {
            "session_id": "unknown-001",
            "source": "unknown",
            "roi_depth_valid_ratio": 0.99,
            "pose_matched": True,
            "stationary": True,
        }
        with self.assertRaisesRegex(QualityGateError, "formal_synchronized"):
            validate_capture_records([record], minimum_depth_valid_ratio=0.70, formal=True)

    def test_empty_dataset_is_rejected(self) -> None:
        with self.assertRaisesRegex(QualityGateError, "empty"):
            validate_capture_records([], formal=False)

    def test_nonfinite_numeric_metrics_are_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            for field, value in (
                ("roi_depth_valid_ratio", float("nan")),
                ("sync_delta_ms", float("inf")),
                ("rgb_hardware_timestamp_us", float("nan")),
            ):
                with self.subTest(field=field):
                    record = formal_capture_record(Path(tmp))
                    record[field] = value
                    with self.assertRaisesRegex(QualityGateError, "finite"):
                        validate_capture_records(
                            [record],
                            formal=True,
                            formal_record_count_range=(1, 1),
                            empty_turntable_record_count_range=(0, 0),
                        )

    def test_formal_dataset_enforces_default_total_and_configurable_empty_turntable_ranges(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = [formal_capture_record(root, index=index) for index in range(2)]
            with self.assertRaisesRegex(QualityGateError, "500.*800"):
                validate_capture_records(records, formal=True)

            records[0]["sample_type"] = "empty_turntable"
            summary = validate_capture_records(
                records,
                formal=True,
                formal_record_count_range=(2, 2),
                empty_turntable_record_count_range=(1, 1),
            )
            self.assertEqual(summary["empty_turntable_records"], 1)

    def test_formal_dataset_rejects_missing_artifacts_and_excess_sync_delta(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            record = formal_capture_record(Path(tmp))
            Path(record["depth_path"]).unlink()
            record["sync_delta_ms"] = 41.0
            with self.assertRaisesRegex(QualityGateError, "does not exist.*sync"):
                validate_capture_records(
                    [record],
                    formal=True,
                    formal_record_count_range=(1, 1),
                    empty_turntable_record_count_range=(0, 0),
                    maximum_sync_delta_ms=40.0,
                )

    def test_formal_dataset_rejects_missing_dense_label_or_calibration_artifacts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            for field in ("dense_npz_path", "label_path", "calibration_path"):
                with self.subTest(field=field):
                    record = formal_capture_record(Path(tmp))
                    Path(record[field]).unlink()
                    with self.assertRaisesRegex(QualityGateError, field):
                        validate_capture_records(
                            [record],
                            formal=True,
                            formal_record_count_range=(1, 1),
                            empty_turntable_record_count_range=(0, 0),
                        )

    def test_formal_session_rejects_identical_frame_content_at_different_paths(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = [formal_capture_record(root, index=index) for index in range(2)]
            for field in ("image_path", "depth_path", "dense_npz_path"):
                Path(records[1][field]).write_bytes(Path(records[0][field]).read_bytes())

            with self.assertRaisesRegex(
                QualityGateError,
                r"manifest .*formal\.jsonl line 29 session 'formal-001'.*"
                r"RGB\+depth\+dense.*conflict owner.*line 11.*duplicate_stats",
            ):
                validate_capture_records(
                    records,
                    formal=True,
                    formal_record_count_range=(2, 2),
                    empty_turntable_record_count_range=(0, 0),
                    manifest_path=root / "formal.jsonl",
                    line_numbers=(11, 29),
                )

    def test_formal_session_rejects_reused_rgb_and_dense_when_depth_changes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = [formal_capture_record(root, index=index) for index in range(2)]
            for field in ("image_path", "dense_npz_path"):
                Path(records[1][field]).write_bytes(Path(records[0][field]).read_bytes())

            with self.assertRaisesRegex(
                QualityGateError,
                r"duplicate RGB\+depth\+dense.*image_path.*conflict owner.*"
                r"image_path=1, depth_path=0, dense_npz_path=1, combinations=0",
            ):
                validate_capture_records(
                    records,
                    formal=True,
                    formal_record_count_range=(2, 2),
                    empty_turntable_record_count_range=(0, 0),
                )

    def test_formal_metrics_are_recomputed_from_capture_evidence(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            record = formal_capture_record(Path(tmp))
            record["roi_depth_valid_ratio"] = 0.99
            record["motion_after"] = {"motion": {"turntable": {"moving": True, "fault": False}}}
            record["pose_error"] = {"height_mm": 0.6, "pan_deg": 0.1, "tilt_deg": 0.1}

            with self.assertRaisesRegex(QualityGateError, "ROI depth.*stationary.*pose"):
                validate_capture_records(
                    [record],
                    formal=True,
                    formal_record_count_range=(1, 1),
                    empty_turntable_record_count_range=(0, 0),
                )


class ContentHashTests(unittest.TestCase):
    def test_cached_file_sha256_reads_each_resolved_path_once(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "large.bin"
            content = b"a" * (2 * 1024 * 1024 + 17)
            path.write_bytes(content)
            cache: dict[str, str] = {}

            with mock.patch(
                "npu.quality_gates.hashlib.sha256",
                wraps=hashlib.sha256,
            ) as sha256_factory:
                first = cached_file_sha256(path, cache)
                second = cached_file_sha256(path.resolve(), cache)

            self.assertEqual(first, hashlib.sha256(content).hexdigest())
            self.assertEqual(second, first)
            self.assertEqual(sha256_factory.call_count, 1)


if __name__ == "__main__":
    unittest.main()
