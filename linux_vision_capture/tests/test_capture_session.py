from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from capture_session import (
    FourAngleCaptureService,
    SCAN_ANGLES,
    _bilinear_resample,
    evaluate_visual_rotation,
)


def turntable_roi_payload(*, axis_point_mm: list[float] | None = None) -> dict[str, object]:
    return {
        "schema": "turntable_roi",
        "version": 1,
        "units": "mm",
        "axis": {
            "point_mm": axis_point_mm or [10.0, 20.0, 30.0],
            "direction": [0.0, 1.0, 0.0],
            "angle_sign": 1,
        },
        "pose": {"height_mm": 375.0, "pan_deg": 0.0, "tilt_deg": 65.0},
        "roi": {
            "diameter_mm": 250.0,
            "radius_mm": 125.0,
            "edge_margin_mm": 3.0,
            "min_height_mm": 5.0,
            "max_height_mm": 400.0,
        },
        "pose_tolerance": {"height_mm": 0.5, "pan_deg": 0.5, "tilt_deg": 0.5},
    }


def write_turntable_roi(path: Path) -> Path:
    path.write_text(json.dumps(turntable_roi_payload()), encoding="utf-8")
    return path


def fixed_pose_snapshot(*, height_mm: float = 375.0, turntable_deg: float = 0.0) -> dict[str, object]:
    return {
        "motion": {
            "turntable": {"actual": turntable_deg, "moving": False, "fault": False},
            "height": {"actual": height_mm, "moving": False, "fault": False},
            "pan": {"actual": 0.0, "moving": False, "fault": False},
            "tilt": {"actual": 65.0, "moving": False, "fault": False},
        }
    }


def write_merge_session(path: Path, *, height_mm: float = 375.0) -> None:
    captures = []
    for angle in SCAN_ANGLES:
        ply_path = path / f"capture_{int(angle):03d}.ply"
        ply_path.write_text("ply", encoding="ascii")
        captures.append(
            {
                "angle_deg": angle,
                "ply_path": str(ply_path),
                "commanded_angle_deg": angle,
                "actual_angle_deg": angle,
                "registration_angle_deg": angle,
                "motion_after": fixed_pose_snapshot(
                    height_mm=height_mm,
                    turntable_deg=angle if angle <= 180.0 else angle - 360.0,
                ),
            }
        )
    (path / "session.json").write_text(
        json.dumps(
            {
                "session_id": path.name,
                "calibration_snapshot": turntable_roi_payload(),
                "captures": captures,
            }
        ),
        encoding="utf-8",
    )


def ready_measurement_payload(
    output_path: Path,
    *,
    size_mm_xyz: tuple[float, float, float] = (10.0, 20.0, 30.0),
    warp_mm: float | None = 1.25,
    flatness_mm: float | None = None,
) -> dict[str, object]:
    size = list(size_mm_xyz)
    normalized_flatness = warp_mm if flatness_mm is None else flatness_mm
    warpage: dict[str, object]
    if warp_mm is None:
        warpage = {
            "available": False,
            "warp_mm": None,
            "flatness_mm": None,
            "points_used": 0,
            "method": "robust-top-plane-p95-p05",
            "reason": "insufficient_top_surface_points",
        }
    else:
        warpage = {
            "available": True,
            "warp_mm": warp_mm,
            "flatness_mm": normalized_flatness,
            "points_used": 240,
            "method": "robust-top-plane-p95-p05",
            "reason": "",
        }
    return {
        "schema_version": 1,
        "method": "open3d-aabb",
        "units": "mm",
        "coordinate_frame": "turntable_upright_xyz_mm",
        "axis_mapping": {"length": "X", "width": "Z", "height": "Y"},
        "state": "ready",
        "points_filtered": 240,
        "aabb_min_mm": [0.0, 0.0, 0.0],
        "aabb_max_mm": size,
        "size_mm": size,
        "size_mm_xyz": size,
        "length_mm": size[0],
        "width_mm": size[2],
        "height_mm": size[1],
        "flatness_mm": normalized_flatness,
        "warp_mm": warp_mm,
        "warpage": warpage,
        "output_ply": str(output_path),
    }


def trusted_npu_processing() -> dict[str, object]:
    return {
        "roi_source": "npu_mask",
        "pointcloud_source": "npu_mask",
        "pointcloud": {"available": True, "source": "npu_mask", "reason": ""},
        "segmentation": {"available": True, "reason": ""},
        "npu": {"mode": "required", "success": True, "fallback_used": False},
    }


class FakeMotionBackend:
    name = "fake"

    def __init__(self) -> None:
        self.homed_axes: list[tuple[str, ...]] = []
        self.relative_moves: list[float] = []
        self.angle = 0.0

    def snapshot(self) -> dict[str, object]:
        return {
            "rtthread": {"amp": "fake-live", "stepper_abi": "live"},
            "motion": {
                "turntable": {"actual": self.angle, "target": self.angle, "moving": False, "fault": False, "unit": "deg"},
                "height": {"actual": 123.0, "target": 123.0, "moving": False, "fault": False, "unit": "mm"},
                "pan": {"actual": 0.0, "target": 0.0, "moving": False, "fault": False, "unit": "deg"},
                "tilt": {"actual": 0.0, "target": 0.0, "moving": False, "fault": False, "unit": "deg"},
            },
        }

    def home_axes(self, axes: tuple[str, ...]) -> dict[str, object]:
        self.homed_axes.append(axes)
        if "turntable" in axes:
            self.angle = 0.0
        return {"ok": True, "results": {axis: {"ok": True, "mode": "software-zero"} for axis in axes}}

    def move_turntable_relative(self, delta_deg: float) -> dict[str, object]:
        self.relative_moves.append(delta_deg)
        self.angle = (self.angle + delta_deg) % 360.0
        return {"ok": True, "delta_deg": delta_deg, "target": self.angle}


class FakeRtLinkageBackend(FakeMotionBackend):
    def __init__(self) -> None:
        super().__init__()
        self.start_calls = 0
        self.ready_tokens = [
            {"capture_ready_seq": 1, "capture_index": 0, "angle_deg": 0.0, "pose": {"turntable_deg": 0.0}},
            {"capture_ready_seq": 2, "capture_index": 1, "angle_deg": 90.0, "pose": {"turntable_deg": 90.0}},
            {"capture_ready_seq": 3, "capture_index": 2, "angle_deg": 180.0, "pose": {"turntable_deg": 180.0}},
            {"capture_ready_seq": 4, "capture_index": 3, "angle_deg": -90.0, "pose": {"turntable_deg": -90.0}},
        ]
        self.done_tokens: list[int] = []
        self.wait_timeouts: list[float] = []
        self.linkage_status_calls = 0
        self.final_statuses = [
            {
                "available": True,
                "task_type": 0,
                "task_state": 8,
                "capture_index": 4,
                "capture_ready_seq": 4,
                "capture_done_seq": 4,
            }
        ]
        self.abort_calls = 0

    def start_linkage_scan4(self) -> dict[str, object]:
        self.start_calls += 1
        return {
            "ok": True,
            "task": "scan4",
            "linkage": {"task_type": 1, "capture_ready_seq": 0, "capture_done_seq": 0},
        }

    def wait_linkage_capture_ready(self, last_seq: int, timeout_s: float = 30.0) -> dict[str, object]:
        self.wait_timeouts.append(float(timeout_s))
        for token in self.ready_tokens:
            if int(token["capture_ready_seq"]) > int(last_seq):
                return token
        return {"ok": False, "error": "no more capture tokens"}

    def mark_linkage_capture_done(self, capture_ready_seq: int) -> dict[str, object]:
        self.done_tokens.append(int(capture_ready_seq))
        return {"ok": True, "capture_done_seq": int(capture_ready_seq)}

    def linkage_status(self) -> dict[str, object]:
        self.linkage_status_calls += 1
        if len(self.final_statuses) > 1:
            return self.final_statuses.pop(0)
        return self.final_statuses[0]

    def abort_linkage(self) -> dict[str, object]:
        self.abort_calls += 1
        return {"ok": True, "aborted": True}


class PreparingRtLinkageBackend(FakeRtLinkageBackend):
    def __init__(self) -> None:
        super().__init__()
        self.call_order: list[str] = []
        self.prepare_calls: list[dict[str, float]] = []

    def prepare_capture_pose(self, **pose: float) -> dict[str, object]:
        self.call_order.append("prepare")
        self.prepare_calls.append(dict(pose))
        return {"ok": True, "pose": dict(pose)}

    def start_linkage_scan4(self) -> dict[str, object]:
        self.call_order.append("start")
        return super().start_linkage_scan4()

    def snapshot(self) -> dict[str, object]:
        return fixed_pose_snapshot()


class CaptureSessionTests(unittest.TestCase):
    def test_bilinear_resample_supports_legacy_pillow(self) -> None:
        legacy_image = SimpleNamespace(BILINEAR=123)

        self.assertEqual(_bilinear_resample(legacy_image), 123)

    def test_invalid_actual_turntable_mdeg_is_not_accepted_as_zero_feedback(self) -> None:
        capture = {
            "linkage": {
                "linkage": {
                    "actual_turntable_mdeg": "not-a-number",
                }
            }
        }

        with self.assertRaisesRegex(ValueError, "missing actual turntable feedback"):
            FourAngleCaptureService._capture_actual_turntable_deg(capture, 0.0)

    def test_invalid_target_turntable_mdeg_is_rejected_before_capture(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=FakeMotionBackend(),
                capture_func=lambda **_kwargs: {"points": 1},
                merge_func=lambda *_args: {"ok": True},
            )
            token = {
                "capture_ready_seq": 1,
                "capture_index": 0,
                "angle_deg": 0.0,
                "linkage": {"target_turntable_mdeg": "not-a-number"},
            }

            with self.assertRaisesRegex(RuntimeError, "invalid millidegree angle"):
                service._validate_capture_token(token, 0, 0.0)

    def test_merge_named_session_rejects_path_traversal(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=FakeMotionBackend(),
                merge_func=lambda *_args: {"ok": True},
            )

            result = service.merge_session("../outside")

        self.assertFalse(result["ok"])
        self.assertIn("invalid session_id", result["error"])

    def test_legacy_session_remeasure_quarantines_untrusted_default_ply(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root / "sessions" / "legacy-session"
            session_dir.mkdir(parents=True)
            merged_ply = session_dir / "merged_turntable.ply"
            merged_ply.write_text("legacy ply", encoding="ascii")
            session = {
                "session_id": "legacy-session",
                "captures": [{"angle_deg": angle} for angle in SCAN_ANGLES],
                "merged_ply": str(merged_ply),
            }
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=lambda *_args: self.fail("legacy session must not enter merge_func"),
            )

            result = service.merge_session("legacy-session")
            persisted = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            measurement = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))
            debug_ply = session_dir / "intermediate" / "merged_turntable_geometry_debug.ply"
            debug_payload = debug_ply.read_text(encoding="ascii")
            final_ply_exists = merged_ply.exists()
            persisted_debug_ply = Path(persisted["debug_ply"]).resolve()
            expected_debug_ply = debug_ply.resolve()

        self.assertFalse(result["ok"])
        self.assertEqual(result["state"], "unavailable")
        self.assertEqual(
            result["measurement"]["unavailable_reason"],
            "legacy_session_missing_calibration_snapshot",
        )
        self.assertFalse(final_ply_exists)
        self.assertEqual(debug_payload, "legacy ply")
        self.assertEqual(persisted["merged_ply"], "")
        self.assertEqual(persisted_debug_ply, expected_debug_ply)
        self.assertEqual(persisted["pointcloud_source"], "legacy_untrusted")
        self.assertFalse(persisted["foreground_available"])
        self.assertFalse(persisted["final_result_available"])
        self.assertEqual(
            persisted["final_result_reason"],
            "legacy_session_missing_calibration_snapshot",
        )
        self.assertEqual(measurement, persisted["measurement"])
        self.assertIsNone(measurement["length_mm"])
        self.assertIsNone(measurement["width_mm"])
        self.assertIsNone(measurement["height_mm"])
        self.assertIsNone(measurement["warp_mm"])

    def test_legacy_session_missing_coordinate_evidence_reports_contract_reason(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root / "sessions" / "legacy-coordinate"
            session_dir.mkdir(parents=True)
            merged_ply = session_dir / "merged_turntable.ply"
            merged_ply.write_text("legacy ply", encoding="ascii")
            measurement = ready_measurement_payload(merged_ply)
            measurement.pop("coordinate_frame")
            session = {
                "session_id": "legacy-coordinate",
                "captures": [{"angle_deg": angle} for angle in SCAN_ANGLES],
                "merged_ply": str(merged_ply),
                "measurement": measurement,
            }
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
            (session_dir / "measurement.json").write_text(json.dumps(measurement), encoding="utf-8")
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=lambda *_args: self.fail("legacy session must not enter merge_func"),
            )

            result = service.merge_session("legacy-coordinate")
            persisted = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))
            debug_ply = Path(result["debug_ply"])
            ply_preserved = debug_ply.read_text(encoding="ascii") == "legacy ply"
            final_exists = merged_ply.exists()

        self.assertFalse(result["ok"])
        self.assertTrue(ply_preserved)
        self.assertFalse(final_exists)
        self.assertEqual(
            persisted["unavailable_reason"],
            "measurement_contract_coordinate_frame_missing",
        )
        self.assertFalse(persisted["size_ready"])
        self.assertIsNone(persisted["coordinate_frame"])
        self.assertIsNone(persisted["size_mm"])

    def test_legacy_session_conflicting_measurement_sources_report_conflict(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root / "sessions" / "legacy-conflict"
            session_dir.mkdir(parents=True)
            merged_ply = session_dir / "merged_turntable.ply"
            merged_ply.write_text("legacy ply", encoding="ascii")
            session_measurement = ready_measurement_payload(merged_ply)
            file_measurement = ready_measurement_payload(
                merged_ply,
                size_mm_xyz=(11.0, 21.0, 31.0),
            )
            session = {
                "session_id": "legacy-conflict",
                "captures": [{"angle_deg": angle} for angle in SCAN_ANGLES],
                "merged_ply": str(merged_ply),
                "measurement": session_measurement,
            }
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
            (session_dir / "measurement.json").write_text(
                json.dumps(file_measurement),
                encoding="utf-8",
            )
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=lambda *_args: self.fail("legacy session must not enter merge_func"),
            )

            result = service.merge_session("legacy-conflict")
            persisted_session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            persisted_measurement = json.loads(
                (session_dir / "measurement.json").read_text(encoding="utf-8")
            )
            debug_ply = Path(result["debug_ply"])
            ply_preserved = debug_ply.read_text(encoding="ascii") == "legacy ply"
            final_exists = merged_ply.exists()

        self.assertFalse(result["ok"])
        self.assertTrue(ply_preserved)
        self.assertFalse(final_exists)
        self.assertEqual(persisted_measurement, persisted_session["measurement"])
        self.assertEqual(persisted_measurement["unavailable_reason"], "measurement_sources_conflict")
        self.assertFalse(persisted_measurement["size_ready"])
        self.assertIsNone(persisted_measurement["size_mm"])

    def test_merge_keeps_ply_but_rejects_ready_measurement_missing_coordinate_evidence(self) -> None:
        for missing_key in ("coordinate_frame", "axis_mapping"):
            with self.subTest(missing_key=missing_key), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                session_dir = root / "sessions" / "legacy-measurement"
                session_dir.mkdir(parents=True)
                write_merge_session(session_dir)

                def merge_with_legacy_measurement(
                    _session_dir: Path,
                    output_path: Path,
                ) -> dict[str, object]:
                    output_path.write_text("legacy ply", encoding="ascii")
                    measurement = ready_measurement_payload(output_path)
                    measurement.pop(missing_key)
                    return {
                        "ok": True,
                        "output": str(output_path),
                        "measurement": measurement,
                        "processing": trusted_npu_processing(),
                    }

                service = FourAngleCaptureService(
                    xtion_dir=root,
                    motion_backend=FakeMotionBackend(),
                    merge_func=merge_with_legacy_measurement,
                )
                service.current_session_dir = session_dir

                result = service.merge_current_session()
                persisted_session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
                persisted_measurement = json.loads(
                    (session_dir / "measurement.json").read_text(encoding="utf-8")
                )
                ply_preserved = (session_dir / "merged_turntable.ply").is_file()

            self.assertTrue(result["ok"])
            self.assertTrue(ply_preserved)
            self.assertEqual(persisted_measurement, persisted_session["measurement"])
            self.assertEqual(persisted_measurement["state"], "unavailable")
            self.assertFalse(persisted_measurement["size_ready"])
            self.assertIn(missing_key, persisted_measurement["unavailable_reason"])
            self.assertIsNone(persisted_measurement["size_mm"])
            self.assertIsNone(persisted_measurement["length_mm"])
            self.assertIsNone(persisted_measurement["width_mm"])
            self.assertIsNone(persisted_measurement["height_mm"])
            self.assertIsNone(persisted_measurement[missing_key])

    def test_merge_keeps_ply_but_rejects_conflicting_axis_mapping(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root / "sessions" / "conflicting-axis"
            session_dir.mkdir(parents=True)
            write_merge_session(session_dir)

            def merge_with_conflicting_mapping(
                _session_dir: Path,
                output_path: Path,
            ) -> dict[str, object]:
                output_path.write_text("ply", encoding="ascii")
                measurement = ready_measurement_payload(output_path)
                measurement["axis_mapping"] = {"length": "X", "width": "Y", "height": "Z"}
                return {
                    "ok": True,
                    "output": str(output_path),
                    "measurement": measurement,
                    "processing": trusted_npu_processing(),
                }

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=merge_with_conflicting_mapping,
            )
            service.current_session_dir = session_dir

            result = service.merge_current_session()
            measurement = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))

        self.assertTrue(result["ok"])
        self.assertTrue(measurement["processing"]["pointcloud"]["available"])
        self.assertEqual(measurement["state"], "unavailable")
        self.assertFalse(measurement["size_ready"])
        self.assertEqual(
            measurement["unavailable_reason"],
            "measurement_contract_axis_mapping_mismatch",
        )
        self.assertEqual(
            measurement["axis_mapping"],
            {"length": "X", "width": "Y", "height": "Z"},
        )
        self.assertIsNone(measurement["size_mm"])

    def test_merge_fails_closed_when_returned_and_file_measurements_conflict(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root / "sessions" / "conflicting-sources"
            session_dir.mkdir(parents=True)
            write_merge_session(session_dir)

            def merge_with_conflicting_sources(
                merge_session_dir: Path,
                output_path: Path,
            ) -> dict[str, object]:
                output_path.write_text("ply", encoding="ascii")
                file_measurement = ready_measurement_payload(
                    output_path,
                    size_mm_xyz=(11.0, 21.0, 31.0),
                )
                (merge_session_dir / "measurement.json").write_text(
                    json.dumps(file_measurement),
                    encoding="utf-8",
                )
                returned_measurement = ready_measurement_payload(output_path)
                return {
                    "ok": True,
                    "output": str(output_path),
                    "measurement": returned_measurement,
                    "processing": trusted_npu_processing(),
                }

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=merge_with_conflicting_sources,
            )
            service.current_session_dir = session_dir

            result = service.merge_current_session()
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            measurement = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))
            ply_preserved = (session_dir / "merged_turntable.ply").is_file()

        self.assertTrue(result["ok"])
        self.assertTrue(ply_preserved)
        self.assertEqual(measurement, session["measurement"])
        self.assertEqual(measurement["state"], "unavailable")
        self.assertEqual(measurement["unavailable_reason"], "measurement_sources_conflict")
        self.assertFalse(measurement["size_ready"])
        self.assertIsNone(measurement["size_mm"])
        self.assertIsNone(measurement["warp_mm"])

    def test_legacy_warp_value_without_explicit_evidence_remains_unavailable(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            summary_path = root / "measurement.json"
            measurement = ready_measurement_payload(output_path, warp_mm=0.0)
            measurement.pop("warpage")
            summary_path.write_text(json.dumps(measurement), encoding="utf-8")

            normalized = FourAngleCaptureService._read_measurement_summary(
                summary_path,
                output_path,
            )

        self.assertEqual(normalized["state"], "ready")
        self.assertTrue(normalized["size_ready"])
        self.assertFalse(normalized["warp_available"])
        self.assertIsNone(normalized["warp_mm"])
        self.assertIsNone(normalized["flatness_mm"])
        self.assertEqual(normalized["warpage"]["reason"], "warpage_evidence_missing")

    def test_conflicting_warp_availability_declaration_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            summary_path = root / "measurement.json"
            measurement = ready_measurement_payload(output_path, warp_mm=0.0)
            measurement["warp_available"] = False
            summary_path.write_text(json.dumps(measurement), encoding="utf-8")

            normalized = FourAngleCaptureService._read_measurement_summary(
                summary_path,
                output_path,
            )

        self.assertTrue(normalized["size_ready"])
        self.assertFalse(normalized["warp_available"])
        self.assertIsNone(normalized["warp_mm"])
        self.assertEqual(normalized["warpage"]["reason"], "warpage_availability_conflict")

    def test_explicit_ready_measurement_with_complete_zero_warp_evidence_passes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            summary_path = root / "measurement.json"
            summary_path.write_text(
                json.dumps(ready_measurement_payload(output_path, warp_mm=0.0)),
                encoding="utf-8",
            )

            normalized = FourAngleCaptureService._read_measurement_summary(
                summary_path,
                output_path,
            )

        self.assertEqual(normalized["state"], "ready")
        self.assertTrue(normalized["size_ready"])
        self.assertEqual(normalized["coordinate_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(
            normalized["axis_mapping"],
            {"length": "X", "width": "Z", "height": "Y"},
        )
        self.assertTrue(normalized["warp_available"])
        self.assertEqual(normalized["warp_mm"], 0.0)
        self.assertEqual(normalized["warpage"]["method"], "robust-top-plane-p95-p05")

    def test_visual_rotation_rejects_four_identical_textured_views(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image = np.zeros((120, 160), dtype=np.uint8)
            image[50:80, 65:95] = 255
            paths = []
            for index in range(4):
                path = root / f"rgb_{index}.png"
                Image.fromarray(image).save(path)
                paths.append(path)

            result = evaluate_visual_rotation(paths)

        self.assertTrue(result["available"])
        self.assertFalse(result["changed"])
        self.assertEqual(result["reason"], "views_are_nearly_identical")

    def test_visual_rotation_is_unavailable_for_textureless_views(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            paths = []
            for index in range(4):
                path = root / f"rgb_{index}.png"
                Image.fromarray(np.full((120, 160), 80, dtype=np.uint8)).save(path)
                paths.append(path)

            result = evaluate_visual_rotation(paths)

        self.assertFalse(result["available"])
        self.assertIsNone(result["changed"])
        self.assertEqual(result["reason"], "insufficient_visual_texture")
    def test_scan_angles_are_fixed_to_four_cardinal_positions(self) -> None:
        self.assertEqual(SCAN_ANGLES, (0.0, 90.0, 180.0, 270.0))

    def test_production_capture_isolated_in_subprocess(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())
            outputs = {
                "rgb_path": root / "rgb.png",
                "depth_path": root / "depth.png",
                "depth_raw_path": root / "depth.tiff",
                "ply_path": root / "capture.ply",
            }

            def run_capture(command, **kwargs):
                for path in outputs.values():
                    path.write_bytes(b"capture")
                return SimpleNamespace(returncode=0, stdout=json.dumps({"points": 123}), stderr="")

            with mock.patch("capture_session.subprocess.run", side_effect=run_capture) as run:
                stats = service._capture_current_pose(angle_deg=0.0, **outputs)

            command = run.call_args.args[0]
            self.assertEqual(stats["points"], 123)
            self.assertIn("xtion_pointcloud_capture.py", command[1])
            self.assertIn("--json", command)
            self.assertEqual(run.call_args.kwargs["timeout"], 30.0)

    def test_production_capture_retries_transient_openni_usb_open_failure(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sleeps: list[float] = []
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                sleep_func=sleeps.append,
            )
            outputs = {
                "rgb_path": root / "rgb.png",
                "depth_path": root / "depth.png",
                "depth_raw_path": root / "depth.tiff",
                "ply_path": root / "capture.ply",
            }
            attempts = 0

            def run_capture(command, **kwargs):
                nonlocal attempts
                attempts += 1
                if attempts == 1:
                    outputs["rgb_path"].write_bytes(b"partial")
                    return SimpleNamespace(
                        returncode=1,
                        stdout="",
                        stderr="OpenNIError: Failed to send a USB control request!",
                    )
                self.assertFalse(outputs["rgb_path"].exists())
                for path in outputs.values():
                    path.write_bytes(b"capture")
                return SimpleNamespace(returncode=0, stdout=json.dumps({"points": 456}), stderr="")

            with mock.patch("capture_session.subprocess.run", side_effect=run_capture) as run:
                stats = service._capture_current_pose(angle_deg=0.0, **outputs)

            self.assertEqual(stats["points"], 456)
            self.assertEqual(run.call_count, 2)
            self.assertEqual(sleeps, [2.0])

    def test_production_capture_does_not_retry_non_transient_failure(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sleeps: list[float] = []
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                sleep_func=sleeps.append,
            )
            outputs = {
                "rgb_path": root / "rgb.png",
                "depth_path": root / "depth.png",
                "depth_raw_path": root / "depth.tiff",
                "ply_path": root / "capture.ply",
            }
            completed = SimpleNamespace(returncode=2, stdout="", stderr="invalid calibration")

            with mock.patch("capture_session.subprocess.run", return_value=completed) as run:
                with self.assertRaisesRegex(RuntimeError, "invalid calibration"):
                    service._capture_current_pose(angle_deg=0.0, **outputs)

            self.assertEqual(run.call_count, 1)
            self.assertEqual(sleeps, [])

    def test_production_capture_retries_timeout_and_removes_partial_outputs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sleeps: list[float] = []
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                sleep_func=sleeps.append,
            )
            outputs = {
                "rgb_path": root / "rgb.png",
                "depth_path": root / "depth.png",
                "depth_raw_path": root / "depth.tiff",
                "ply_path": root / "capture.ply",
            }
            attempts = 0

            def run_capture(command, **kwargs):
                nonlocal attempts
                attempts += 1
                if attempts == 1:
                    outputs["rgb_path"].write_bytes(b"partial")
                    raise subprocess.TimeoutExpired(command, 30.0)
                self.assertFalse(outputs["rgb_path"].exists())
                for path in outputs.values():
                    path.write_bytes(b"capture")
                return SimpleNamespace(returncode=0, stdout=json.dumps({"points": 321}), stderr="")

            with mock.patch("capture_session.subprocess.run", side_effect=run_capture) as run:
                stats = service._capture_current_pose(angle_deg=0.0, **outputs)

            self.assertEqual(stats["points"], 321)
            self.assertEqual(run.call_count, 2)
            self.assertEqual(sleeps, [2.0])

    def test_production_capture_checks_stdout_and_stderr_for_transient_marker(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend(), sleep_func=lambda _: None)
            outputs = {
                "rgb_path": root / "rgb.png",
                "depth_path": root / "depth.png",
                "depth_raw_path": root / "depth.tiff",
                "ply_path": root / "capture.ply",
            }
            success = SimpleNamespace(returncode=0, stdout=json.dumps({"points": 123}), stderr="")

            def finish_capture(*_args, **_kwargs):
                for path in outputs.values():
                    path.write_bytes(b"capture")
                return success

            first = SimpleNamespace(
                returncode=1,
                stdout="OpenNIError: Failed to send a USB control request!",
                stderr="capture helper warning",
            )
            attempts = 0

            def run_capture(*args, **kwargs):
                nonlocal attempts
                attempts += 1
                if attempts == 1:
                    return first
                return finish_capture(*args, **kwargs)

            with mock.patch("capture_session.subprocess.run", side_effect=run_capture) as run:
                stats = service._capture_current_pose(angle_deg=0.0, **outputs)

            self.assertEqual(stats["points"], 123)
            self.assertEqual(run.call_count, 2)

    def test_production_capture_fails_closed_when_stale_output_cannot_be_removed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())
            outputs = {
                "rgb_path": root / "rgb.png",
                "depth_path": root / "depth.png",
                "depth_raw_path": root / "depth.tiff",
                "ply_path": root / "capture.ply",
            }
            outputs["rgb_path"].write_bytes(b"stale")

            with mock.patch.object(Path, "unlink", side_effect=PermissionError("locked")), mock.patch(
                "capture_session.subprocess.run"
            ) as run:
                with self.assertRaisesRegex(RuntimeError, "cannot remove stale capture output"):
                    service._capture_current_pose(angle_deg=0.0, **outputs)

            run.assert_not_called()

    def test_production_capture_rejects_zero_point_result(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())
            outputs = {
                "rgb_path": root / "rgb.png",
                "depth_path": root / "depth.png",
                "depth_raw_path": root / "depth.tiff",
                "ply_path": root / "capture.ply",
            }

            def run_capture(*_args, **_kwargs):
                for path in outputs.values():
                    path.write_bytes(b"capture")
                return SimpleNamespace(returncode=0, stdout=json.dumps({"points": 0}), stderr="")

            with mock.patch("capture_session.subprocess.run", side_effect=run_capture):
                with self.assertRaisesRegex(RuntimeError, "zero points"):
                    service._capture_current_pose(angle_deg=0.0, **outputs)

    def test_production_merge_fails_closed_when_session_is_missing(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            service = FourAngleCaptureService(xtion_dir=Path(tmp), motion_backend=FakeMotionBackend())

            with mock.patch("capture_session.subprocess.run") as run:
                with self.assertRaisesRegex(ValueError, "production capture session"):
                    service._merge_session(Path(tmp) / "session", Path(tmp) / "merged.ply")

            run.assert_not_called()

    def test_production_merge_requires_session_calibration_snapshot(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            session.pop("calibration_snapshot")
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            with mock.patch("capture_session.subprocess.run") as run:
                with self.assertRaises(Exception) as raised:
                    service._merge_session(session_dir, root / "merged.ply")
                self.assertIn("calibration snapshot", str(raised.exception))

            run.assert_not_called()

    def test_production_merge_uses_session_calibration_after_current_file_changes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            calibration_path = write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            calibration_path.write_text(
                json.dumps(turntable_roi_payload(axis_point_mm=[90.0, 80.0, 70.0])),
                encoding="utf-8",
            )
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            def run_merge(command: list[str], **_kwargs: object) -> SimpleNamespace:
                output_path = Path(command[command.index("--output") + 1])
                summary_path = Path(command[command.index("--summary-json") + 1])
                output_path.write_text("ply", encoding="ascii")
                summary_path.write_text(
                    json.dumps(ready_measurement_payload(output_path, warp_mm=None)),
                    encoding="utf-8",
                )
                return SimpleNamespace(returncode=0, stdout="ok")

            with mock.patch("capture_session.subprocess.run", side_effect=run_merge) as run:
                result = service._merge_session(session_dir, root / "merged.ply")

            command = run.call_args.args[0]

        self.assertTrue(result["ok"])
        self.assertNotIn("--turntable-roi", command)
        self.assertIn("--axis-point-mm=10,20,30", command)
        self.assertEqual(result["measurement"]["calibration_source"], "session-snapshot")

    def test_production_merge_uses_strict_calibration_instead_of_disabling_roi(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            calibration_path = write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            def run_merge(command: list[str], **_kwargs: object) -> SimpleNamespace:
                output_path = Path(command[command.index("--output") + 1])
                summary_path = Path(command[command.index("--summary-json") + 1])
                output_path.write_text("ply", encoding="ascii")
                summary_path.write_text(
                    json.dumps(
                        ready_measurement_payload(
                            output_path,
                            warp_mm=1.25,
                            flatness_mm=1.1,
                        )
                    ),
                    encoding="utf-8",
                )
                return SimpleNamespace(returncode=0, stdout="ok")

            with mock.patch("capture_session.subprocess.run", side_effect=run_merge) as run:
                result = service._merge_session(session_dir, root / "merged.ply")

            command = run.call_args.args[0]
            self.assertTrue(result["ok"])
            self.assertNotIn("--turntable-roi", command)
            self.assertNotIn(str(calibration_path), command)
            self.assertIn("--axis-point-mm=10,20,30", command)
            self.assertEqual(command[command.index("--radius-mm") + 1], "125")

    def test_production_merge_reads_structured_measurement_summary(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            def run_merge(command: list[str], **_kwargs: object) -> SimpleNamespace:
                summary_path = Path(command[command.index("--summary-json") + 1])
                output_path = Path(command[command.index("--output") + 1])
                output_path.write_text("ply", encoding="ascii")
                summary_path.write_text(
                    json.dumps(
                        {
                            **ready_measurement_payload(
                                output_path,
                                size_mm_xyz=(100.0, 50.0, 25.0),
                                warp_mm=1.25,
                                flatness_mm=1.1,
                            ),
                            "points_filtered": 123,
                            "aabb_min_mm": [1.0, 2.0, 3.0],
                            "aabb_max_mm": [101.0, 52.0, 28.0],
                        }
                    ),
                    encoding="utf-8",
                )
                return SimpleNamespace(returncode=0, stdout="merge ok")

            npu_result = {
                "roi_source": "npu_mask",
                "pointcloud_source": "npu_mask",
                "mask_paths": [str(session_dir / f"mask_{index}.u8") for index in range(4)],
                "processing": {
                    "roi_source": "npu_mask",
                    "pointcloud_source": "npu_mask",
                    "segmentation": {"available": True, "reason": ""},
                    "measurement": {
                        "available": None,
                        "reason": "pending_measurement_quality_gates",
                    },
                    "npu": {"mode": "auto", "success": True, "fallback_used": False},
                },
            }
            with mock.patch("capture_session.run_npu_pipeline", return_value=npu_result), mock.patch(
                "capture_session.subprocess.run", side_effect=run_merge
            ):
                result = service._merge_and_apply(
                    session_dir,
                    service._read_session(session_dir),
                )
            measurement_file = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))
            persisted_session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))

        self.assertTrue(result["ok"])
        self.assertEqual(result["measurement"]["size_mm"], [100.0, 50.0, 25.0])
        self.assertEqual(result["measurement"]["points_filtered"], 123)
        self.assertEqual(result["measurement"]["flatness_mm"], 1.1)
        self.assertEqual(result["measurement"]["warp_mm"], 1.25)
        self.assertTrue(result["processing"]["measurement"]["available"])
        self.assertEqual(result["processing"]["measurement"]["reason"], "")
        self.assertTrue(result["foreground_available"])
        self.assertTrue(result["final_result_available"])
        self.assertEqual(
            persisted_session["merged_ply"],
            str(session_dir / "merged_turntable.ply"),
        )
        self.assertEqual(persisted_session["pointcloud_source"], "npu_mask")
        self.assertTrue(persisted_session["foreground_available"])
        self.assertTrue(persisted_session["final_result_available"])
        self.assertEqual(persisted_session["final_result_reason"], "")
        self.assertEqual(measurement_file, result["measurement"])
        self.assertEqual(persisted_session["measurement"], measurement_file)

    def test_production_merge_uses_recorded_actual_angles_and_session_roi(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            actual_angles = (0.2, 89.7, 180.1, -90.2)
            captures = []
            for commanded, actual in zip(SCAN_ANGLES, actual_angles):
                ply_path = session_dir / f"capture_{int(commanded):03d}.ply"
                ply_path.write_text("ply", encoding="ascii")
                captures.append(
                    {
                        "angle_deg": commanded,
                        "ply_path": str(ply_path),
                        "motion_after": fixed_pose_snapshot(turntable_deg=actual),
                    }
                )
            session = {
                "session_id": session_dir.name,
                "calibration_snapshot": {
                    **turntable_roi_payload(axis_point_mm=[-43.0, 49.0, 508.0]),
                    "axis": {
                        "point_mm": [-43.0, 49.0, 508.0],
                        "direction": [-0.03, -0.52, 0.85],
                    },
                },
                "captures": captures,
            }
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            def run_merge(command: list[str], **_kwargs: object) -> SimpleNamespace:
                output_path = Path(command[command.index("--output") + 1])
                summary_path = Path(command[command.index("--summary-json") + 1])
                output_path.write_text("ply", encoding="ascii")
                summary_path.write_text(
                    json.dumps(ready_measurement_payload(output_path, warp_mm=None)),
                    encoding="utf-8",
                )
                return SimpleNamespace(returncode=0, stdout="merge ok")

            with mock.patch("capture_session.subprocess.run", side_effect=run_merge) as run:
                service._merge_session(session_dir, session_dir / "merged_turntable.ply")

            command = run.call_args.args[0]
            capture_values = [
                command[index + 1]
                for index, value in enumerate(command)
                if value == "--capture"
            ]
            persisted = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))

        self.assertEqual(
            [round(float(value.split("=", 1)[0]), 3) for value in capture_values],
            [0.0, 89.5, 179.9, 269.6],
        )
        self.assertIn("--axis-point-mm=-43,49,508", command)
        direction_arg = next(value for value in command if value.startswith("--axis-direction="))
        normalized_direction = np.asarray([-0.03, -0.52, 0.85], dtype=float)
        normalized_direction /= np.linalg.norm(normalized_direction)
        np.testing.assert_allclose(
            [float(value) for value in direction_arg.split("=", 1)[1].split(",")],
            normalized_direction,
            atol=1e-6,
        )
        self.assertNotIn("--turntable-roi", command)
        self.assertEqual(
            [capture["commanded_angle_deg"] for capture in persisted["captures"]],
            list(SCAN_ANGLES),
        )
        self.assertEqual(
            [round(capture["registration_angle_deg"], 3) for capture in persisted["captures"]],
            [0.0, 89.5, 179.9, 269.6],
        )

    def test_production_merge_rejects_actual_angle_outside_tolerance(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            session["captures"][1]["actual_angle_deg"] = 88.0
            session["captures"][1]["motion_after"] = fixed_pose_snapshot(turntable_deg=88.0)
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            with mock.patch("capture_session.subprocess.run") as run:
                with self.assertRaisesRegex(ValueError, "registration angle error"):
                    service._merge_session(session_dir, session_dir / "merged_turntable.ply")

            run.assert_not_called()

    def test_measurement_summary_rejects_zero_dimension(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            summary_path = root / "measurement.json"
            summary_path.write_text(
                json.dumps(
                    {
                        **ready_measurement_payload(output_path, warp_mm=None),
                        "aabb_min_mm": [0.0, 0.0, 0.0],
                        "aabb_max_mm": [10.0, 0.0, 30.0],
                        "size_mm": [10.0, 0.0, 30.0],
                        "size_mm_xyz": [10.0, 0.0, 30.0],
                        "height_mm": 0.0,
                    }
                ),
                encoding="utf-8",
            )

            with self.assertRaisesRegex(RuntimeError, "invalid value"):
                FourAngleCaptureService._read_measurement_summary(summary_path, output_path)

    def test_measurement_summary_normalizes_api_dimensions_and_unavailable_warpage(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            summary_path = root / "measurement.json"
            summary_path.write_text(
                json.dumps(
                    {
                        **ready_measurement_payload(
                            output_path,
                            size_mm_xyz=(100.0, 50.0, 25.0),
                            warp_mm=None,
                        ),
                        "aabb_min_mm": [1.0, 2.0, 3.0],
                        "aabb_max_mm": [101.0, 52.0, 28.0],
                    }
                ),
                encoding="utf-8",
            )

            measurement = FourAngleCaptureService._read_measurement_summary(summary_path, output_path)

        self.assertEqual(measurement["coordinate_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(
            measurement["axis_mapping"],
            {"length": "X", "width": "Z", "height": "Y"},
        )
        self.assertEqual(measurement["size_mm_xyz"], [100.0, 50.0, 25.0])
        self.assertEqual(measurement["length_mm"], 100.0)
        self.assertEqual(measurement["width_mm"], 25.0)
        self.assertEqual(measurement["height_mm"], 50.0)
        self.assertEqual(measurement["state"], "ready")
        self.assertTrue(measurement["size_ready"])
        self.assertFalse(measurement["warp_available"])
        self.assertFalse(measurement["warpage"]["available"])
        self.assertIsNone(measurement["warpage"]["warp_mm"])
        self.assertEqual(measurement["warpage"]["reason"], "insufficient_top_surface_points")

    def test_measurement_summary_rejects_conflicting_axis_mapping_or_dimensions(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            base = {
                **ready_measurement_payload(
                    output_path,
                    size_mm_xyz=(100.0, 50.0, 25.0),
                    warp_mm=None,
                ),
                "aabb_min_mm": [1.0, 2.0, 3.0],
                "aabb_max_mm": [101.0, 52.0, 28.0],
            }
            invalid = (
                ({**base, "axis_mapping": {"length": "X", "width": "Y", "height": "Z"}}, "axis_mapping"),
                ({**base, "width_mm": 50.0}, "width_mm"),
                (
                    {
                        **base,
                        "aabb_min_mm": [0.0, 0.0, 0.0],
                        "aabb_max_mm": [1.0, 50.0, 25.0],
                        "size_mm": [True, 50.0, 25.0],
                        "size_mm_xyz": [True, 50.0, 25.0],
                        "length_mm": 1.0,
                    },
                    "invalid value",
                ),
            )
            for payload, message in invalid:
                with self.subTest(message=message):
                    summary_path = root / "measurement.json"
                    summary_path.write_text(json.dumps(payload), encoding="utf-8")
                    with self.assertRaisesRegex(RuntimeError, message):
                        FourAngleCaptureService._read_measurement_summary(summary_path, output_path)

    def test_measurement_summary_accepts_horizontal_percentile_aabb(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            payload = {
                **ready_measurement_payload(
                    output_path,
                    size_mm_xyz=(112.63, 121.384, 111.23),
                    warp_mm=None,
                ),
                "method": "horizontal-percentile-aabb",
                "horizontal_bounds_method": "percentile",
                "horizontal_percentile": 0.05,
            }
            summary_path = root / "measurement.json"
            summary_path.write_text(json.dumps(payload), encoding="utf-8")

            measurement = FourAngleCaptureService._read_measurement_summary(
                summary_path,
                output_path,
            )

        self.assertEqual(measurement["method"], "horizontal-percentile-aabb")
        self.assertEqual(measurement["horizontal_bounds_method"], "percentile")
        self.assertEqual(measurement["horizontal_percentile"], 0.05)

    def test_measurement_summary_rejects_invalid_horizontal_percentile_contract(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output_path = root / "merged.ply"
            output_path.write_text("ply", encoding="ascii")
            base = {
                **ready_measurement_payload(output_path, warp_mm=None),
                "method": "horizontal-percentile-aabb",
                "horizontal_bounds_method": "percentile",
                "horizontal_percentile": 0.05,
            }
            invalid = (
                {**base, "horizontal_bounds_method": "aabb"},
                {**base, "horizontal_percentile": None},
                {**base, "horizontal_percentile": 50.0},
            )
            for payload in invalid:
                with self.subTest(payload=payload):
                    summary_path = root / "measurement.json"
                    summary_path.write_text(json.dumps(payload), encoding="utf-8")
                    with self.assertRaisesRegex(RuntimeError, "horizontal percentile"):
                        FourAngleCaptureService._read_measurement_summary(
                            summary_path,
                            output_path,
                        )

    def test_production_auto_fallback_persists_only_diagnostic_geometry_ply(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            for angle in SCAN_ANGLES:
                suffix = f"{int(angle):03d}"
                (session_dir / f"rgb_{suffix}.png").write_bytes(b"rgb")
                (session_dir / f"depth_raw_{suffix}.tiff").write_bytes(b"depth")
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            def run_merge(command: list[str], **_kwargs: object) -> SimpleNamespace:
                output_path = Path(command[command.index("--output") + 1])
                summary_path = Path(command[command.index("--summary-json") + 1])
                output_path.write_text("ply", encoding="ascii")
                unavailable_summary = {
                    "schema_version": 1,
                    "method": "open3d-aabb",
                    "units": "mm",
                    "coordinate_frame": "turntable_upright_xyz_mm",
                    "axis_mapping": {"length": "X", "width": "Z", "height": "Y"},
                    "state": "unavailable",
                    "unavailable_reason": "foreground_segmentation_unavailable",
                    "points_filtered": 0,
                    "aabb_min_mm": None,
                    "aabb_max_mm": None,
                    "size_mm": None,
                    "size_mm_xyz": None,
                    "length_mm": None,
                    "width_mm": None,
                    "height_mm": None,
                    "flatness_mm": None,
                    "warp_mm": None,
                    "warpage": {
                        "available": False,
                        "warp_mm": None,
                        "flatness_mm": None,
                        "reason": "measurement_unavailable:foreground_segmentation_unavailable",
                    },
                    "filter_mode": "geometry_roi",
                    "measurement_quality": {
                        "registration": {"available": True, "reason": ""},
                        "angle_sign_validation": {"available": True, "selected_sign": 1},
                        "background_filter": {"base_plane_removed": True},
                    },
                    "roi": {"effective_radius_mm": 122.0},
                    "pointcloud": {"available": True, "source": "geometry_roi"},
                    "output_ply": str(output_path),
                }
                summary_path.write_text(
                    json.dumps(unavailable_summary),
                    encoding="utf-8",
                )
                return SimpleNamespace(returncode=0, stdout="ok")

            npu_result = {
                "roi_source": None,
                "pointcloud_source": "geometry_roi",
                "mask_paths": [],
                "processing": {
                    "roi_source": None,
                    "pointcloud_source": "geometry_roi",
                    "segmentation": {
                        "available": False,
                        "reason": "model unavailable",
                    },
                    "measurement": {
                        "available": False,
                        "reason": "foreground_segmentation_unavailable",
                    },
                    "npu": {
                        "mode": "auto",
                        "success": False,
                        "fallback_used": True,
                        "fallback_reason": "model unavailable",
                    },
                },
            }
            with mock.patch("capture_session.run_npu_pipeline", return_value=npu_result), mock.patch(
                "capture_session.subprocess.run", side_effect=run_merge
            ) as run:
                result = service._merge_and_apply(
                    session_dir,
                    service._read_session(session_dir),
                )

            command = run.call_args.args[0]
            persisted = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))
            persisted_session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            final_path = session_dir / "merged_turntable.ply"
            debug_path = session_dir / "intermediate" / "merged_turntable_geometry_debug.ply"
            final_path_exists = final_path.exists()
            debug_path_exists = debug_path.is_file()

        self.assertNotIn("--mask", command)
        self.assertEqual(Path(command[command.index("--output") + 1]), debug_path)
        self.assertIsNone(result["processing"]["roi_source"])
        self.assertTrue(result["ply"]["available"])
        self.assertEqual(result["ply"]["source"], "geometry_roi")
        self.assertEqual(result["ply"]["path"], str(debug_path))
        self.assertFalse(result["foreground_available"])
        self.assertFalse(result["final_result_available"])
        self.assertEqual(
            result["final_result_reason"],
            "foreground_segmentation_unavailable",
        )
        self.assertFalse(final_path_exists)
        self.assertTrue(debug_path_exists)
        self.assertEqual(persisted_session["merged_ply"], "")
        self.assertEqual(persisted_session["debug_ply"], str(debug_path))
        self.assertEqual(persisted_session["pointcloud_source"], "geometry_roi")
        self.assertFalse(persisted_session["foreground_available"])
        self.assertFalse(persisted_session["final_result_available"])
        self.assertEqual(result["measurement"]["state"], "unavailable")
        self.assertEqual(
            result["measurement"]["unavailable_reason"],
            "foreground_segmentation_unavailable",
        )
        self.assertIsNone(result["measurement"]["size_mm"])
        self.assertEqual(persisted, result["measurement"])
        self.assertTrue(persisted["processing"]["npu"]["fallback_used"])
        self.assertEqual(persisted["filter_mode"], "geometry_roi")
        self.assertTrue(persisted["measurement_quality"]["registration"]["available"])
        self.assertTrue(persisted["measurement_quality"]["angle_sign_validation"]["available"])
        self.assertTrue(persisted["measurement_quality"]["background_filter"]["base_plane_removed"])
        self.assertEqual(persisted["roi"]["effective_radius_mm"], 122.0)

    def test_production_required_npu_failure_creates_no_final_or_debug_ply(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            for angle in SCAN_ANGLES:
                suffix = f"{int(angle):03d}"
                Image.new("RGB", (2, 2), color="black").save(session_dir / f"rgb_{suffix}.png")
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                npu_mode="required",
                npu_model_path=root / "missing-model.rknn",
                npu_runtime_path=root / "missing-runtime",
            )

            with self.assertRaisesRegex(RuntimeError, "model unavailable"):
                service._merge_session(session_dir, session_dir / "merged_turntable.ply")

            self.assertFalse((session_dir / "merged_turntable.ply").exists())
            self.assertFalse(
                (session_dir / "intermediate" / "merged_turntable_geometry_debug.ply").exists()
            )

    def test_production_merge_accepts_expected_unavailable_summary_without_claiming_ply(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            for angle in SCAN_ANGLES:
                suffix = f"{int(angle):03d}"
                (session_dir / f"rgb_{suffix}.png").write_bytes(b"rgb")
                (session_dir / f"depth_raw_{suffix}.tiff").write_bytes(b"depth")
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            def unavailable_merge(command: list[str], **_kwargs: object) -> SimpleNamespace:
                summary_path = Path(command[command.index("--summary-json") + 1])
                output_path = Path(command[command.index("--output") + 1])
                summary_path.write_text(
                    json.dumps(
                        {
                            "schema_version": 1,
                            "method": "open3d-aabb",
                            "units": "mm",
                            "state": "unavailable",
                            "unavailable_reason": "foreground_segmentation_unavailable",
                            "output_ply": str(output_path),
                        }
                    ),
                    encoding="utf-8",
                )
                return SimpleNamespace(
                    returncode=1,
                    stdout="measurement unavailable: foreground_segmentation_unavailable",
                )

            with mock.patch("capture_session.subprocess.run", side_effect=unavailable_merge):
                result = service._merge_session(session_dir, session_dir / "merged_turntable.ply")

        self.assertTrue(result["ok"])
        self.assertFalse(result["ply"]["available"])
        self.assertEqual(result["output"], "")
        self.assertEqual(result["measurement"]["state"], "unavailable")
        self.assertIsNone(result["measurement"]["length_mm"])

    def test_merge_current_quarantines_geometry_only_output_and_invalidates_measurement(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "sessions" / "session-a"
            session_dir.mkdir(parents=True)
            write_merge_session(session_dir)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            def fake_merge(_session_dir: Path, output_path: Path) -> dict[str, object]:
                output_path.write_text("session-owned", encoding="ascii")
                return {
                    "ok": True,
                    "output": str(output_path),
                    "processing": {
                        "roi_source": "geometry_roi",
                        "pointcloud": {"available": True, "source": "geometry_roi", "reason": ""},
                        "segmentation": {
                            "available": False,
                            "reason": "foreground_segmentation_unavailable",
                        },
                        "npu": {"mode": "auto", "success": False, "fallback_used": True},
                    },
                    "measurement": ready_measurement_payload(output_path, warp_mm=None),
                }

            service.merge_func = fake_merge
            service.current_session_dir = session_dir
            result = service.merge_current_session()

            owned = session_dir / "merged_turntable.ply"
            debug = session_dir / "intermediate" / "merged_turntable_geometry_debug.ply"
            latest = root / "merged_turntable.ply"
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            measurement = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))
            debug_payload = debug.read_text(encoding="ascii")

        self.assertTrue(result["ok"])
        self.assertFalse(owned.exists())
        self.assertFalse(latest.exists())
        self.assertEqual(session["merged_ply"], "")
        self.assertEqual(session["debug_ply"], str(debug))
        self.assertEqual(session["processing"]["roi_source"], "geometry_roi")
        self.assertFalse(session["npu"]["success"])
        self.assertEqual(session["pointcloud_source"], "geometry_roi")
        self.assertFalse(session["foreground_available"])
        self.assertFalse(session["final_result_available"])
        self.assertEqual(measurement, session["measurement"])
        self.assertEqual(measurement["state"], "unavailable")
        self.assertIsNone(measurement["length_mm"])
        self.assertIsNone(measurement["width_mm"])
        self.assertIsNone(measurement["height_mm"])
        self.assertIsNone(measurement["warp_mm"])
        self.assertEqual(debug_payload, "session-owned")

    def test_merge_current_rejects_foreground_claim_without_npu_mask_source(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root / "sessions" / "contradictory-foreground"
            session_dir.mkdir(parents=True)
            write_merge_session(session_dir)

            def contradictory_merge(_session_dir: Path, output_path: Path) -> dict[str, object]:
                output_path.write_text("geometry", encoding="ascii")
                return {
                    "ok": True,
                    "foreground_available": True,
                    "pointcloud_source": "geometry_roi",
                    "measurement": ready_measurement_payload(output_path),
                }

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=contradictory_merge,
            )
            service.current_session_dir = session_dir

            result = service.merge_current_session()
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))

            self.assertTrue(result["ok"])
            self.assertFalse(session["foreground_available"])
            self.assertFalse(session["final_result_available"])
            self.assertEqual(session["merged_ply"], "")
            self.assertTrue(Path(session["debug_ply"]).is_file())
            self.assertIsNone(session["measurement"]["size_mm"])

    def test_merge_current_accepts_validated_geometry_foreground_when_explicitly_enabled(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root / "sessions" / "geometry-foreground"
            session_dir.mkdir(parents=True)
            write_merge_session(session_dir)

            def geometry_merge(_session_dir: Path, output_path: Path) -> dict[str, object]:
                output_path.write_text("geometry", encoding="ascii")
                measurement = ready_measurement_payload(output_path)
                measurement["measurement_available"] = True
                measurement["pointcloud_source"] = "geometry_cylinder_base_removed"
                measurement["final_result_available"] = True
                return {
                    "ok": True,
                    "foreground_available": True,
                    "final_result_available": True,
                    "final_result_reason": "",
                    "pointcloud_source": "geometry_cylinder_base_removed",
                    "measurement": measurement,
                }

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=geometry_merge,
                allow_geometry_measurement=True,
            )
            service.current_session_dir = session_dir

            result = service.merge_current_session()
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))

            self.assertTrue(result["ok"])
            self.assertTrue(session["foreground_available"])
            self.assertTrue(session["final_result_available"])
            self.assertEqual(session["pointcloud_source"], "geometry_cylinder_base_removed")
            self.assertTrue(Path(session["merged_ply"]).is_file())
            self.assertEqual(session["debug_ply"], "")
            self.assertTrue(session["measurement"]["measurement_available"])

    def test_failed_merge_does_not_reuse_stale_measurement(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "sessions" / "session-a"
            session_dir.mkdir(parents=True)
            write_merge_session(session_dir)
            stale = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            stale["measurement"] = {"size_mm": [1.0, 2.0, 3.0], "state": "ready"}
            (session_dir / "session.json").write_text(json.dumps(stale), encoding="utf-8")
            stale_measurement_path = session_dir / "measurement.json"
            stale_measurement_path.write_text(
                json.dumps({"size_mm": [1.0, 2.0, 3.0], "state": "ready"}),
                encoding="utf-8",
            )
            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FakeMotionBackend(),
                merge_func=lambda *_args: (_ for _ in ()).throw(RuntimeError("merge failed")),
            )
            service.current_session_dir = session_dir

            result = service.merge_current_session()
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            stale_measurement_exists = stale_measurement_path.exists()

        self.assertFalse(result["ok"])
        self.assertNotIn("measurement", session)
        self.assertFalse(stale_measurement_exists)

    def test_production_merge_revalidates_recorded_pose_and_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir, height_mm=374.0)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            with mock.patch("capture_session.subprocess.run") as run:
                with self.assertRaisesRegex(ValueError, "pose height"):
                    service._merge_session(session_dir, root / "merged.ply")

            run.assert_not_called()

    def test_capture_manifest_records_sync_pose_stationary_and_roi_evidence(self) -> None:
        class FixedPoseBackend(FakeMotionBackend):
            def snapshot(self) -> dict[str, object]:
                snapshot = super().snapshot()
                motion = snapshot["motion"]
                motion["height"]["actual"] = 375.0
                motion["height"]["target"] = 375.0
                motion["tilt"]["actual"] = 65.0
                motion["tilt"]["target"] = 65.0
                return snapshot

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            calibration_path = write_turntable_roi(root / "turntable_roi.json")

            def fake_capture(**kwargs: object) -> dict[str, object]:
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                return {
                    "points": 10,
                    "source": "formal_synchronized",
                    "synchronized": True,
                    "rgb_hardware_timestamp_us": 1_000_000,
                    "depth_hardware_timestamp_us": 1_005_000,
                    "rgb_frame_index": 10,
                    "depth_frame_index": 20,
                    "sync_delta_ms": 5.0,
                    "max_sync_delta_ms": 40.0,
                    "registration": "depth_to_color_openni",
                    "roi_depth_valid_pixels": 70,
                    "roi_depth_total_pixels": 100,
                    "roi_depth_valid_ratio": 0.70,
                }

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=FixedPoseBackend(),
                capture_func=fake_capture,
                merge_func=lambda _session, _output: {"ok": True},
                sleep_func=lambda _seconds: None,
                calibration_path=calibration_path,
            )

            result = service.scan_four_angles()

            self.assertTrue(result["ok"])
            manifest_path = Path(result["session_dir"]) / "manifest.jsonl"
            rows = [json.loads(line) for line in manifest_path.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(len(rows), 4)
            for row in rows:
                self.assertEqual(row["source"], "formal_synchronized")
                self.assertEqual(row["sync_delta_ms"], 5.0)
                self.assertEqual(row["registration"], "depth_to_color_openni")
                self.assertTrue(row["stationary"])
                self.assertTrue(row["pose_matched"])
                self.assertEqual(row["roi_depth_valid_ratio"], 0.70)
                self.assertEqual(row["sample_type"], "object")
                self.assertTrue(Path(row["image_path"]).is_file())
                self.assertTrue(Path(row["depth_path"]).is_file())

    def test_scan4_soft_zeros_turntable_captures_four_angles_and_moves_three_times(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = FakeMotionBackend()
            captured_angles: list[float] = []

            def fake_capture(*, angle_deg: float, rgb_path: Path, depth_path: Path, depth_raw_path: Path, ply_path: Path) -> dict[str, object]:
                captured_angles.append(angle_deg)
                for path in (rgb_path, depth_path, depth_raw_path, ply_path):
                    path.write_text(f"{angle_deg:g}", encoding="utf-8")
                return {"points": 5}

            merged: list[Path] = []

            def fake_merge(session_dir: Path, output_path: Path) -> dict[str, object]:
                merged.append(session_dir)
                output_path.write_text("merged", encoding="utf-8")
                return {"ok": True, "output": str(output_path)}

            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=fake_merge,
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertTrue(result["ok"])
            self.assertEqual(backend.homed_axes, [("turntable",)])
            self.assertEqual(backend.relative_moves, [90.0, 90.0, 90.0])
            self.assertEqual(captured_angles, [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(len(merged), 1)

            session_path = Path(result["session_dir"])
            session = json.loads((session_path / "session.json").read_text(encoding="utf-8"))
            measurement = json.loads((session_path / "measurement.json").read_text(encoding="utf-8"))
            self.assertEqual([capture["angle_deg"] for capture in session["captures"]], [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(session["motion_limits"]["height_mm"], [0.0, 399.0])
            self.assertEqual(session["motion_limits"]["turntable_scan_angles_deg"], [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(measurement, session["measurement"])
            self.assertEqual(measurement["state"], "unavailable")
            self.assertEqual(measurement["unavailable_reason"], "foreground_provenance_unavailable")
            self.assertFalse(session["final_result_available"])
            self.assertEqual(session["merged_ply"], "")
            self.assertTrue(Path(session["debug_ply"]).is_file())

    def test_scan4_rejects_reentry_while_busy(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = FakeMotionBackend()
            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=lambda **_kwargs: {"points": 0},
                sleep_func=lambda _seconds: None,
            )

            service._busy = True

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("already running", result["error"])
            self.assertEqual(backend.homed_axes, [])

    def test_scan4_session_initialization_failure_releases_busy(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=FakeMotionBackend(),
                sleep_func=lambda _seconds: None,
            )
            service._new_session_dir = mock.Mock(side_effect=OSError("disk full"))

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("disk full", result["error"])
            self.assertFalse(service._busy)
            self.assertFalse(service.status()["busy"])
            self.assertEqual(service.status()["state"], "error")

    def test_scan4_uses_direct_software_zero_when_backend_has_targets(self) -> None:
        class Targets:
            turntable_deg = 123.0

        class BackendWithTargets(FakeMotionBackend):
            def __init__(self) -> None:
                super().__init__()
                self.targets = Targets()

        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = BackendWithTargets()

            def fake_capture(*, angle_deg: float, rgb_path: Path, depth_path: Path, depth_raw_path: Path, ply_path: Path) -> dict[str, object]:
                for path in (rgb_path, depth_path, depth_raw_path, ply_path):
                    path.write_text(f"{angle_deg:g}", encoding="utf-8")
                return {"points": 5}

            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertTrue(result["ok"])
            self.assertEqual(backend.targets.turntable_deg, 0.0)
            self.assertEqual(backend.homed_axes, [])

    def test_scan4_uses_rt_linkage_capture_tokens_when_backend_supports_them(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = FakeRtLinkageBackend()
            captured_angles: list[float] = []

            def fake_capture(*, angle_deg: float, rgb_path: Path, depth_path: Path, depth_raw_path: Path, ply_path: Path) -> dict[str, object]:
                captured_angles.append(angle_deg)
                for path in (rgb_path, depth_path, depth_raw_path, ply_path):
                    path.write_text(f"{angle_deg:g}", encoding="utf-8")
                return {"points": 7}

            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertFalse(result["final_result_available"])
            self.assertEqual(backend.start_calls, 1)
            self.assertEqual(backend.relative_moves, [])
            self.assertEqual(backend.homed_axes, [])
            self.assertEqual(captured_angles, [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(backend.done_tokens, [1, 2, 3, 4])
            self.assertGreaterEqual(backend.linkage_status_calls, 1)

            session_path = Path(result["session_dir"])
            session = json.loads((session_path / "session.json").read_text(encoding="utf-8"))
            measurement = json.loads((session_path / "measurement.json").read_text(encoding="utf-8"))
            self.assertEqual(session["motion_mode"], "rt-linkage")
            self.assertEqual(measurement, session["measurement"])
            self.assertEqual(measurement["state"], "unavailable")
            self.assertEqual(
                [capture["linkage"]["capture_ready_seq"] for capture in session["captures"]],
                [1, 2, 3, 4],
            )

    def test_rt_linkage_does_not_ack_when_capture_checkpoint_persistence_fails(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            backend = FakeRtLinkageBackend()

            def fake_capture(**kwargs: object) -> dict[str, object]:
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                return {"points": 1}

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda _session, _output: {"ok": True},
                sleep_func=lambda _seconds: None,
            )
            real_write_session = service._write_session

            def fail_capture_checkpoint(session_dir: Path, session: dict[str, object]) -> None:
                if len(session.get("captures", [])) == 1:
                    raise OSError("injected checkpoint write failure")
                real_write_session(session_dir, session)

            service._write_session = fail_capture_checkpoint  # type: ignore[method-assign]

            result = service.scan_four_angles()

        self.assertFalse(result["ok"])
        self.assertIn("injected checkpoint write failure", result["error"])
        self.assertEqual(backend.done_tokens, [])
        self.assertEqual(backend.abort_calls, 1)

    def test_fourth_capture_checkpoint_is_persisted_before_ack_can_reach_rt_done(self) -> None:
        class InspectingDoneBackend(FakeRtLinkageBackend):
            def __init__(self, root: Path) -> None:
                super().__init__()
                self.root = root
                self.capture_counts_at_ack: list[int] = []
                self.checkpoints_at_ack: list[dict[str, object]] = []

            def mark_linkage_capture_done(self, capture_ready_seq: int) -> dict[str, object]:
                session_dirs = list((self.root / "sessions").iterdir())
                self.assert_single_session(session_dirs)
                persisted = json.loads((session_dirs[0] / "session.json").read_text(encoding="utf-8"))
                self.capture_counts_at_ack.append(len(persisted["captures"]))
                self.checkpoints_at_ack.append(persisted["linkage_checkpoint"])
                return super().mark_linkage_capture_done(capture_ready_seq)

            @staticmethod
            def assert_single_session(session_dirs: list[Path]) -> None:
                if len(session_dirs) != 1:
                    raise AssertionError(f"expected one session, got {len(session_dirs)}")

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            backend = InspectingDoneBackend(root)

            def fake_capture(**kwargs: object) -> dict[str, object]:
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                return {"points": 1}

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda _session, _output: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

        self.assertFalse(result["ok"])
        self.assertFalse(result["final_result_available"])
        self.assertEqual(backend.capture_counts_at_ack, [1, 2, 3, 4])
        self.assertEqual(
            [checkpoint["capture_done_seq"] for checkpoint in backend.checkpoints_at_ack],
            [0, 1, 2, 3],
        )
        self.assertEqual(backend.checkpoints_at_ack[-1]["state"], "capture_persisted")

    def test_scan4_prepares_calibrated_pose_before_starting_rt_linkage(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            backend = PreparingRtLinkageBackend()
            calibration_path = write_turntable_roi(root / "turntable_roi.json")

            def fake_capture(**kwargs: object) -> dict[str, object]:
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                return {"points": 1}

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda _session, _output: {"ok": True},
                sleep_func=lambda _seconds: None,
                calibration_path=calibration_path,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertFalse(result["final_result_available"])
            self.assertEqual(backend.call_order[:2], ["prepare", "start"])
            self.assertEqual(
                backend.prepare_calls,
                [{
                    "height_mm": 375.0,
                    "pan_deg": 0.0,
                    "tilt_deg": 65.0,
                    "height_tolerance_mm": 0.5,
                    "pan_tolerance_deg": 0.5,
                    "tilt_tolerance_deg": 0.5,
                }],
            )
            session = json.loads(
                (Path(result["session_dir"]) / "session.json").read_text(encoding="utf-8")
            )
            self.assertIn("calibration_snapshot", session)
            self.assertEqual(session["calibration_snapshot"], turntable_roi_payload())

    def test_rt_capture_lease_timeout_is_configurable_and_used_for_every_wait(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            backend = FakeRtLinkageBackend()

            def fake_capture(**kwargs: object) -> dict[str, object]:
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                return {"points": 1}

            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
                linkage_capture_timeout_s=83.0,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertFalse(result["final_result_available"])
            self.assertEqual(backend.wait_timeouts, [83.0, 83.0, 83.0, 83.0])

    def test_scan4_waits_for_rt_done_before_merge(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            backend = FakeRtLinkageBackend()
            backend.final_statuses = [
                {
                    "available": True,
                    "task_type": 1,
                    "task_state": 6,
                    "capture_index": 3,
                    "capture_ready_seq": 4,
                    "capture_done_seq": 3,
                },
                {
                    "available": True,
                    "task_type": 1,
                    "task_state": 7,
                    "capture_index": 3,
                    "capture_ready_seq": 4,
                    "capture_done_seq": 4,
                },
                {
                    "available": True,
                    "task_type": 0,
                    "task_state": 8,
                    "capture_index": 4,
                    "capture_ready_seq": 4,
                    "capture_done_seq": 4,
                },
            ]
            merge_status_calls: list[int] = []

            def fake_capture(**kwargs: object) -> dict[str, object]:
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                return {"points": 1}

            def fake_merge(session_dir: Path, output_path: Path) -> dict[str, object]:
                merge_status_calls.append(backend.linkage_status_calls)
                output_path.write_text("ply", encoding="ascii")
                return {
                    "ok": True,
                    "measurement": ready_measurement_payload(
                        output_path,
                        size_mm_xyz=(100.0, 50.0, 25.0),
                        warp_mm=None,
                    ),
                    "processing": trusted_npu_processing(),
                }

            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=fake_merge,
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertTrue(result["ok"])
            self.assertEqual(merge_status_calls, [3])
            session = json.loads((Path(result["session_dir"]) / "session.json").read_text(encoding="utf-8"))
            measurement = json.loads((Path(result["session_dir"]) / "measurement.json").read_text(encoding="utf-8"))
            self.assertEqual(session["measurement"]["size_mm"], [100.0, 50.0, 25.0])
            self.assertEqual(measurement, session["measurement"])

    def test_scan4_rejects_fault_or_aborted_final_state_without_merging(self) -> None:
        for terminal_state in (9, 10):
            with self.subTest(terminal_state=terminal_state), tempfile.TemporaryDirectory() as tmp:
                backend = FakeRtLinkageBackend()
                backend.final_statuses = [
                    {
                        "available": True,
                        "task_type": 1 if terminal_state == 9 else 0,
                        "task_state": terminal_state,
                        "capture_index": 3,
                        "capture_ready_seq": 4,
                        "capture_done_seq": 4,
                    }
                ]
                merge_calls: list[Path] = []

                def fake_capture(**kwargs: object) -> dict[str, object]:
                    for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                        Path(kwargs[name]).write_text("capture", encoding="utf-8")
                    return {"points": 1}

                service = FourAngleCaptureService(
                    xtion_dir=Path(tmp),
                    motion_backend=backend,
                    capture_func=fake_capture,
                    merge_func=lambda session_dir, output_path: merge_calls.append(session_dir) or {"ok": True},
                    sleep_func=lambda _seconds: None,
                )

                result = service.scan_four_angles()

                self.assertFalse(result["ok"])
                self.assertEqual(merge_calls, [])

    def test_scan4_rejects_skipped_sequence_before_capture(self) -> None:
        class QueuedBackend(FakeRtLinkageBackend):
            def wait_linkage_capture_ready(self, last_seq: int, timeout_s: float = 30.0) -> dict[str, object]:
                self.wait_timeouts.append(float(timeout_s))
                return self.ready_tokens.pop(0)

        with tempfile.TemporaryDirectory() as tmp:
            backend = QueuedBackend()
            backend.ready_tokens[0]["capture_ready_seq"] = 2
            capture_calls: list[float] = []
            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=backend,
                capture_func=lambda **kwargs: capture_calls.append(float(kwargs["angle_deg"])) or {"points": 1},
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("sequence", result["error"])
            self.assertEqual(capture_calls, [])

    def test_scan4_rejects_index_zero_for_second_token(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            backend = FakeRtLinkageBackend()
            backend.ready_tokens[1]["capture_index"] = 0
            capture_calls: list[float] = []

            def fake_capture(**kwargs: object) -> dict[str, object]:
                capture_calls.append(float(kwargs["angle_deg"]))
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                return {"points": 1}

            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("capture_index", result["error"])
            self.assertEqual(capture_calls, [0.0])

    def test_scan4_rejects_wrong_angle_and_does_not_overwrite_existing_capture(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            backend = FakeRtLinkageBackend()
            backend.ready_tokens[1]["angle_deg"] = 180.0
            capture_calls: list[float] = []

            def fake_capture(**kwargs: object) -> dict[str, object]:
                capture_calls.append(float(kwargs["angle_deg"]))
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                if capture_calls == [0.0]:
                    Path(kwargs["ply_path"]).with_name("capture_090.ply").write_text("reserved", encoding="utf-8")
                return {"points": 1}

            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("angle", result["error"])
            self.assertEqual(capture_calls, [0.0])
            self.assertEqual((Path(result["session_dir"]) / "capture_090.ply").read_text(encoding="utf-8"), "reserved")

    def test_scan4_rejects_existing_output_file_before_capture(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            backend = FakeRtLinkageBackend()
            capture_calls: list[float] = []

            def fake_capture(**kwargs: object) -> dict[str, object]:
                capture_calls.append(float(kwargs["angle_deg"]))
                for name in ("rgb_path", "depth_path", "depth_raw_path", "ply_path"):
                    Path(kwargs[name]).write_text("capture", encoding="utf-8")
                if capture_calls == [0.0]:
                    Path(kwargs["ply_path"]).with_name("capture_090.ply").write_text("reserved", encoding="utf-8")
                return {"points": 1}

            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("already exists", result["error"])
            self.assertEqual(capture_calls, [0.0])
            self.assertEqual((Path(result["session_dir"]) / "capture_090.ply").read_text(encoding="utf-8"), "reserved")

    def test_scan4_aborts_rt_linkage_when_capture_done_fails(self) -> None:
        class FailingDoneBackend(FakeRtLinkageBackend):
            def mark_linkage_capture_done(self, capture_ready_seq: int) -> dict[str, object]:
                super().mark_linkage_capture_done(capture_ready_seq)
                return {"ok": False, "error": "capture_done rejected"}

        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = FailingDoneBackend()

            def fake_capture(*, angle_deg: float, rgb_path: Path, depth_path: Path, depth_raw_path: Path, ply_path: Path) -> dict[str, object]:
                for path in (rgb_path, depth_path, depth_raw_path, ply_path):
                    path.write_text(f"{angle_deg:g}", encoding="utf-8")
                return {"points": 7}

            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertEqual(backend.abort_calls, 1)
            session = json.loads((Path(result["session_dir"]) / "session.json").read_text(encoding="utf-8"))
            self.assertEqual(session["linkage_abort"]["ok"], True)

    def test_scan4_capture_ready_timeout_includes_linkage_context(self) -> None:
        class TimeoutReadyBackend(FakeRtLinkageBackend):
            def wait_linkage_capture_ready(self, last_seq: int, timeout_s: float = 30.0) -> dict[str, object]:
                return {
                    "ok": False,
                    "error": "RT linkage capture_ready timeout",
                    "last_seq": last_seq,
                    "linkage": {
                        "task_state": 5,
                        "capture_ready_seq": 11,
                        "capture_done_seq": 10,
                        "capture_index": 1,
                        "target_turntable_mdeg": 90000,
                    },
                }

        with tempfile.TemporaryDirectory() as tmp:
            service = FourAngleCaptureService(
                xtion_dir=Path(tmp),
                motion_backend=TimeoutReadyBackend(),
                capture_func=lambda **_kwargs: {"points": 0},
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("ready_seq=11", result["error"])
            self.assertIn("done_seq=10", result["error"])
            self.assertIn("task_state=5", result["error"])
            self.assertIn("capture_index=1", result["error"])
            self.assertIn("angle_deg=90.0", result["error"])


if __name__ == "__main__":
    unittest.main()
