from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from capture_session import FourAngleCaptureService, SCAN_ANGLES


def write_turntable_roi(path: Path) -> Path:
    path.write_text(
        json.dumps(
            {
                "schema": "turntable_roi",
                "version": 1,
                "units": "mm",
                "axis": {"point_mm": [10.0, 20.0, 30.0], "direction": [0.0, 1.0, 0.0]},
                "pose": {"height_mm": 375.0, "pan_deg": 0.0, "tilt_deg": 65.0},
                "roi": {
                    "diameter_mm": 250.0,
                    "radius_mm": 125.0,
                    "edge_margin_mm": 3.0,
                    "min_height_mm": 2.0,
                    "max_height_mm": 400.0,
                },
                "pose_tolerance": {"height_mm": 0.5, "pan_deg": 0.5, "tilt_deg": 0.5},
            }
        ),
        encoding="utf-8",
    )
    return path


def fixed_pose_snapshot(*, height_mm: float = 375.0) -> dict[str, object]:
    return {
        "motion": {
            "turntable": {"actual": 0.0, "moving": False, "fault": False},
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
                "motion_after": fixed_pose_snapshot(height_mm=height_mm),
            }
        )
    (path / "session.json").write_text(
        json.dumps({"session_id": path.name, "captures": captures}),
        encoding="utf-8",
    )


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

    def test_production_merge_fails_closed_when_turntable_roi_is_missing(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            service = FourAngleCaptureService(xtion_dir=Path(tmp), motion_backend=FakeMotionBackend())

            with mock.patch("capture_session.subprocess.run") as run:
                with self.assertRaisesRegex(ValueError, "turntable_roi"):
                    service._merge_session(Path(tmp) / "session", Path(tmp) / "merged.ply")

            run.assert_not_called()

    def test_production_merge_uses_strict_calibration_instead_of_disabling_roi(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            calibration_path = write_turntable_roi(root / "turntable_roi.json")
            session_dir = root / "session"
            session_dir.mkdir()
            write_merge_session(session_dir)
            service = FourAngleCaptureService(xtion_dir=root, motion_backend=FakeMotionBackend())

            completed = SimpleNamespace(returncode=0, stdout="ok")
            with mock.patch("capture_session.subprocess.run", return_value=completed) as run:
                result = service._merge_session(session_dir, root / "merged.ply")

            command = run.call_args.args[0]
            self.assertTrue(result["ok"])
            self.assertIn("--turntable-roi", command)
            self.assertIn(str(calibration_path), command)
            self.assertNotIn("--radius-mm", command)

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
            self.assertEqual([capture["angle_deg"] for capture in session["captures"]], [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(session["motion_limits"]["height_mm"], [0.0, 399.0])
            self.assertEqual(session["motion_limits"]["turntable_scan_angles_deg"], [0.0, 90.0, 180.0, 270.0])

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

            self.assertTrue(result["ok"])
            self.assertEqual(backend.start_calls, 1)
            self.assertEqual(backend.relative_moves, [])
            self.assertEqual(backend.homed_axes, [])
            self.assertEqual(captured_angles, [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(backend.done_tokens, [1, 2, 3, 4])
            self.assertGreaterEqual(backend.linkage_status_calls, 1)

            session_path = Path(result["session_dir"])
            session = json.loads((session_path / "session.json").read_text(encoding="utf-8"))
            self.assertEqual(session["motion_mode"], "rt-linkage")
            self.assertEqual(
                [capture["linkage"]["capture_ready_seq"] for capture in session["captures"]],
                [1, 2, 3, 4],
            )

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

            self.assertTrue(result["ok"])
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

            self.assertTrue(result["ok"])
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
                return {"ok": True}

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
