from __future__ import annotations

import errno
import json
import os
import sys
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import mock


REPO_ROOT = Path(__file__).resolve().parents[2]
ROOT = REPO_ROOT / "sdk_overlay" / "rtos"
DASHBOARD_ROOT = REPO_ROOT / "linux_dashboard"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

try:
    from linux_vision.dashboard import dashboard_server
except ModuleNotFoundError:
    if str(DASHBOARD_ROOT) not in sys.path:
        sys.path.insert(0, str(DASHBOARD_ROOT))
    import dashboard_server


class FakeMotionBackend:
    name = "fake"

    def __init__(self) -> None:
        self.applied: list[dict[str, object]] = []
        self.height_relative_moves: list[float] = []
        self.turntable_relative_moves: list[float] = []
        self.homed_axes: list[tuple[str, ...]] = []

    def snapshot(self) -> dict[str, object]:
        return {
            "rtthread": {
                "amp": "fake-live",
                "shared_memory": "0x07800000 / 4 MiB",
                "stepper_abi": "live",
                "gimbal_abi": "live",
            },
            "motion": {
                "turntable": {"target": 45.0, "actual": 90.0, "error": 45.0, "unit": "deg", "enabled": True, "moving": False, "fault": False},
                "height": {"target": 120.0, "actual": 215.0, "error": 95.0, "unit": "mm", "enabled": True, "moving": False, "fault": False},
                "pan": {"target": 0.0, "actual": 45.0, "error": 45.0, "unit": "deg", "enabled": True, "moving": False, "fault": False},
                "tilt": {"target": 0.0, "actual": -15.0, "error": -15.0, "unit": "deg", "enabled": True, "moving": False, "fault": False},
            },
        }

    def apply_control(self, control: dict[str, object]) -> dict[str, object]:
        self.applied.append(control)
        return {"ok": True, "backend": self.name, "control": control}

    def move_height_relative(self, delta_mm: float) -> dict[str, object]:
        self.height_relative_moves.append(delta_mm)
        return {"ok": True, "backend": self.name, "delta_mm": delta_mm}

    def move_turntable_relative(self, delta_deg: float) -> dict[str, object]:
        self.turntable_relative_moves.append(delta_deg)
        return {"ok": True, "backend": self.name, "delta_deg": delta_deg}

    def home_axes(self, axes: tuple[str, ...]) -> dict[str, object]:
        self.homed_axes.append(axes)
        return {"ok": True, "backend": self.name, "results": {axis: {"ok": True} for axis in axes}}

    def msh_exec(self, command: str, timeout_ms: int = 5000) -> dict[str, object]:
        return {
            "ok": True,
            "backend": self.name,
            "command": command,
            "status": "done",
            "result": 0,
            "output": f"ran: {command}\n",
            "truncated": False,
            "duration_ms": 12,
            "timeout_ms": timeout_ms,
        }

    def msh_console_log(self) -> dict[str, object]:
        return {
            "ok": True,
            "available": True,
            "output": "mks can tx: id=0x2 len=3\nmks1 linear blind move done\n",
            "write_seq": 58,
            "dropped": 0,
        }


class MotionBusyGuardTests(unittest.TestCase):
    def test_same_axis_busy_rejection_is_warning_not_error(self) -> None:
        old_backend = dashboard_server.motion_backend

        class BusyBackend(FakeMotionBackend):
            def snapshot(self) -> dict[str, object]:
                data = super().snapshot()
                data["motion"]["turntable"]["moving"] = True
                return data

        try:
            dashboard_server.motion_backend = BusyBackend()

            result = dashboard_server._reject_if_motion_axes_busy("turntable-rel-45", ("turntable",))

            self.assertIsNotNone(result)
            assert result is not None
            self.assertTrue(result["ok"])
            self.assertEqual(result["state"], "busy")
            self.assertEqual(result["busy_axes"], ["turntable"])
            self.assertIn("warnings", result)
            self.assertNotIn("errors", result)
        finally:
            dashboard_server.motion_backend = old_backend


class StepperUnavailableGuardTests(unittest.TestCase):
    def test_turntable_relative_refuses_uninitialized_axis_without_dispatch(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=0.0)
        backend._turntable_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                calls.append(("move-abs-turntable", mdeg, rpm, timeout_ms))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {
                    "actual": 0.0,
                    "moving": False,
                    "fault": False,
                    "enabled": False,
                    "zero_valid": False,
                    "node_id": 1,
                },
                "height": {"actual": 30.0, "fault": False},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }

        result = dashboard_server.RtpaMotionBackend.move_turntable_relative(backend, 45.0)

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertIn("turntable", result["results"])
        self.assertIn("unavailable", result["results"]["turntable"]["error"])


class FakeBusyLinkageMotionBackend(FakeMotionBackend):
    def __init__(self) -> None:
        super().__init__()
        self.abort_calls = 0
        self.msh_calls: list[tuple[str, int]] = []

    def linkage_status(self) -> dict[str, object]:
        return {
            "available": True,
            "busy": True,
            "task_state": "wait_capture_done",
            "task_type": "scan4",
            "capture_index": 1,
        }

    def abort_linkage(self) -> dict[str, object]:
        self.abort_calls += 1
        return {"ok": True, "backend": self.name, "linkage": {"task_state": "aborted"}}

    def msh_exec(self, command: str, timeout_ms: int = 5000) -> dict[str, object]:
        self.msh_calls.append((command, timeout_ms))
        return super().msh_exec(command, timeout_ms)


class DashboardServerMotionTest(unittest.TestCase):
    def setUp(self) -> None:
        self._old_backend = dashboard_server.motion_backend
        self._old_capture_service = dashboard_server.capture_service
        self._old_measurement_get = dashboard_server.measurement_cache.get
        self._old_stream_status = dashboard_server.read_xtion_stream_status
        self._old_rtthread_runtime = dashboard_server.read_rtthread_runtime
        self._old_camera_monitor = dashboard_server.camera_monitor
        self._old_stop_camera_stream_for_capture = dashboard_server.stop_camera_stream_for_capture
        self._old_set_camera_stream_paused_for_capture = dashboard_server.set_camera_stream_paused_for_capture
        self._old_restart_camera_stream = dashboard_server.restart_camera_stream
        self._old_event_log = list(dashboard_server.event_log)
        dashboard_server.stop_camera_stream_for_capture = lambda: None
        dashboard_server.set_camera_stream_paused_for_capture = lambda paused: None
        dashboard_server.restart_camera_stream = lambda reason, hints=None: None

        class OnlineCameraMonitor:
            def poll(self) -> dict[str, object]:
                return {
                    "state": "online",
                    "online": True,
                    "rgb_live": True,
                    "depth_live": True,
                    "reason": "stream frame counters active",
                }

        dashboard_server.camera_monitor = OnlineCameraMonitor()

    def tearDown(self) -> None:
        dashboard_server.background_action_runner.wait_idle(timeout_s=1.0)
        dashboard_server.motion_backend = self._old_backend
        dashboard_server.capture_service = self._old_capture_service
        dashboard_server.measurement_cache.get = self._old_measurement_get
        dashboard_server.read_xtion_stream_status = self._old_stream_status
        dashboard_server.read_rtthread_runtime = self._old_rtthread_runtime
        dashboard_server.camera_monitor = self._old_camera_monitor
        dashboard_server.stop_camera_stream_for_capture = self._old_stop_camera_stream_for_capture
        dashboard_server.set_camera_stream_paused_for_capture = self._old_set_camera_stream_paused_for_capture
        dashboard_server.restart_camera_stream = self._old_restart_camera_stream
        dashboard_server.event_log[:] = self._old_event_log

    def test_read_status_uses_motion_backend_snapshot(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()
        dashboard_server.measurement_cache.get = lambda force=False: {
            "points_raw": 1200,
            "points_filtered": 900,
            "size_mm": [600.0, 480.0, 220.0],
            "warp_mm": 0.42,
            "crop_rule": "circular turntable ROI, radius 50 mm",
        }
        dashboard_server.read_rtthread_runtime = lambda: {
            "available": True,
            "heartbeat": 42,
            "cpu_usage_percent": 12.3,
            "cpu_idle_percent": 87.7,
            "thread_count": 9,
            "heap_usage_percent": 18.5,
            "uptime_s": 3.2,
        }
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        dashboard_server.camera_monitor = dashboard_server.CameraStatusMonitor()

        status = dashboard_server.read_status()

        self.assertEqual(status["rtthread"]["amp"], "fake-live")
        self.assertTrue(status["rtthread"]["runtime"]["available"])
        self.assertEqual(status["rtthread"]["runtime"]["heartbeat"], 42)
        self.assertEqual(status["rtthread"]["runtime"]["cpu_usage_percent"], 12.3)
        self.assertEqual(status["rtthread"]["runtime"]["thread_count"], 9)
        self.assertTrue(status["rtthread"]["msh_console"]["available"])
        self.assertEqual(status["rtthread"]["msh_console"]["write_seq"], 58)
        self.assertIn("mks can tx", status["rtthread"]["msh_console"]["output"])
        self.assertEqual(status["motion"]["turntable"]["actual"], 90.0)
        self.assertEqual(status["motion"]["height"]["actual"], 215.0)
        self.assertEqual(status["motion"]["pan"]["actual"], 45.0)
        self.assertEqual(status["motion"]["tilt"]["actual"], -15.0)
        self.assertEqual(status["vision"]["media"]["rgb"]["url"], "/api/vision/rgb")
        self.assertEqual(status["vision"]["media"]["depth"]["url"], "/api/vision/depth")
        self.assertEqual(status["vision"]["depth_mode"], "深度画面 (Depth) 640 × 480@30fps")

    def test_read_status_preserves_motion_backend_safety_snapshot(self) -> None:
        class SafetyBackend(FakeMotionBackend):
            def snapshot(self) -> dict[str, object]:
                data = super().snapshot()
                data["safety"] = {
                    "emergency_stop": True,
                    "available": True,
                    "source": "rtpa-gimbal-axis-flags",
                }
                return data

        dashboard_server.motion_backend = SafetyBackend()
        dashboard_server.measurement_cache.get = lambda force=False: {}
        dashboard_server.read_rtthread_runtime = lambda: {"available": True, "heartbeat": 1}
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        dashboard_server.camera_monitor = dashboard_server.CameraStatusMonitor()

        status = dashboard_server.read_status()

        self.assertTrue(status["safety"]["emergency_stop"])
        self.assertTrue(status["safety"]["available"])
        self.assertEqual(status["safety"]["source"], "rtpa-gimbal-axis-flags")

    def test_repo_production_entry_imports_four_angle_capture_service(self) -> None:
        self.assertIn(str(REPO_ROOT / "linux_vision_capture"), sys.path)
        if dashboard_server.FourAngleCaptureService is None:
            self.assertIn("No module named 'numpy'", dashboard_server._capture_service_import_error)
        else:
            self.assertEqual(
                dashboard_server.FourAngleCaptureService.__module__,
                "linux_vision_capture.capture_session",
            )

    def test_production_backend_initialization_failure_is_fail_closed(self) -> None:
        with mock.patch.dict(os.environ, {"RTPA_DASHBOARD_MOCK": ""}, clear=False):
            with mock.patch.object(dashboard_server.os, "name", "posix"):
                with mock.patch.object(
                    dashboard_server,
                    "RtpaMotionBackend",
                    side_effect=RuntimeError("shared memory unavailable"),
                ):
                    backend = dashboard_server.create_motion_backend()

        self.assertNotIsInstance(backend, dashboard_server.MockMotionBackend)
        result = backend.apply_control({"height": 80.0})
        self.assertFalse(result["ok"])
        self.assertIn("硬件运动后端不可用", result["error"])

    def test_mock_backend_requires_explicit_development_mode(self) -> None:
        with mock.patch.dict(os.environ, {"RTPA_DASHBOARD_MOCK": "1"}, clear=False):
            with mock.patch.object(dashboard_server.os, "name", "posix"):
                backend = dashboard_server.create_motion_backend()

        self.assertIsInstance(backend, dashboard_server.MockMotionBackend)

    def test_aabb_measurement_does_not_fabricate_flatness_or_warp(self) -> None:
        with TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            ply = root / "merged.ply"
            script = root / "measure_aabb.py"
            ply.write_text("ply\n", encoding="utf-8")
            script.write_text("# test\n", encoding="utf-8")
            cache = dashboard_server.MeasurementCache()
            cache.ply = ply
            output = "percentile_aabb_size_mm_xyz: [100.0, 50.0, 25.0]\npoints_raw: 1000"

            with mock.patch.object(dashboard_server, "MEASURE_SCRIPT", script):
                with mock.patch.object(dashboard_server, "run_command", return_value=output):
                    result = cache.get(force=True)

        self.assertEqual(result["size_mm"], [100.0, 50.0, 25.0])
        self.assertTrue(result["size_ready"])
        self.assertIsNone(result["flatness_mm"])
        self.assertIsNone(result["warp_mm"])
        self.assertFalse(result["flatness_available"])
        self.assertFalse(result["warp_available"])
        self.assertFalse(result["ready"])

    def test_read_rtthread_runtime_uses_isolated_probe(self) -> None:
        completed = mock.Mock(
            returncode=0,
            stdout=json.dumps({
                "available": True,
                "heartbeat": 99,
                "cpu_usage_percent": 7.5,
                "thread_count": 8,
            }),
            stderr="",
        )
        with mock.patch.object(dashboard_server.subprocess, "run", return_value=completed) as run:
            runtime = dashboard_server.read_rtthread_runtime()

        self.assertIn("--rtthread-runtime-probe", run.call_args.args[0])
        self.assertTrue(runtime["available"])
        self.assertEqual(runtime["heartbeat"], 99)
        self.assertEqual(runtime["cpu_usage_percent"], 7.5)

    def test_read_status_includes_capture_status(self) -> None:
        class FakeCaptureService:
            def status(self):
                return {
                    "busy": True,
                    "state": "capturing",
                    "step": "capture",
                    "angle_deg": 90.0,
                    "session_dir": "/tmp/session",
                }

        dashboard_server.motion_backend = FakeMotionBackend()
        dashboard_server.capture_service = FakeCaptureService()
        dashboard_server.measurement_cache.get = lambda force=False: {}
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        dashboard_server.camera_monitor = dashboard_server.CameraStatusMonitor()

        status = dashboard_server.read_status()

        self.assertEqual(status["vision"]["capture"]["state"], "capturing")
        self.assertEqual(status["vision"]["capture"]["angle_deg"], 90.0)

    def test_read_system_status_returns_cached_shell_while_refresh_is_slow(self) -> None:
        old_direct = dashboard_server._read_system_status_direct
        old_cache = dict(dashboard_server.system_status_cache)
        calls: list[str] = []

        def slow_direct():
            calls.append("direct")
            dashboard_server.time.sleep(0.2)
            return {
                "cpu": {"usage_percent": 12.0, "freq_khz": {}},
                "loadavg": {"1m": 0.1, "5m": 0.2, "15m": 0.3},
                "peripherals": {
                    "gpu": {"available": True, "users": []},
                    "npu": {"available": True, "driver_load_percent": 0.0, "active": False, "users": []},
                },
            }

        dashboard_server._read_system_status_direct = slow_direct
        with dashboard_server.system_status_cache_lock:
            dashboard_server.system_status_cache.clear()
            dashboard_server.system_status_cache.update(
                {
                    "status": dashboard_server.default_system_status(),
                    "cached_at_ms": 0,
                    "refreshing": False,
                }
            )
        try:
            start = dashboard_server.monotonic_ms()
            status = dashboard_server.read_system_status()
            elapsed_ms = dashboard_server.monotonic_ms() - start
        finally:
            dashboard_server._read_system_status_direct = old_direct
            with dashboard_server.system_status_cache_lock:
                dashboard_server.system_status_cache.clear()
                dashboard_server.system_status_cache.update(old_cache)

        self.assertLess(elapsed_ms, 100)
        self.assertIn("peripherals", status)
        self.assertTrue(status.get("cached"))
        self.assertTrue(status.get("refreshing"))
        self.assertIn(calls, ([], ["direct"]))

    def test_rtpa_backend_reports_live_pan_actual_as_logical_angle(self) -> None:
        class FakeMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 11,
                    "motors": [
                        {"actual_mdeg": 0, "enabled": 1, "is_moving": 0, "last_error": 0},
                        {"actual_linear_um": 50000, "enabled": 1, "is_moving": 0, "last_error": 0},
                    ],
                }

            def gimbal_status(self) -> dict[str, object]:
                return {
                    "available": True,
                    "heartbeat": 9,
                    "axes": [
                        {"target_mdeg": -28000, "actual_mdeg": -30000, "enabled": 1, "moving": 0, "last_error": 0, "servo_id": 0},
                        {"actual_mdeg": 0, "enabled": 1, "moving": 0, "last_error": 0, "servo_id": 2},
                    ],
                }

            def linkage_status(self) -> dict[str, object]:
                return {"available": True, "busy": False}

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(pan_deg=30.0, height_mm=50.0)
        backend._motor = FakeMotor()
        backend._gimbal_serial = None
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True

        snapshot = backend._hardware_snapshot()

        self.assertEqual(snapshot["motion"]["pan"]["actual"], 30.0)
        self.assertEqual(snapshot["motion"]["pan"]["target"], 28.0)
        self.assertEqual(snapshot["motion"]["pan"]["error"], 2.0)
        self.assertTrue(snapshot["motion"]["pan"]["position_warning"])

    def test_rtpa_backend_exposes_emergency_stop_from_gimbal_axis_flags(self) -> None:
        class FakeMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 11,
                    "last_seq": 12,
                    "last_ack": 11,
                    "motors": [
                        {"actual_mdeg": 0, "enabled": 1, "is_moving": 0, "last_error": 0},
                        {"actual_linear_um": 0, "enabled": 1, "is_moving": 0, "last_error": 0},
                    ],
                }

            def gimbal_status(self) -> dict[str, object]:
                return {
                    "available": True,
                    "heartbeat": 9,
                    "axes": [
                        {"actual_mdeg": 0, "enabled": 1, "moving": 0, "last_error": 0, "flags": 4},
                        {"actual_mdeg": 0, "enabled": 1, "moving": 0, "last_error": 0, "flags": 0},
                    ],
                }

            def linkage_status(self) -> dict[str, object]:
                return {"available": True, "busy": False}

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._motor = FakeMotor()
        backend._gimbal_serial = None
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True

        snapshot = backend._hardware_snapshot()

        self.assertTrue(snapshot["safety"]["emergency_stop"])
        self.assertTrue(snapshot["motion"]["pan"]["estop"])
        self.assertEqual(snapshot["motion"]["pan"]["flags"], 4)
        self.assertTrue(snapshot["motion"]["pan"]["fault"])
        self.assertEqual(snapshot["motion"]["height"]["command_seq"], 12)
        self.assertEqual(snapshot["motion"]["height"]["command_ack"], 11)

    def _rtpa_turntable_snapshot(
        self,
        *,
        dashboard_target_deg: float,
        actual_mdeg: int,
        linkage: dict[str, object],
    ) -> dict[str, object]:
        class FakeMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 11,
                    "motors": [
                        {
                            "actual_mdeg": actual_mdeg,
                            "enabled": 1,
                            "is_moving": 0,
                            "last_result": 0,
                            "last_error": 0,
                            "mks_status": 0,
                        },
                        {"actual_linear_um": 50000, "enabled": 1, "is_moving": 0, "last_error": 0},
                    ],
                }

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=dashboard_target_deg, height_mm=50.0)
        backend._motor = FakeMotor()
        backend._gimbal_serial = None
        backend._update_stepper_heartbeat = lambda heartbeat: False
        backend._read_gimbal_status = lambda: {"available": False, "heartbeat": 0, "axes": []}
        backend._read_linkage_status = lambda: dict(linkage)
        backend._gimbal_heartbeat_live = lambda status: False
        backend._linux_gimbal_enabled = lambda: False
        backend._inflight_store = lambda: {}
        return backend._hardware_snapshot()["motion"]["turntable"]

    def test_rtpa_linkage_snapshot_uses_shared_target_for_scan_fourth_angle(self) -> None:
        turntable = self._rtpa_turntable_snapshot(
            dashboard_target_deg=180.0,
            actual_mdeg=-90000,
            linkage={
                "available": True,
                "busy": True,
                "task_type": dashboard_server.RTPA_LINKAGE_TASK_SCAN4,
                "capture_index": 3,
                "target_turntable_mdeg": 270000,
            },
        )

        self.assertEqual(turntable["target"], -90.0)
        self.assertEqual(turntable["actual"], -90.0)
        self.assertEqual(turntable["error"], 0.0)

    def test_rtpa_linkage_snapshot_uses_circular_turntable_error(self) -> None:
        turntable = self._rtpa_turntable_snapshot(
            dashboard_target_deg=0.0,
            actual_mdeg=-179000,
            linkage={
                "available": True,
                "busy": True,
                "task_type": dashboard_server.RTPA_LINKAGE_TASK_SCAN4,
                "target_turntable_mdeg": 179000,
            },
        )

        self.assertEqual(turntable["target"], 179.0)
        self.assertEqual(turntable["actual"], -179.0)
        self.assertEqual(turntable["error"], 2.0)

    def test_rtpa_completed_scan_syncs_manual_turntable_target_to_actual_ring_angle(self) -> None:
        turntable = self._rtpa_turntable_snapshot(
            dashboard_target_deg=0.0,
            actual_mdeg=-90083,
            linkage={
                "available": True,
                "busy": False,
                "task_type": 0,
                "task_state": 8,
                "capture_index": 4,
                "capture_ready_seq": 4,
                "capture_done_seq": 4,
                "fault_flags": 0,
                "target_turntable_mdeg": 270000,
            },
        )

        self.assertEqual(turntable["target"], -90.083)
        self.assertEqual(turntable["actual"], -90.083)
        self.assertEqual(turntable["error"], 0.0)

    def test_rtpa_manual_snapshot_keeps_dashboard_turntable_target(self) -> None:
        turntable = self._rtpa_turntable_snapshot(
            dashboard_target_deg=179.0,
            actual_mdeg=-179000,
            linkage={
                "available": True,
                "busy": False,
                "task_type": 0,
                "target_turntable_mdeg": 270000,
            },
        )

        self.assertEqual(turntable["target"], 179.0)
        self.assertEqual(turntable["error"], -358.0)

    def test_axis_snapshot_suppresses_position_warning_while_moving(self) -> None:
        snapshot = dashboard_server.axis_snapshot(
            274.87,
            324.87,
            "mm",
            True,
            True,
            False,
            position_tolerance=0.1,
        )

        self.assertTrue(snapshot["moving"])
        self.assertEqual(snapshot["position_tolerance"], 0.1)
        self.assertFalse(snapshot["position_warning"])

        fault_snapshot = dashboard_server.axis_snapshot(
            274.87,
            324.87,
            "mm",
            True,
            True,
            True,
            position_tolerance=0.1,
        )
        self.assertFalse(fault_snapshot["fault"])
        self.assertTrue(fault_snapshot["fault_latched"])

    def test_motion_position_tolerances_match_hardware_targets(self) -> None:
        self.assertEqual(dashboard_server.HEIGHT_POSITION_WARNING_MM, 0.1)
        self.assertEqual(dashboard_server.STEPPER_POSITION_WARNING_DEG, 0.3)
        self.assertEqual(dashboard_server.GIMBAL_POSITION_WARNING_DEG, 0.5)

    def test_scan4_action_routes_to_capture_service_and_refreshes_measurement(self) -> None:
        class FakeCaptureService:
            def __init__(self) -> None:
                self.calls = 0

            def scan_four_angles(self):
                self.calls += 1
                return {"ok": True, "session_dir": "/tmp/session", "captures": [0, 90, 180, 270]}

        service = FakeCaptureService()
        measurements: list[bool] = []
        dashboard_server.capture_service = service
        dashboard_server.measurement_cache.get = lambda force=False: measurements.append(force) or {"size_mm": [1, 2, 3]}

        result = dashboard_server.handle_action({"action": "scan-4"})

        self.assertTrue(result["ok"])
        self.assertTrue(result["background"])
        self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))
        self.assertEqual(service.calls, 1)
        self.assertEqual(measurements, [True])
        last_result = dashboard_server.background_action_runner.last_result("scan-4")
        self.assertIsNotNone(last_result)
        self.assertEqual(last_result["measurement"]["size_mm"], [1, 2, 3])

    def test_scan4_action_returns_immediately_and_runs_in_background(self) -> None:
        class SlowCaptureService:
            def __init__(self) -> None:
                self.calls = 0
                self.started = threading.Event()

            def scan_four_angles(self):
                self.calls += 1
                self.started.set()
                time.sleep(0.25)
                return {"ok": True, "session_dir": "/tmp/session", "captures": [0, 90, 180, 270]}

        service = SlowCaptureService()
        measurements: list[bool] = []
        dashboard_server.capture_service = service
        dashboard_server.measurement_cache.get = lambda force=False: measurements.append(force) or {"size_mm": [1, 2, 3]}

        start = time.monotonic()
        result = dashboard_server.handle_action({"action": "scan-4"})
        elapsed = time.monotonic() - start

        self.assertLess(elapsed, 0.15)
        self.assertTrue(result["ok"])
        self.assertTrue(result["background"])
        self.assertEqual(result["state"], "running")
        self.assertTrue(service.started.wait(0.5))
        self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))
        self.assertEqual(service.calls, 1)
        self.assertEqual(measurements, [True])

    def test_scan4_does_not_start_linkage_when_rgb_depth_frames_are_not_live(self) -> None:
        class OfflineCameraMonitor:
            def poll(self) -> dict[str, object]:
                return {
                    "state": "stale",
                    "online": True,
                    "rgb_live": False,
                    "depth_live": False,
                    "reason": "stream frame counters stopped: no devices found",
                }

        class CaptureMustNotStart:
            def __init__(self) -> None:
                self.calls = 0

            def scan_four_angles(self):
                self.calls += 1
                raise AssertionError("scan linkage must not start while camera frames are stale")

        stop_calls: list[bool] = []
        service = CaptureMustNotStart()
        dashboard_server.camera_monitor = OfflineCameraMonitor()
        dashboard_server.capture_service = service
        dashboard_server.stop_camera_stream_for_capture = lambda: stop_calls.append(True)

        result = dashboard_server.handle_action({"action": "scan-4"})

        self.assertTrue(result["ok"])
        self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))
        final = dashboard_server.background_action_runner.last_result("scan-4")
        self.assertIsNotNone(final)
        assert final is not None
        self.assertFalse(final["ok"])
        self.assertFalse(final["linkage_started"])
        self.assertIn("no devices found", final["error"])
        self.assertEqual(service.calls, 0)
        self.assertEqual(stop_calls, [])

    def test_capture_ready_timeout_reports_last_linkage_context(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.linkage_status = lambda: {
            "available": True,
            "task_state": 5,
            "capture_ready_seq": 7,
            "capture_done_seq": 7,
            "capture_index": 2,
            "target_turntable_mdeg": 180000,
        }

        result = dashboard_server.RtpaMotionBackend.wait_linkage_capture_ready(backend, 7, timeout_s=0.001)

        self.assertFalse(result["ok"])
        self.assertIn("ready_seq=7", result["error"])
        self.assertIn("done_seq=7", result["error"])
        self.assertIn("task_state=5", result["error"])
        self.assertIn("capture_index=2", result["error"])
        self.assertIn("angle_deg=180.0", result["error"])

    def test_capture_ready_ignores_previous_terminal_state_until_new_scan_is_visible(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        statuses = iter(
            [
                {
                    "available": True,
                    "task_type": 0,
                    "task_state": dashboard_server.RTPA_LINKAGE_STATE_ABORTED,
                    "capture_ready_seq": 2,
                    "capture_done_seq": 1,
                    "capture_index": 1,
                },
                {
                    "available": True,
                    "task_type": dashboard_server.RTPA_LINKAGE_TASK_SCAN4,
                    "task_state": dashboard_server.RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE,
                    "capture_ready": True,
                    "stable_flags": 1,
                    "moving_flags": 0,
                    "fault_flags": 0,
                    "block_reason": 0,
                    "capture_ready_seq": 1,
                    "capture_done_seq": 0,
                    "capture_index": 0,
                    "target_turntable_mdeg": 0,
                    "actual_turntable_mdeg": 0,
                    "actual_height_um": 375000,
                    "actual_pan_mdeg": 0,
                    "actual_tilt_mdeg": 70000,
                },
            ]
        )
        backend.linkage_status = lambda: next(statuses)

        result = dashboard_server.RtpaMotionBackend.wait_linkage_capture_ready(backend, 0, timeout_s=0.2)

        self.assertTrue(result["ok"])
        self.assertEqual(result["capture_ready_seq"], 1)

    def test_merge_ply_action_routes_to_capture_service_and_refreshes_measurement(self) -> None:
        class FakeCaptureService:
            def __init__(self) -> None:
                self.calls = 0

            def merge_current_session(self):
                self.calls += 1
                return {"ok": True, "output": "/home/cat/xtion_demo/merged_turntable.ply"}

        service = FakeCaptureService()
        measurements: list[bool] = []
        dashboard_server.capture_service = service
        dashboard_server.measurement_cache.get = lambda force=False: measurements.append(force) or {"size_mm": [4, 5, 6]}

        result = dashboard_server.handle_action({"action": "merge-ply"})

        self.assertTrue(result["ok"])
        self.assertEqual(service.calls, 1)
        self.assertEqual(measurements, [True])
        self.assertEqual(result["measurement"]["size_mm"], [4, 5, 6])

    def test_read_status_defaults_rgb_stream_to_640x480(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()
        dashboard_server.measurement_cache.get = lambda force=False: {}
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        dashboard_server.camera_monitor = dashboard_server.CameraStatusMonitor()

        status = dashboard_server.read_status()

        self.assertEqual(status["vision"]["rgb_mode"], "摄像头离线，显示 logo")
        self.assertEqual(status["vision"]["depth_mode"], "深度画面 (Depth) 640 × 480@30fps")
        self.assertFalse(status["vision"]["camera_status"]["online"])
        self.assertEqual(status["vision"]["camera_status"]["state"], "offline")
        self.assertEqual(status["vision"]["media"]["rgb_stream"]["url"], "")
        self.assertEqual(status["vision"]["media"]["depth_stream"]["url"], "")
        self.assertIn("system", status)
        self.assertIn("cpu", status["system"])
        self.assertIn("loadavg", status["system"])
        self.assertIn("peripherals", status["system"])
        self.assertIn("gpu", status["system"]["peripherals"])
        self.assertIn("npu", status["system"]["peripherals"])
        self.assertIn("driver_load_percent", status["system"]["peripherals"]["npu"])
        self.assertIn("active", status["system"]["peripherals"]["npu"])
        self.assertIn("users", status["system"]["peripherals"]["npu"])

    def test_read_status_keeps_all_event_records(self) -> None:
        class QuietCameraMonitor:
            def poll(self):
                return {"state": "offline", "raw": {}, "rgb_live": False, "depth_live": False}

        dashboard_server.motion_backend = FakeMotionBackend()
        dashboard_server.measurement_cache.get = lambda force=False: {}
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        dashboard_server.camera_monitor = QuietCameraMonitor()
        dashboard_server.event_log.clear()

        for index in range(75):
            dashboard_server.push_event(f"event-{index}")

        status = dashboard_server.read_status()

        self.assertEqual(len(dashboard_server.event_log), 75)
        self.assertEqual(len(status["events"]), 75)
        self.assertEqual(status["events"][0]["message"], "event-74")
        self.assertEqual(status["events"][-1]["message"], "event-0")

    def test_events_clear_action_empties_event_log(self) -> None:
        dashboard_server.event_log.clear()
        dashboard_server.push_event("first")
        dashboard_server.push_event("second", level="warn")

        result = dashboard_server.handle_action({"action": "events-clear"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["action"], "events-clear")
        self.assertEqual(result["events"], [])
        self.assertEqual(dashboard_server.event_log, [])

    def test_apply_control_routes_to_motion_backend(self) -> None:
        backend = FakeMotionBackend()
        dashboard_server.motion_backend = backend

        result = dashboard_server.handle_action(
            {
                "action": "apply-control",
                "control": {
                    "turntable": 120,
                    "height": 180,
                    "pan": 45,
                    "tilt": -25,
                    "realtime": True,
                },
            }
        )

        self.assertTrue(result["ok"])
        self.assertEqual(backend.applied[-1]["turntable"], 120)
        self.assertEqual(backend.applied[-1]["height"], 180)
        self.assertEqual(backend.applied[-1]["pan"], 45)
        self.assertEqual(backend.applied[-1]["tilt"], -25)

    def test_manual_motion_is_rejected_while_rt_linkage_task_is_busy(self) -> None:
        backend = FakeBusyLinkageMotionBackend()
        dashboard_server.motion_backend = backend

        result = dashboard_server.handle_action({"action": "apply-control", "control": {"height": 80}})

        self.assertFalse(result["ok"])
        self.assertEqual(result["state"], "busy")
        self.assertEqual(result["action"], "apply-control")
        self.assertIn("联动任务运行中", result["error"])
        self.assertIn("联动任务运行中", result["warning"])
        self.assertIn("linkage", result)
        self.assertEqual(backend.applied, [])

    def test_linkage_scan_start_uses_dedicated_120_second_timeout(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend._move_timeout_ms = 30000
        calls: list[int] = []

        class FakeMotor:
            def linkage_start_scan4(self, timeout_ms: int) -> None:
                calls.append(timeout_ms)

        backend._motor = FakeMotor()
        backend._read_linkage_status = lambda: {"available": True, "busy": True}

        result = dashboard_server.RtpaMotionBackend.start_linkage_scan4(backend)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [120000])

    def test_scan_capture_pose_uses_safe_axis_order_and_waits_for_each_axis(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        state = {
            "height": 325.0,
            "pan": 15.0,
            "tilt": 75.0,
        }
        calls: list[dict[str, float]] = []

        def snapshot() -> dict[str, object]:
            return {
                "motion": {
                    axis: {
                        "target": value,
                        "actual": value,
                        "moving": False,
                        "fault": False,
                    }
                    for axis, value in state.items()
                }
            }

        def apply_control(control: dict[str, float]) -> dict[str, object]:
            calls.append(dict(control))
            state.update(control)
            return {"ok": True, "results": {axis: {"ok": True} for axis in control}}

        backend.snapshot = snapshot
        backend.apply_control = apply_control

        result = dashboard_server.RtpaMotionBackend.prepare_capture_pose(
            backend,
            height_mm=375.0,
            pan_deg=0.0,
            tilt_deg=70.0,
            height_tolerance_mm=0.5,
            pan_tolerance_deg=0.5,
            tilt_tolerance_deg=0.5,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(
            calls,
            [{"tilt": 60.0}, {"pan": 0.0}, {"height": 375.0}, {"tilt": 70.0}],
        )

    def test_msh_motion_is_rejected_while_rt_linkage_task_is_busy(self) -> None:
        backend = FakeBusyLinkageMotionBackend()
        dashboard_server.motion_backend = backend
        command = "mks_move0 1000"
        token = dashboard_server.issue_msh_confirmation(command)

        result = dashboard_server.handle_msh({"command": command, "confirm_token": token})

        self.assertFalse(result["ok"])
        self.assertEqual(result["state"], "busy")
        self.assertIn("联动任务运行中", result["error"])
        self.assertIn("联动任务运行中", result["warning"])
        self.assertEqual(backend.msh_calls, [])

    def test_msh_status_and_stop_are_allowed_while_rt_linkage_task_is_busy(self) -> None:
        backend = FakeBusyLinkageMotionBackend()
        dashboard_server.motion_backend = backend

        status_result = dashboard_server.handle_msh({"command": "rtpa_linkage_status"})
        stop_command = "mks_stop"
        stop_token = dashboard_server.issue_msh_confirmation(stop_command)
        stop_result = dashboard_server.handle_msh({"command": stop_command, "confirm_token": stop_token})

        self.assertTrue(status_result["ok"])
        self.assertTrue(stop_result["ok"])
        self.assertEqual(
            backend.msh_calls,
            [("rtpa_linkage_status", 5000), ("mks_stop", 5000)],
        )

    def test_linkage_abort_is_allowed_while_rt_linkage_task_is_busy(self) -> None:
        backend = FakeBusyLinkageMotionBackend()
        dashboard_server.motion_backend = backend

        result = dashboard_server.handle_action({"action": "linkage-abort"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["action"], "linkage-abort")
        self.assertEqual(backend.abort_calls, 1)

    def test_height_step_buttons_match_requested_step_sizes(self) -> None:
        backend = FakeMotionBackend()
        dashboard_server.motion_backend = backend

        for action in (
            "height-up-25",
            "height-up-50",
            "height-up-75",
            "height-up-100",
            "height-down-25",
            "height-down-50",
            "height-down-75",
            "height-down-100",
        ):
            result = dashboard_server.handle_action({"action": action})
            self.assertTrue(result["ok"])
            self.assertTrue(result["background"])
            self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))

        self.assertEqual(backend.height_relative_moves, [25.0, 50.0, 75.0, 100.0, -25.0, -50.0, -75.0, -100.0])

    def test_height_step_action_returns_immediately_and_runs_in_background(self) -> None:
        class SlowHeightBackend(FakeMotionBackend):
            def __init__(self) -> None:
                super().__init__()
                self.started = threading.Event()

            def move_height_relative(self, delta_mm: float) -> dict[str, object]:
                self.started.set()
                time.sleep(0.25)
                return super().move_height_relative(delta_mm)

        backend = SlowHeightBackend()
        dashboard_server.motion_backend = backend

        start = time.monotonic()
        result = dashboard_server.handle_action({"action": "height-up-25"})
        elapsed = time.monotonic() - start

        self.assertLess(elapsed, 0.15)
        self.assertTrue(result["ok"])
        self.assertTrue(result["background"])
        self.assertEqual(result["state"], "running")
        self.assertTrue(backend.started.wait(0.5))
        self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))
        self.assertEqual(backend.height_relative_moves, [25.0])

    def test_height_step_rejects_duplicate_while_background_action_is_running(self) -> None:
        class SlowHeightBackend(FakeMotionBackend):
            def __init__(self) -> None:
                super().__init__()
                self.started = threading.Event()

            def move_height_relative(self, delta_mm: float) -> dict[str, object]:
                self.started.set()
                time.sleep(0.25)
                return super().move_height_relative(delta_mm)

        backend = SlowHeightBackend()
        dashboard_server.motion_backend = backend

        first = dashboard_server.handle_action({"action": "height-up-25"})
        self.assertTrue(backend.started.wait(0.5))
        second = dashboard_server.handle_action({"action": "height-up-25"})

        self.assertTrue(first["ok"])
        self.assertTrue(second["ok"])
        self.assertEqual(second["state"], "busy")
        self.assertEqual(second["busy_action"], "height-up-25")
        self.assertIn("warnings", second)
        self.assertNotIn("errors", second)
        self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))
        self.assertEqual(backend.height_relative_moves, [25.0])

    def test_height_step_rejects_when_height_axis_is_already_moving(self) -> None:
        class MovingHeightBackend(FakeMotionBackend):
            def snapshot(self) -> dict[str, object]:
                data = super().snapshot()
                data["motion"]["height"]["moving"] = True
                return data

            def move_height_relative(self, delta_mm: float) -> dict[str, object]:
                raise AssertionError("height move must not be dispatched while height axis is moving")

        dashboard_server.motion_backend = MovingHeightBackend()

        result = dashboard_server.handle_action({"action": "height-up-25"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["state"], "busy")
        self.assertIn("height", result["busy_axes"])

    def test_turntable_zero_button_uses_software_home_only(self) -> None:
        backend = FakeMotionBackend()
        dashboard_server.motion_backend = backend

        result = dashboard_server.handle_action({"action": "turntable-zero"})

        self.assertTrue(result["ok"])
        self.assertEqual(backend.homed_axes, [("turntable",)])
        self.assertEqual(backend.applied, [])
        self.assertEqual(backend.turntable_relative_moves, [])

    def test_height_home_returns_immediately_and_runs_in_background(self) -> None:
        class SlowHomeBackend(FakeMotionBackend):
            def __init__(self) -> None:
                super().__init__()
                self.started = threading.Event()

            def home_axes(self, axes: tuple[str, ...]) -> dict[str, object]:
                self.started.set()
                time.sleep(0.25)
                return super().home_axes(axes)

        backend = SlowHomeBackend()
        dashboard_server.motion_backend = backend

        start = time.monotonic()
        result = dashboard_server.handle_action({"action": "height-home"})
        elapsed = time.monotonic() - start

        self.assertLess(elapsed, 0.15)
        self.assertTrue(result["ok"])
        self.assertTrue(result["background"])
        self.assertEqual(result["state"], "running")
        self.assertTrue(backend.started.wait(0.5))
        self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))
        self.assertEqual(backend.homed_axes, [("height",)])

    def test_background_height_home_tracks_rt_collision_limit_cycle(self) -> None:
        class FakeRtpaBackend(dashboard_server.RtpaMotionBackend):
            name = "fake-rtpa"

            def __init__(self) -> None:
                self.calls: list[tuple[tuple[str, ...], int]] = []

            def home_axes(
                self,
                axes: tuple[str, ...],
                emit_events: bool = True,
            ) -> dict[str, object]:
                self.calls.append((axes, int(emit_events)))
                return {
                    "ok": True,
                    "results": {
                        "height": {
                            "ok": True,
                            "state": "pending",
                            "home_confirm": "pending",
                        }
                    },
                }

            def snapshot(self) -> dict[str, object]:
                return {
                    "motion": {
                        "height": {
                            "actual": 0.0,
                            "target": 0.0,
                            "moving": False,
                            "homing": False,
                            "fault": False,
                            "zero_valid": True,
                            "position_tolerance": 0.1,
                        }
                    }
                }

        backend = FakeRtpaBackend()
        dashboard_server.motion_backend = backend

        result = dashboard_server._run_home_axes_action("height-home", ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(backend.calls, [(("height",), 0)])
        self.assertEqual(result["results"]["height"]["state"], "completed")
        self.assertNotIn("pending_axes", result)
        self.assertGreaterEqual(dashboard_server.HEIGHT_HOME_BACKGROUND_CONFIRM_TIMEOUT_MS, 60000)

    def test_background_height_home_never_software_zeros_unconfirmed_physical_home(self) -> None:
        class RecoveringRtpaBackend(dashboard_server.RtpaMotionBackend):
            name = "recovering-rtpa"

            def __init__(self) -> None:
                self._lock = threading.RLock()
                self.zero_valid = False
                self.sync_attempts = 0

            def snapshot(self) -> dict[str, object]:
                return {
                    "motion": {
                        "height": {
                            "actual": 0.0,
                            "target": 0.0,
                            "moving": False,
                            "homing": False,
                            "fault": False,
                            "zero_valid": self.zero_valid,
                            "position_tolerance": 0.1,
                        }
                    }
                }

            def _sync_height_software_zero(self, actual, reason, timeout_ms):
                self.sync_attempts += 1
                self.zero_valid = True
                return self.snapshot()["motion"]["height"]

        backend = RecoveringRtpaBackend()
        dashboard_server.motion_backend = backend
        response = {
            "ok": True,
            "results": {
                "height": {
                    "ok": True,
                    "state": "pending",
                    "home_confirm": "pending",
                }
            },
        }

        old_timeout = dashboard_server.HEIGHT_HOME_BACKGROUND_CONFIRM_TIMEOUT_MS
        old_monotonic_ms = dashboard_server.monotonic_ms
        old_sleep = dashboard_server.time.sleep
        ticks = iter((0, 0, 0, 2, 2, 2))
        try:
            dashboard_server.HEIGHT_HOME_BACKGROUND_CONFIRM_TIMEOUT_MS = 1
            dashboard_server.monotonic_ms = lambda: next(ticks, 2)
            dashboard_server.time.sleep = lambda _seconds: None
            result = dashboard_server._wait_background_home_completion(response)
        finally:
            dashboard_server.HEIGHT_HOME_BACKGROUND_CONFIRM_TIMEOUT_MS = old_timeout
            dashboard_server.monotonic_ms = old_monotonic_ms
            dashboard_server.time.sleep = old_sleep

        self.assertFalse(result["ok"])
        self.assertEqual(backend.sync_attempts, 0)
        self.assertIn("zero_valid=0", result["results"]["height"]["error"])

    def test_background_height_home_ignores_transient_incomplete_fault_snapshot(self) -> None:
        class TransientRtpaBackend(dashboard_server.RtpaMotionBackend):
            name = "transient-rtpa"

            def __init__(self) -> None:
                self.reads = 0

            def snapshot(self) -> dict[str, object]:
                self.reads += 1
                if self.reads == 1:
                    return {"motion": {"height": {"actual": 0.0, "fault": True}}}
                return {
                    "motion": {
                        "height": {
                            "actual": 0.0,
                            "moving": False,
                            "homing": False,
                            "fault": False,
                            "zero_valid": True,
                            "position_tolerance": 0.1,
                        }
                    }
                }

        backend = TransientRtpaBackend()
        dashboard_server.motion_backend = backend
        response = {"ok": True, "results": {"height": {"ok": True, "state": "pending"}}}

        result = dashboard_server._wait_background_home_completion(response)

        self.assertTrue(result["ok"])
        self.assertEqual(result["results"]["height"]["state"], "completed")
        self.assertGreaterEqual(backend.reads, 2)

    def test_turntable_zero_without_home_axes_does_not_apply_motion_control(self) -> None:
        class BackendWithoutHome:
            name = "no-home"

            def __init__(self) -> None:
                self.applied: list[dict[str, object]] = []

            def snapshot(self) -> dict[str, object]:
                return {"motion": FakeMotionBackend().snapshot()["motion"]}

            def apply_control(self, control: dict[str, object]) -> dict[str, object]:
                self.applied.append(control)
                return {"ok": True, "backend": self.name}

        backend = BackendWithoutHome()
        dashboard_server.motion_backend = backend

        result = dashboard_server.handle_action({"action": "turntable-zero"})

        self.assertTrue(result["ok"])
        self.assertEqual(backend.applied, [])
        self.assertEqual(result["results"]["turntable"]["mode"], "software-zero")

    def test_rtpa_height_relative_uses_reported_actual_when_target_is_stale(self) -> None:
        class FakeMotor:
            def __init__(self) -> None:
                self.height_abs_um: list[int] = []

            def move_abs_linear_um(self, value: int, rpm: int, timeout_ms: int) -> None:
                self.height_abs_um.append(value)

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend._motor = FakeMotor()
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend.targets = dashboard_server.MotionTargets(height_mm=50.0)
        backend._probe_stepper_heartbeat_live = lambda: True
        backend._clear_latched_stepper_fault = lambda axis, motor, axis_state=None: None
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {
                    "actual": 0.0,
                    "target": backend.targets.height_mm,
                    "moving": False,
                    "fault": False,
                    "zero_valid": True,
                },
                "pan": {"actual": 0.0, "enabled": True, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            }
        }
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target_confirm_pending": False,
        }

        result = backend.move_height_relative(10.0)

        self.assertTrue(result["ok"])
        self.assertEqual(backend._motor.height_abs_um, [10000])
        self.assertEqual(backend.targets.height_mm, 10.0)

    def test_rtpa_apply_control_returns_pending_without_waiting_full_height_move_timeout(self) -> None:
        class FakeMotor:
            def __init__(self) -> None:
                self.height_abs_um: list[int] = []
                self.moving = False

            def move_abs_linear_um(self, value: int, rpm: int, timeout_ms: int) -> None:
                self.height_abs_um.append(value)
                self.moving = True

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend._motor = FakeMotor()
        backend._linear_speed_rpm = 500
        backend._turntable_speed_rpm = 500
        backend._move_timeout_ms = 1200
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 1000
        backend._gimbal_serial = None
        backend.targets = dashboard_server.MotionTargets(height_mm=0.0)
        backend._probe_stepper_heartbeat_live = lambda: True
        backend._clear_latched_stepper_fault = lambda axis, motor, axis_state=None: None
        backend._read_linkage_status = lambda: {"available": True, "busy": False}
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "unavailable"},
            "motion": {
                "height": {
                    "actual": 0.0,
                    "target": backend.targets.height_mm,
                    "moving": backend._motor.moving,
                    "fault": False,
                    "zero_valid": True,
                }
            },
        }

        start = time.monotonic()
        result = backend.apply_control({"height": 100.0})
        elapsed = time.monotonic() - start

        self.assertLess(elapsed, 0.8)
        self.assertTrue(result["ok"])
        self.assertEqual(backend._motor.height_abs_um, [100000])
        self.assertEqual(result["results"]["height"]["state"], "pending")

    def test_height_control_is_limited_to_399mm(self) -> None:
        self.assertEqual(dashboard_server.HEIGHT_MAX_MM, 399.0)
        self.assertEqual(dashboard_server.normalize_control_payload({"height": 450.0})["height"], 399.0)

    def test_turntable_relative_presets_return_relative_delta(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel--45"), {"turntable_relative": -45.0})
        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel-45"), {"turntable_relative": 45.0})
        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel--90"), {"turntable_relative": -90.0})
        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel-90"), {"turntable_relative": 90.0})

    def test_turntable_absolute_control_uses_signed_angle_domain(self) -> None:
        self.assertEqual(dashboard_server.normalize_control_payload({"turntable": 322.98})["turntable"], -37.02)
        self.assertEqual(dashboard_server.normalize_control_payload({"turntable": -37.02})["turntable"], -37.02)
        self.assertEqual(dashboard_server.normalize_control_payload({"turntable": 181.0})["turntable"], -179.0)

    def test_turntable_relative_buttons_use_relative_backend_method(self) -> None:
        backend = FakeMotionBackend()
        dashboard_server.motion_backend = backend

        result = dashboard_server.handle_action({"action": "turntable-rel-45"})

        self.assertTrue(result["ok"])
        self.assertEqual(backend.turntable_relative_moves, [45.0])
        self.assertEqual(backend.applied, [])

    def test_apply_control_clamps_pan_to_software_limit(self) -> None:
        backend = FakeMotionBackend()
        dashboard_server.motion_backend = backend

        high = dashboard_server.handle_action({"action": "apply-control", "control": {"pan": 240}})
        low = dashboard_server.handle_action({"action": "apply-control", "control": {"pan": -240}})

        self.assertTrue(high["ok"])
        self.assertTrue(low["ok"])
        self.assertEqual(backend.applied[0]["pan"], dashboard_server.PAN_MAX_DEG)
        self.assertEqual(backend.applied[1]["pan"], dashboard_server.PAN_MIN_DEG)

    def test_gimbal_preset_uses_relative_pan_delta_from_current_actual(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        self.assertEqual(
            dashboard_server._apply_preset_control("gimbal--5"),
            {"pan": 40.0},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("gimbal-10"),
            {"pan": 55.0},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("gimbal-0"),
            {"pan": 0.0},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("gimbal--270"),
            {"pan": dashboard_server.PAN_MIN_DEG},
        )

    def test_tilt_preset_uses_relative_tilt_delta_from_current_actual(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        self.assertEqual(
            dashboard_server._apply_preset_control("tilt--5"),
            {"tilt": -20.0},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("tilt-10"),
            {"tilt": -5.0},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("tilt-0"),
            {"tilt": 0.0},
        )

    def test_static_gimbal_controls_use_wide_test_limit(self) -> None:
        static_dir = dashboard_server.STATIC_DIR
        index_html = (static_dir / "index.html").read_text(encoding="utf-8")
        app_js = (static_dir / "app.js").read_text(encoding="utf-8")

        self.assertIn('id="pan-angle" type="range" min="-180" max="180"', index_html)
        self.assertIn('id="pan-value" type="number" min="-180" max="180"', index_html)
        self.assertIn('id="tilt-angle" type="range" min="-180" max="180"', index_html)
        self.assertIn('id="tilt-value" type="number" min="-180" max="180"', index_html)
        self.assertIn('id="turntable-angle" type="range" min="-180" max="180"', index_html)
        self.assertIn('id="turntable-value" type="number" min="-180" max="180"', index_html)
        self.assertIn('data-action="gimbal--5"', index_html)
        self.assertIn('data-action="gimbal-5"', index_html)
        self.assertNotIn('data-action="gimbal--60"', index_html)
        self.assertNotIn('data-action="gimbal-60"', index_html)
        self.assertIn('data-action="tilt--5"', index_html)
        self.assertIn('data-action="tilt-5"', index_html)
        self.assertNotIn('data-action="tilt--60"', index_html)
        self.assertNotIn('data-action="tilt-60"', index_html)
        self.assertIn("const PAN_MIN_DEG = -180;", app_js)
        self.assertIn("const PAN_MAX_DEG = 180;", app_js)
        self.assertIn("const TILT_MIN_DEG = -180;", app_js)
        self.assertIn("const TILT_MAX_DEG = 180;", app_js)
        self.assertIn("const TURNTABLE_MIN_DEG = -180;", app_js)
        self.assertIn("const TURNTABLE_MAX_DEG = 180;", app_js)

    def test_msh_executes_readonly_command_without_confirmation(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        result = dashboard_server.handle_msh({"command": "mks_status"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["command"], "mks_status")
        self.assertEqual(result["output"], "ran: mks_status\n")
        self.assertFalse(result["requires_confirmation"])

    def test_msh_rejects_dangerous_command_without_confirmation(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        result = dashboard_server.handle_msh({"command": "mks_dual_loop 200 45 30000"})

        self.assertFalse(result["ok"])
        self.assertTrue(result["requires_confirmation"])
        self.assertIn("confirm_token", result)
        self.assertIn("confirmation", result["error"])

    def test_msh_confirmed_boolean_without_server_token_does_not_execute(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        result = dashboard_server.handle_msh({"command": "mks_can_reset", "confirmed": True})

        self.assertFalse(result["ok"])
        self.assertTrue(result["requires_confirmation"])
        self.assertIn("confirm_token", result)

    def test_msh_dangerous_command_executes_with_server_confirmation_token(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()
        first = dashboard_server.handle_msh({"command": "mks_can_reset"})

        result = dashboard_server.handle_msh(
            {"command": "mks_can_reset", "confirm_token": first["confirm_token"]}
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["command"], "mks_can_reset")
        self.assertTrue(result["requires_confirmation"])

    def test_msh_probe_command_executes_without_confirmation(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        result = dashboard_server.handle_msh({"command": "mks_probe0"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["command"], "mks_probe0")
        self.assertFalse(result["requires_confirmation"])

    def test_msh_mks_version_and_raw_stall_diagnostics_are_readonly(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        for command in ("mks_version1", "mks_stallraw1"):
            with self.subTest(command=command):
                result = dashboard_server.handle_msh({"command": command})

                self.assertTrue(result["ok"])
                self.assertEqual(result["command"], command)
                self.assertFalse(result["requires_confirmation"])

    def test_msh_scan_command_executes_without_confirmation(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        result = dashboard_server.handle_msh({"command": "mks_scan500"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["command"], "mks_scan500")
        self.assertFalse(result["requires_confirmation"])

    def test_msh_gimbal_diagnostics_execute_without_confirmation(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        for command in (
            "gimbal_status",
            "gimbal_scanid 0 5",
            "gimbal_ping 0",
            "gimbal_ping 1",
            "gimbal_pins",
            "gimbal_uart_diag",
            "gimbal_estop_diag",
            "gimbal_angle 0",
            "gimbal_angle 1",
        ):
            with self.subTest(command=command):
                result = dashboard_server.handle_msh({"command": command})

                self.assertTrue(result["ok"])
                self.assertEqual(result["command"], command)
                self.assertFalse(result["requires_confirmation"])

    def test_rtpa_backend_keeps_stepper_live_when_gimbal_abi_missing(self) -> None:
        class FakeRtpaMotorError(RuntimeError):
            def __init__(self, code: int) -> None:
                super().__init__(f"fake error {code}")
                self.code = code

        class StepperOnlyMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 7,
                    "motors": [
                        {"actual_mdeg": 90000, "enabled": 1, "is_moving": 0, "last_error": 0, "can_error_count": 0},
                        {"actual_linear_um": 125000, "enabled": 1, "is_moving": 0, "last_error": 0, "can_error_count": 0},
                    ],
                }

            def gimbal_status(self) -> dict[str, object]:
                raise FakeRtpaMotorError(-errno.ENODEV)

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._motor = StepperOnlyMotor()
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True

        snapshot = backend._hardware_snapshot()

        self.assertEqual(snapshot["rtthread"]["stepper_abi"], "live")
        self.assertEqual(snapshot["rtthread"]["gimbal_abi"], "unavailable")
        self.assertEqual(snapshot["motion"]["turntable"]["actual"], 90.0)
        self.assertEqual(snapshot["motion"]["height"]["actual"], 125.0)

    def test_rtpa_backend_reports_linux_serial_gimbal_ready_when_rtthread_gimbal_stops(self) -> None:
        class StepperAndStoppedGimbalMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 9,
                    "motors": [
                        {"actual_mdeg": 0, "enabled": 1, "is_moving": 0, "last_error": 0, "can_error_count": 17},
                        {"actual_linear_um": 0, "enabled": 1, "is_moving": 0, "last_error": 0, "can_error_count": 200},
                    ],
                }

            def gimbal_status(self) -> dict[str, object]:
                return {"available": True, "heartbeat": 0, "axes": []}

        class FakeSerialGimbal:
            enabled = True
            name = "linux-serial"
            pan_id = 1
            tilt_id = 2
            error_count = 3
            last_error = 0
            tty = "/dev/ttyUSB0"

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(pan_deg=12.5, tilt_deg=-8.0)
        backend._motor = StepperAndStoppedGimbalMotor()
        backend._gimbal_serial = FakeSerialGimbal()
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True

        snapshot = backend._hardware_snapshot()

        self.assertEqual(snapshot["rtthread"]["gimbal_abi"], "linux-serial")
        self.assertTrue(snapshot["motion"]["pan"]["enabled"])
        self.assertTrue(snapshot["motion"]["tilt"]["enabled"])
        self.assertFalse(snapshot["motion"]["pan"]["fault"])
        self.assertFalse(snapshot["motion"]["tilt"]["fault"])
        self.assertEqual(snapshot["motion"]["pan"]["actual"], 12.5)
        self.assertEqual(snapshot["motion"]["tilt"]["actual"], -8.0)
        self.assertEqual(snapshot["motion"]["pan"]["backend"], "linux-serial")
        self.assertEqual(snapshot["motion"]["tilt"]["backend"], "linux-serial")
        self.assertEqual(snapshot["motion"]["pan"]["servo_id"], 1)
        self.assertEqual(snapshot["motion"]["tilt"]["servo_id"], 2)
        self.assertEqual(snapshot["motion"]["pan"]["serial_error_count"], 3)
        self.assertEqual(snapshot["motion"]["tilt"]["serial_error_count"], 3)
        self.assertEqual(snapshot["motion"]["pan"]["serial_last_error"], 0)
        self.assertEqual(snapshot["motion"]["tilt"]["serial_last_error"], 0)

    def test_rtpa_backend_only_dispatches_axes_present_in_control(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
            calls.append(("stepper", motor, units))
            return {"ok": True}

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append(("gimbal", axis, target))

        backend._dispatch_stepper = dispatch_stepper
        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 90.0, "fault": False},
                "height": {"actual": 120.0, "fault": False},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            }
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"turntable": 90.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("stepper", 0, "deg")])

    def test_linux_fsus_serial_request_checksum_matches_rtthread(self) -> None:
        frame = dashboard_server.LinuxFsusGimbalSerialBackend.build_request_frame(1, bytes([1]))

        self.assertEqual(frame, bytes([0x12, 0x4C, 0x01, 0x01, 0x01, 0x61]))

    def test_linux_fsus_gimbal_move_uses_single_turn_angle_command(self) -> None:
        backend = object.__new__(dashboard_server.LinuxFsusGimbalSerialBackend)
        backend.pan_id = 1
        backend.tilt_id = 2
        backend.tty = "/dev/ttyUSB0"
        sent: list[tuple[int, bytes]] = []

        def fake_send_no_reply(cmd: int, payload: bytes) -> None:
            sent.append((cmd, payload))

        backend.send_no_reply = fake_send_no_reply

        result = dashboard_server.LinuxFsusGimbalSerialBackend.move_abs_mdeg(
            backend,
            0,
            45000,
            velocity_dps=90,
            power_mw=1000,
            timeout_ms=30000,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(sent, [(8, bytes([1, 0xC2, 0x01, 0xE8, 0x03, 0xE8, 0x03]))])
        self.assertEqual(result["mode"], "single-turn")

    def test_linux_fsus_assigns_two_unknown_servos_to_pan_and_tilt_ids(self) -> None:
        backend = object.__new__(dashboard_server.LinuxFsusGimbalSerialBackend)
        backend.pan_id = 1
        backend.tilt_id = 2
        calls: list[tuple[str, int, int | None]] = []

        def fake_scan(start: int = 0, end: int = 253) -> list[int]:
            calls.append(("scan", start, end))
            return [7, 9]

        def fake_set_servo_id(current_id: int, new_id: int) -> dict[str, object]:
            calls.append(("set-id", current_id, new_id))
            return {"ok": True, "current_id": current_id, "new_id": new_id}

        backend.scan_ids = fake_scan
        backend.set_servo_id = fake_set_servo_id

        result = dashboard_server.LinuxFsusGimbalSerialBackend.assign_two_servo_ids(backend)

        self.assertTrue(result["ok"])
        self.assertEqual(result["assignments"], {"pan": {"from": 7, "to": 1}, "tilt": {"from": 9, "to": 2}})
        self.assertEqual(calls, [("scan", 0, 253), ("set-id", 7, 1), ("set-id", 9, 2)])

    def test_linux_fsus_assigns_ids_without_colliding_with_existing_target_id(self) -> None:
        backend = object.__new__(dashboard_server.LinuxFsusGimbalSerialBackend)
        backend.pan_id = 1
        backend.tilt_id = 2
        calls: list[tuple[str, int, int | None]] = []

        backend.scan_ids = lambda start=0, end=253: [0, 1]

        def fake_set_servo_id(current_id: int, new_id: int) -> dict[str, object]:
            calls.append(("set-id", current_id, new_id))
            return {"ok": True}

        backend.set_servo_id = fake_set_servo_id

        result = dashboard_server.LinuxFsusGimbalSerialBackend.assign_two_servo_ids(backend)

        self.assertTrue(result["ok"])
        self.assertEqual(result["assignments"], {"pan": {"from": 0, "to": 1}, "tilt": {"from": 1, "to": 2}})
        self.assertEqual(calls, [("set-id", 1, 2), ("set-id", 0, 1)])

    def test_rtpa_backend_prefers_linux_serial_for_gimbal_axes(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        class FakeSerialGimbal:
            enabled = True

            def move_abs_mdeg(self, axis, target_mdeg, velocity_dps=0, power_mw=0, timeout_ms=0):
                calls.append(("linux-serial", axis, target_mdeg))
                return {"ok": True, "backend": "linux-serial", "target_mdeg": target_mdeg}

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                raise AssertionError("RT-Thread gimbal ABI must not be used while Linux serial backend is enabled")

        backend._motor = FakeMotor()
        backend._gimbal_serial = FakeSerialGimbal()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 50.0, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(
            backend,
            {"pan": 12.5, "tilt": -8.0},
        )

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("linux-serial", 0, -12500), ("linux-serial", 1, -8000)])
        self.assertEqual(result["results"]["pan"]["backend"], "linux-serial")
        self.assertEqual(result["results"]["tilt"]["backend"], "linux-serial")

    def test_rtpa_backend_does_not_repeat_gimbal_axis_outside_tolerance(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=80.0)
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._gimbal_serial = None
        backend._probe_stepper_heartbeat_live = lambda: True

        def snapshot() -> dict[str, object]:
            if len(calls) == 0:
                pan_actual = 0.0
            elif len(calls) == 1:
                pan_actual = 4.3
            else:
                pan_actual = 4.8
            return {
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
                "motion": {
                    "turntable": {"actual": 0.0, "fault": False},
                    "height": {"actual": 80.0, "moving": False, "fault": False, "zero_valid": True},
                    "pan": {
                        "target": 5.0,
                        "actual": pan_actual,
                        "moving": False,
                        "enabled": True,
                        "fault": False,
                        "serial_last_error": 0,
                        "serial_error_count": 0,
                    },
                    "tilt": {
                        "target": 0.0,
                        "actual": 20.0,
                        "moving": False,
                        "enabled": True,
                        "fault": False,
                        "serial_last_error": 0,
                        "serial_error_count": 0,
                    },
                },
            }

        backend.snapshot = snapshot

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 5.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(0, -5000)])
        self.assertEqual(result["results"]["pan"]["trim_count"], 0)
        self.assertGreater(result["results"]["pan"]["error"], dashboard_server.GIMBAL_POSITION_WARNING_DEG)
        self.assertEqual(result["results"]["pan"]["state"], "pending")

    def test_rtpa_backend_never_repeats_gimbal_axis_while_pending(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=80.0)
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._gimbal_serial = None
        backend._probe_stepper_heartbeat_live = lambda: True

        def snapshot() -> dict[str, object]:
            actual_by_call_count = {
                0: 0.0,
                1: 4.3,
                2: 4.4,
            }
            pan_actual = actual_by_call_count.get(len(calls), 4.9)
            return {
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
                "motion": {
                    "turntable": {"actual": 0.0, "fault": False},
                    "height": {"actual": 80.0, "moving": False, "fault": False, "zero_valid": True},
                    "pan": {
                        "target": 5.0,
                        "actual": pan_actual,
                        "moving": False,
                        "enabled": True,
                        "fault": False,
                        "serial_last_error": 0,
                        "serial_error_count": 0,
                    },
                    "tilt": {
                        "target": 0.0,
                        "actual": 20.0,
                        "moving": False,
                        "enabled": True,
                        "fault": False,
                        "serial_last_error": 0,
                        "serial_error_count": 0,
                    },
                },
            }

        backend.snapshot = snapshot

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 5.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(0, -5000)])
        self.assertEqual(result["results"]["pan"]["trim_count"], 0)
        self.assertGreater(result["results"]["pan"]["error"], dashboard_server.GIMBAL_POSITION_WARNING_DEG)
        self.assertEqual(result["results"]["pan"]["state"], "pending")

    def test_rtpa_backend_allows_linux_serial_gimbal_when_stepper_heartbeat_stopped(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        class FakeSerialGimbal:
            enabled = True

            def move_abs_mdeg(self, axis, target_mdeg, velocity_dps=0, power_mw=0, timeout_ms=0):
                calls.append(("linux-serial", axis, target_mdeg))
                return {"ok": True, "backend": "linux-serial", "target_mdeg": target_mdeg}

        backend._motor = object()
        backend._gimbal_serial = FakeSerialGimbal()
        backend._probe_stepper_heartbeat_live = lambda: False
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "heartbeat-stopped",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": True},
                "height": {"actual": 0.0, "fault": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 30.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("linux-serial", 0, -28000)])
        self.assertEqual(result["results"]["pan"]["backend"], "linux-serial")

    def test_rtpa_backend_marks_mixed_stepper_failure_and_gimbal_success_partial(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        class FakeSerialGimbal:
            enabled = True

            def move_abs_mdeg(self, axis, target_mdeg, velocity_dps=0, power_mw=0, timeout_ms=0):
                calls.append(("linux-serial", axis, target_mdeg))
                return {"ok": True, "backend": "linux-serial", "target_mdeg": target_mdeg}

        backend._motor = object()
        backend._gimbal_serial = FakeSerialGimbal()
        backend._probe_stepper_heartbeat_live = lambda: False
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "heartbeat-stopped",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": True},
                "height": {"actual": 0.0, "fault": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }
        backend._wait_gimbal_axis_target_reached = lambda axis, target: {
            "actual": target,
            "target": target,
            "target_confirm_pending": False,
        }
        dashboard_server.event_log.clear()

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 50.0, "pan": 30.0})

        self.assertFalse(result["ok"])
        self.assertTrue(result["partial_ok"])
        self.assertEqual(result["successful_axes"], ["pan"])
        self.assertEqual(result["failed_axes"], ["height"])
        self.assertIn("RT-Thread heartbeat stopped", result["results"]["height"]["error"])
        self.assertEqual(calls, [("linux-serial", 0, -30000)])
        self.assertEqual(dashboard_server.event_log[-1]["level"], "warn")
        self.assertIn("成功=云台 Pan", dashboard_server.event_log[-1]["message"])
        self.assertIn("失败=高度轴", dashboard_server.event_log[-1]["message"])

    def test_rtpa_backend_falls_back_to_rtthread_when_linux_serial_fails(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        class FailingSerialGimbal:
            enabled = True

            def move_abs_mdeg(self, axis, target_mdeg, velocity_dps=0, power_mw=0, timeout_ms=0):
                calls.append(("linux-serial", axis, target_mdeg))
                raise OSError("no Linux gimbal serial device found")

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append(("rtthread", axis, target))

        backend._motor = FakeMotor()
        backend._gimbal_serial = FailingSerialGimbal()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "live",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.0, "fault": False},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 10.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("linux-serial", 0, -10000), ("rtthread", 0, -10000)])
        self.assertEqual(result["results"]["pan"]["backend"], "rtthread")

    def test_rtpa_backend_probes_gimbal_heartbeat_before_skipping_axis(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=50.0, pan_deg=0.0, tilt_deg=0.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        backend._last_gimbal_heartbeat = None
        backend._last_gimbal_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._gimbal_stale = False
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_status(self) -> dict[str, object]:
                return {"available": True, "heartbeat": 99, "axes": []}

            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "heartbeat-stopped"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 50.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "enabled": False, "fault": False},
                "tilt": {"actual": 0.0, "enabled": False, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": 5.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(1, 5000)])
        self.assertEqual(result["results"]["tilt"]["backend"], "rtthread")

    def test_rtpa_backend_reports_gimbal_stopped_when_heartbeat_freezes(self) -> None:
        class FrozenGimbalMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 8,
                    "motors": [
                        {"actual_mdeg": 0, "enabled": 1, "is_moving": 0, "last_error": 0, "can_error_count": 0},
                        {"actual_linear_um": 50000, "enabled": 1, "is_moving": 0, "last_error": 0, "can_error_count": 0, "zero_valid": 1},
                    ],
                }

            def gimbal_status(self) -> dict[str, object]:
                return {
                    "available": True,
                    "heartbeat": 42,
                    "axes": [
                        {"actual_mdeg": 0, "target_mdeg": 0, "enabled": 1, "moving": 0, "last_error": 0},
                        {"actual_mdeg": 0, "target_mdeg": 0, "enabled": 1, "moving": 0, "last_error": 0},
                    ],
                }

            def linkage_status(self) -> dict[str, object]:
                return {"available": False, "busy": False}

        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=50.0)
        backend._motor = FrozenGimbalMotor()
        backend._gimbal_serial = None
        backend._gimbal_available = True
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._last_gimbal_heartbeat = 42
        backend._last_gimbal_heartbeat_ms = dashboard_server.monotonic_ms() - dashboard_server.RtpaMotionBackend._heartbeat_stale_ms - 1
        backend._gimbal_stale = False

        snapshot = backend._hardware_snapshot()

        self.assertEqual(snapshot["rtthread"]["gimbal_abi"], "heartbeat-stopped")
        self.assertTrue(snapshot["motion"]["tilt"]["fault"])

    def test_rtpa_gimbal_move_does_not_repeat_when_feedback_is_outside_tolerance(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=50.0, pan_deg=0.0, tilt_deg=13.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 50.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {
                    "actual": 13.0,
                    "target": 18.0,
                    "enabled": True,
                    "moving": False,
                    "fault": False,
                    "serial_last_error": 0,
                    "serial_error_count": 0,
                },
            },
        }
        wait_states = iter(
            [
                {
                    "actual": 13.0,
                    "target": 18.0,
                    "moving": False,
                    "fault": False,
                    "target_confirm_pending": True,
                    "target_confirm_reason": "outside tolerance",
                    "target_confirm_target_matched": True,
                },
                {
                    "actual": 18.0,
                    "target": 18.0,
                    "moving": False,
                    "fault": False,
                    "target_confirm_error": 0.0,
                    "target_confirm_target_matched": True,
                },
            ]
        )
        backend._wait_gimbal_axis_target_reached = lambda axis, target: next(wait_states)

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": 18.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(1, 18000)])
        self.assertEqual(result["results"]["tilt"]["state"], "pending")
        self.assertEqual(result["results"]["tilt"]["trim_count"], 0)

    def test_linux_serial_gimbal_auto_mode_stays_disabled_even_when_tty_exists(self) -> None:
        old_candidate_ttys = dashboard_server.LinuxFsusGimbalSerialBackend._candidate_ttys
        old_backend = os.environ.get("RTPA_GIMBAL_BACKEND")
        old_maintenance = os.environ.get("RTPA_GIMBAL_MAINTENANCE_MODE")
        dashboard_server.LinuxFsusGimbalSerialBackend._candidate_ttys = staticmethod(lambda: ["/dev/ttyUSB0"])
        try:
            os.environ.pop("RTPA_GIMBAL_MAINTENANCE_MODE", None)
            os.environ["RTPA_GIMBAL_BACKEND"] = "auto"
            self.assertFalse(dashboard_server.LinuxFsusGimbalSerialBackend().enabled)

            os.environ["RTPA_GIMBAL_BACKEND"] = "linux"
            self.assertFalse(dashboard_server.LinuxFsusGimbalSerialBackend().enabled)

            os.environ["RTPA_GIMBAL_MAINTENANCE_MODE"] = "1"
            self.assertTrue(dashboard_server.LinuxFsusGimbalSerialBackend().enabled)
        finally:
            dashboard_server.LinuxFsusGimbalSerialBackend._candidate_ttys = old_candidate_ttys
            if old_backend is None:
                os.environ.pop("RTPA_GIMBAL_BACKEND", None)
            else:
                os.environ["RTPA_GIMBAL_BACKEND"] = old_backend
            if old_maintenance is None:
                os.environ.pop("RTPA_GIMBAL_MAINTENANCE_MODE", None)
            else:
                os.environ["RTPA_GIMBAL_MAINTENANCE_MODE"] = old_maintenance

    def test_rtpa_backend_fail_closed_projects_tilt_negative_when_height_untrusted(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=120.0, pan_deg=0.0, tilt_deg=0.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "heartbeat-stopped", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "pan": {"actual": 0.0, "enabled": True, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": -10.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(1, 0)])
        self.assertEqual(result["results"]["tilt"]["target"], 0.0)

    def test_rtpa_backend_projects_low_height_pan_to_safe_limit(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=10.0, pan_deg=0.0, tilt_deg=0.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 10.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 60.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(0, -28000)])
        self.assertEqual(result["results"]["pan"]["target"], 28.0)
        self.assertEqual(result["results"]["pan"]["state"], "pending")
        self.assertEqual(backend.targets.pan_deg, 0.0)
        self.assertEqual(backend._inflight_store()["pan"]["target"], 28.0)
        self.assertIn("低位防撞", result["warnings"][0])

    def test_rtpa_backend_blocks_pan_motion_at_high_tilt(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=100.0, pan_deg=0.0, tilt_deg=70.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 100.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "enabled": True, "fault": False},
                "tilt": {"actual": 70.0, "enabled": True, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 5.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertIn("高 Tilt", result["results"]["pan"]["error"])

    def test_rtpa_backend_blocks_high_tilt_until_pan_is_centered(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=100.0, pan_deg=5.0, tilt_deg=60.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 100.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 5.0, "enabled": True, "fault": False},
                "tilt": {"actual": 60.0, "enabled": True, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": 70.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertIn("Pan 回到中心", result["results"]["tilt"]["error"])

    def test_rtpa_pan_pending_command_is_not_dispatched_twice(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=80.0, pan_deg=0.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 80.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "enabled": True, "moving": False, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "moving": False, "fault": False},
            },
        }
        backend._wait_gimbal_axis_target_reached = lambda axis, target: {
            "actual": 0.0,
            "target": target,
            "target_confirm_pending": True,
            "target_confirm_reason": "feedback pending",
        }

        first = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 10.0})
        second = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 10.0})

        self.assertTrue(first["ok"])
        self.assertTrue(second["ok"])
        self.assertEqual(calls, [(0, -10000)])
        self.assertEqual(backend.targets.pan_deg, 0.0)
        self.assertIn(second["results"]["pan"]["state"], {"busy", "pending"})

    def test_rtpa_pan_failed_pending_target_rolls_back_to_actual(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(pan_deg=2.0)
        backend._axis_inflight = {
            "pan": {
                "target": 10.0,
                "started_ms": dashboard_server.monotonic_ms(),
                "phase": "feedback-pending",
            }
        }
        snapshot = {
            "motion": {
                "pan": {
                    "actual": 3.0,
                    "moving": False,
                    "fault": False,
                    "last_result": 5,
                    "last_error": 5,
                }
            }
        }

        reconciled = backend._reconcile_inflight_snapshot(snapshot)

        self.assertNotIn("pan", backend._axis_inflight)
        self.assertEqual(backend.targets.pan_deg, 3.0)
        self.assertEqual(reconciled["motion"]["pan"]["target"], 3.0)

    def test_rtpa_backend_does_not_clear_gimbal_for_bad_param_latch(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=10.0, pan_deg=0.5, tilt_deg=0.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, int, int | None]] = []

        class FakeMotor:
            def gimbal_clear_error(self, axis):
                calls.append(("clear", axis, None))
                raise AssertionError("BAD_PARAM latch should not force gimbal clear_error")

            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append(("move", axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 10.0, "fault": False},
                "pan": {"actual": 0.5, "fault": True, "serial_last_error": 4},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 60.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move", 0, -28000)])
        self.assertEqual(result["results"]["pan"]["target"], 28.0)

    def test_rtpa_backend_projects_low_height_tilt_to_non_negative(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=10.0, pan_deg=0.0, tilt_deg=0.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 10.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": -10.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(1, 0)])
        self.assertEqual(result["results"]["tilt"]["target"], 0.0)
        self.assertEqual(backend.targets.tilt_deg, 0.0)
        self.assertIn("低位防撞", result["warnings"][0])

    def test_rtpa_backend_blocks_low_height_pan_when_tilt_axis_untrusted(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=0.0, pan_deg=0.0, tilt_deg=0.0)
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append((axis, target))

        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": False, "fault": True, "serial_last_error": 5},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 10.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertEqual(result["results"]["pan"]["state"], "blocked")
        self.assertIn("Tilt 轴离线", result["results"]["pan"]["error"])

    def test_rtpa_backend_blocks_height_descent_below_20_when_tilt_untrusted(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=25.0, pan_deg=0.0, tilt_deg=0.0)
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_serial = None
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[int, float, str]] = []

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
            calls.append((motor, target, units))
            return {"ok": True}

        backend._dispatch_stepper = dispatch_stepper
        backend._motor = object()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 25.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": False, "fault": True, "serial_last_error": 5},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 10.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertEqual(result["results"]["height"]["state"], "blocked")
        self.assertIn("禁止高度轴下降", result["results"]["height"]["error"])

    def test_rtpa_backend_rejects_stepper_axis_when_fault_is_latched(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
            calls.append(("stepper", motor, units))
            raise RuntimeError("rtpa_motor_move_abs_linear_um failed: 5")

        class FakeMotor:
            def gimbal_move_abs_mdeg(self, axis, target, flags, velocity, power, timeout):
                calls.append(("gimbal", axis, target))

        backend._dispatch_stepper = dispatch_stepper
        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.0, "fault": True, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 30.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertIn("explicit clear or home required", result["errors"][0])

    def test_rtpa_height_relative_move_dispatches_one_absolute_target(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=120.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_linear_um(self, um, rpm=0, timeout_ms=0):
                calls.append(("move-abs-linear", um, rpm, timeout_ms))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 120.0, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target": target,
            "target_confirm_pending": False,
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, 25.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 145000, 500, 30000)])
        self.assertEqual(result["results"]["height"]["mode"], "absolute-from-actual")
        self.assertEqual(backend.targets.height_mm, 145.0)

    def test_rtpa_height_relative_reports_pending_when_feedback_has_not_confirmed(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=120.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_linear_um(self, um, rpm=0, timeout_ms=0):
                calls.append(("move-abs-linear", um, rpm, timeout_ms))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 120.0, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": 120.0,
            "target": target,
            "target_confirm_pending": True,
            "target_confirm_reason": "feedback pending",
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, 10.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 130000, 500, 30000)])
        self.assertEqual(result["results"]["height"].get("state"), "pending")
        self.assertEqual(result["results"]["height"]["target"], 130.0)
        self.assertEqual(result["results"]["height"]["actual"], 120.0)
        self.assertIn("height", result["pending_axes"])
        self.assertIn("feedback pending", result["warnings"][0])
        self.assertEqual(backend.targets.height_mm, 120.0)

    def test_rtpa_height_relative_down_below_zero_clamps_to_zero(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=4.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_linear_um(self, um, rpm=0, timeout_ms=0):
                calls.append(("move-abs-linear", um, rpm, timeout_ms))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 4.0, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "enabled": True, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            }
        }
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target_confirm_pending": False,
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, -10.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 0, 500, 30000)])
        self.assertEqual(result["results"]["height"]["target"], 0.0)
        self.assertEqual(result["results"]["height"]["mode"], "absolute-from-actual")

    def test_rtpa_height_relative_down_clamps_to_zero_instead_of_homing(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=20.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_linear_um(self, um, rpm=0, timeout_ms=0):
                calls.append(("move-abs-linear", um, rpm, timeout_ms))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 20.0, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "enabled": True, "fault": False},
                "tilt": {"actual": 0.0, "enabled": True, "fault": False, "serial_last_error": 0, "serial_error_count": 0},
            }
        }
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target_confirm_pending": False,
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, -25.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 0, 500, 30000)])
        self.assertEqual(result["results"]["height"]["target"], 0.0)
        self.assertEqual(result["results"]["height"]["mode"], "absolute-from-actual")
        self.assertEqual(backend.targets.height_mm, 0.0)

    def test_rtpa_height_relative_reports_moving_as_not_dispatched(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=0.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        backend._motor = object()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.0, "moving": True, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, 25.0)

        self.assertTrue(result["ok"])
        self.assertNotIn("errors", result)
        self.assertEqual(result["results"]["height"]["state"], "pending")

    def test_rtpa_height_relative_reports_homing_as_not_dispatched(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=0.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        backend._motor = object()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.0, "moving": False, "homing": True, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, 25.0)

        self.assertTrue(result["ok"])
        self.assertNotIn("errors", result)
        self.assertEqual(result["results"]["height"]["state"], "pending")

    def test_rtpa_height_relative_blocks_low_descent_when_tilt_untrusted(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=25.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[int, int]] = []

        class FakeMotor:
            def move_abs_linear_um(self, um, rpm=0, timeout_ms=0):
                calls.append((um, rpm))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 25.0, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": False, "fault": True, "serial_last_error": 5},
            },
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, -25.0)

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertEqual(result["results"]["height"]["state"], "blocked")

    def test_rtpa_height_home_dispatches_hardware_home_when_tilt_untrusted(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=25.0)
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[int] = []

        class FakeMotor:
            def clear_error_axis(self, motor):
                calls.append(("clear", motor))

            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor, current_ma, offset_counts, timeout_ms))

        backend._motor = FakeMotor()
        backend._clear_stepper_fault = lambda axis, motor: backend._motor.clear_error_axis(motor)
        backend._wait_height_home_confirm = lambda timeout_ms: {"actual": 0.0, "zero_valid": True, "moving": False}
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": False},
                "height": {"actual": 25.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "enabled": False, "fault": True, "serial_last_error": 5},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(
            calls,
            [
                ("home", 1, 800, 512, 30000),
            ],
        )
        self.assertEqual(result["results"]["height"]["mode"], "home")

    def test_rtpa_height_home_corrects_negative_tilt_before_hardware_home(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=125.0, tilt_deg=-0.4)
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[object, ...]] = []

        class FakeMotor:
            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor, current_ma, offset_counts, timeout_ms))

        backend._motor = FakeMotor()
        backend._dispatch_gimbal_axis = lambda axis, target, rtthread, faulted=False: (
            calls.append(("gimbal", axis, target)) or {"ok": True, "target": target}
        )
        backend._wait_gimbal_axis_target_reached = lambda axis, target, timeout_ms=0: {
            "actual": target - 0.1,
            "target": target,
            "moving": False,
            "fault": False,
        }
        backend._wait_height_home_confirm = lambda timeout_ms: {
            "actual": 0.0,
            "zero_valid": True,
            "moving": False,
        }

        snapshots = [
            {
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
                "motion": {
                    "height": {"actual": 125.0, "moving": False, "fault": False, "zero_valid": True},
                    "pan": {"actual": 0.0, "target": 0.0, "enabled": True, "fault": False},
                    "tilt": {"actual": -0.4, "target": 0.0, "enabled": True, "fault": False},
                },
            },
            {
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
                "motion": {
                    "height": {"actual": 125.0, "moving": False, "fault": False, "zero_valid": True},
                    "pan": {"actual": 0.0, "target": 0.0, "enabled": True, "fault": False},
                    "tilt": {"actual": 0.9, "target": 1.0, "enabled": True, "fault": False},
                },
            },
            {
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
                "motion": {
                    "height": {"actual": 0.0, "moving": False, "fault": False, "zero_valid": True},
                    "pan": {"actual": 0.0, "target": 0.0, "enabled": True, "fault": False},
                    "tilt": {"actual": 0.9, "target": 1.0, "enabled": True, "fault": False},
                },
            },
        ]
        backend.snapshot = lambda: snapshots.pop(0) if len(snapshots) > 1 else snapshots[0]

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(calls[0][0:2], ("gimbal", 1))
        self.assertGreater(float(calls[0][2]), 0.5)
        self.assertEqual(calls[1], ("home", 1, 800, 512, 30000))
        self.assertEqual(result["results"]["height"]["mode"], "home")

    def test_rtpa_height_home_reports_pending_when_hardware_home_zero_valid_is_late(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=12.0)
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 1, "motors": []}

            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor, current_ma, offset_counts))

            def set_zero(self, motor):
                calls.append(("set-zero", motor, None, None))

            def clear_error_axis(self, motor):
                calls.append(("clear", motor, None, None))

        backend._motor = FakeMotor()
        backend._clear_stepper_fault = lambda axis, motor: None
        backend._wait_height_home_confirm = lambda timeout_ms: {
            "actual": 0.0,
            "zero_valid": False,
            "moving": False,
            "zero_sync_pending": True,
        }
        backend._linux_gimbal_enabled = lambda: False
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "heartbeat-stopped"},
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": False},
                "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": False},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(result["results"]["height"].get("state"), "pending")
        self.assertEqual(result["results"]["height"].get("zero_sync"), "pending")
        self.assertNotIn("failed_axes", result)
        self.assertEqual(backend.targets.height_mm, 0.0)
        self.assertEqual(calls, [("home", 1, 800, 512)])

    def test_rtpa_height_home_returns_pending_while_home_is_still_running(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=25.0)
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object]] = []
        confirm_timeouts: list[int] = []

        class FakeMotor:
            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor))

            def clear_error_axis(self, motor):
                calls.append(("clear", motor))

        backend._motor = FakeMotor()
        backend._clear_stepper_fault = lambda axis, motor: backend._motor.clear_error_axis(motor)

        def wait_height_home_confirm(timeout_ms: int) -> dict[str, object]:
            confirm_timeouts.append(timeout_ms)
            return {
                "actual": 25.0,
                "zero_valid": False,
                "moving": True,
                "homing": True,
                "home_confirm_pending": True,
            }

        backend._wait_height_home_confirm = wait_height_home_confirm
        backend._linux_gimbal_enabled = lambda: False
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "heartbeat-stopped"},
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": False},
                "height": {"actual": 25.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(result["results"]["height"].get("state"), "pending")
        self.assertEqual(result["results"]["height"].get("home_confirm"), "pending")
        self.assertEqual(confirm_timeouts, [dashboard_server.HEIGHT_HOME_WEB_CONFIRM_TIMEOUT_MS])
        self.assertEqual(calls, [("home", 1)])

    def test_rtpa_height_home_uses_hardware_home_even_when_already_at_physical_zero(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=12.0)
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 1, "motors": []}

            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor))

            def set_zero(self, motor):
                calls.append(("set-zero", motor))

            def clear_error_axis(self, motor):
                calls.append(("clear", motor))

        backend._motor = FakeMotor()
        backend._clear_stepper_fault = lambda axis, motor: None
        backend._wait_height_home_confirm = lambda timeout_ms: {"actual": 0.0, "zero_valid": True, "moving": False}
        backend._linux_gimbal_enabled = lambda: False
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": False},
                "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": False},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "enabled": False, "fault": True, "serial_last_error": 5},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("home", 1)])
        self.assertEqual(result["results"]["height"].get("mode"), "home")
        self.assertEqual(backend.targets.height_mm, 0.0)

    def test_wait_axis_target_reached_does_not_fail_on_first_stopped_miss(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        states = [
            {"actual": 0.0, "moving": False, "fault": False, "last_result": 0, "last_error": 0},
            {"actual": 12.0, "moving": True, "fault": False, "last_result": 0, "last_error": 0},
            {"actual": 12.0, "moving": False, "fault": False, "last_result": 0, "last_error": 0},
            {"actual": 24.6, "moving": False, "fault": False, "last_result": 0, "last_error": 0},
        ]
        reads = {"count": 0}
        ticks = {"now": 0}
        old_monotonic_ms = dashboard_server.monotonic_ms
        old_sleep = dashboard_server.time.sleep

        def fake_snapshot() -> dict[str, object]:
            index = min(reads["count"], len(states) - 1)
            reads["count"] += 1
            return {"motion": {"height": states[index]}}

        def fake_monotonic_ms() -> int:
            ticks["now"] += 100
            return ticks["now"]

        backend.snapshot = fake_snapshot
        try:
            dashboard_server.monotonic_ms = fake_monotonic_ms
            dashboard_server.time.sleep = lambda _seconds: None
            state = dashboard_server.RtpaMotionBackend._wait_axis_target_reached(
                backend,
                "height",
                25.0,
                1.0,
                5000,
            )
        finally:
            dashboard_server.monotonic_ms = old_monotonic_ms
            dashboard_server.time.sleep = old_sleep

        self.assertEqual(state["actual"], 24.6)
        self.assertLessEqual(state["target_confirm_error"], 1.0)

    def test_ensure_height_zero_ready_requires_explicit_physical_home(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(height_mm=0.0)
        calls: list[int] = []
        old_event_log = list(dashboard_server.event_log)
        dashboard_server.event_log.clear()

        class FakeMotor:
            def set_zero(self, motor: int) -> None:
                calls.append(motor)

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": False}
            }
        }

        try:
            with self.assertRaisesRegex(RuntimeError, "run height home first"):
                dashboard_server.RtpaMotionBackend._ensure_height_zero_ready(backend, timeout_ms=0)
        finally:
            dashboard_server.event_log[:] = old_event_log

        self.assertEqual(calls, [])

    def test_wait_height_home_confirm_never_software_zeros_near_zero_feedback(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(height_mm=0.0)
        sync_calls: list[tuple[float, str, int]] = []
        backend._read_axis_state = lambda _axis: {
            "actual": 0.0,
            "moving": False,
            "homing": False,
            "fault": False,
            "zero_valid": False,
        }
        backend._sync_height_software_zero = (
            lambda actual, reason, timeout_ms: sync_calls.append((actual, reason, timeout_ms))
        )

        with self.assertRaisesRegex(RuntimeError, "did not confirm zero_valid"):
            dashboard_server.RtpaMotionBackend._wait_height_home_confirm(backend, 0)

        self.assertEqual(sync_calls, [])

    def test_height_target_reached_requires_zero_valid_to_remain_true(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._read_axis_state = lambda _axis: {
            "actual": 25.0,
            "moving": False,
            "homing": False,
            "fault": False,
            "zero_valid": False,
            "last_result": 0,
            "last_error": 0,
        }

        with self.assertRaisesRegex(RuntimeError, "zero_valid lost"):
            dashboard_server.RtpaMotionBackend._wait_axis_target_reached(
                backend,
                "height",
                25.0,
                0.1,
                0,
            )

    def test_rtpa_height_relative_uses_reported_actual_not_stale_target(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=100.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_linear_um(self, um, rpm=0, timeout_ms=0):
                calls.append(("move-abs-linear", um, rpm, timeout_ms))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 25.0, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target_confirm_pending": False,
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, 50.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 75000, 500, 30000)])
        self.assertEqual(result["results"]["height"]["target"], 75.0)
        self.assertEqual(backend.targets.height_mm, 75.0)

    def test_rtpa_height_relative_uses_target_when_reported_actual_is_out_of_range(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=50.0)
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_linear_um(self, um, rpm=0, timeout_ms=0):
                calls.append(("move-abs-linear", um, rpm, timeout_ms))

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": -15.629, "moving": False, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target_confirm_pending": False,
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, 50.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 100000, 500, 30000)])
        self.assertEqual(result["results"]["height"]["target"], 100.0)
        self.assertEqual(backend.targets.height_mm, 100.0)

    def test_gimbal_error_text_uses_serial_bus_guidance(self) -> None:
        text = dashboard_server.RtpaMotionBackend._motion_error_text(
            RuntimeError("rtpa_gimbal_clear_error failed: 5"),
            transport="serial",
        )

        self.assertIn("串口总线舵机无应答", text)
        self.assertIn("急停", text)
        self.assertNotIn("CAN 总线没有应答", text)

    def test_rtpa_turntable_relative_move_uses_actual_plus_delta_absolute_target(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=90.0)
        backend._turntable_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                calls.append(("move-abs-turntable", mdeg, rpm, timeout_ms))

        backend._motor = FakeMotor()

        def snapshot():
            return {
                "motion": {
                    "turntable": {"actual": backend.targets.turntable_deg, "moving": False, "fault": False},
                    "height": {"actual": 0.0, "fault": False},
                    "pan": {"actual": 0.0, "fault": False},
                    "tilt": {"actual": 0.0, "fault": False},
                }
            }

        backend.snapshot = snapshot
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target_confirm_pending": False,
        }

        result = dashboard_server.RtpaMotionBackend.move_turntable_relative(backend, 45.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-turntable", 135000, 500, 30000)])
        self.assertEqual(result["results"]["turntable"]["mode"], "absolute-from-relative")
        self.assertEqual(backend.targets.turntable_deg, 135.0)

    def test_rtpa_turntable_relative_target_keeps_signed_angle_after_negative_move(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=7.98)
        backend._turntable_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_rel_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                raise AssertionError("turntable relative buttons must use one absolute actual+delta target")

            def move_abs_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                calls.append(("move-abs-turntable", mdeg, rpm, timeout_ms))

        backend._motor = FakeMotor()

        def snapshot():
            return {
                "motion": {
                    "turntable": {"actual": 7.98, "moving": False, "fault": False},
                    "height": {"actual": 0.0, "fault": False},
                    "pan": {"actual": 0.0, "fault": False},
                    "tilt": {"actual": 0.0, "fault": False},
                }
            }

        backend.snapshot = snapshot
        backend._wait_axis_target_reached = lambda axis, target, tolerance, timeout_ms: {
            "actual": target,
            "target_confirm_pending": False,
        }

        result = dashboard_server.RtpaMotionBackend.move_turntable_relative(backend, -45.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-turntable", -37020, 500, 30000)])
        self.assertEqual(result["results"]["turntable"]["target"], -37.02)
        self.assertEqual(backend.targets.turntable_deg, -37.02)

    def test_rtpa_turntable_relative_does_not_commit_target_while_pending(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=10.0)
        backend._turntable_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_abs_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                calls.append(("move-abs-turntable", mdeg, rpm, timeout_ms))

        backend._motor = FakeMotor()

        def snapshot():
            return {
                "motion": {
                    "turntable": {"actual": 10.0, "moving": False, "fault": False},
                    "height": {"actual": 30.0, "fault": False},
                    "pan": {"actual": 0.0, "fault": False},
                    "tilt": {"actual": 0.0, "fault": False},
                }
            }

        backend.snapshot = snapshot
        backend._wait_axis_target_reached = lambda *args, **kwargs: {
            "actual": 10.0,
            "target_confirm_pending": True,
            "target_confirm_reason": "feedback pending",
        }

        result = dashboard_server.RtpaMotionBackend.move_turntable_relative(backend, 45.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-turntable", 55000, 500, 30000)])
        self.assertEqual(result["results"]["turntable"]["state"], "pending")
        self.assertEqual(backend.targets.turntable_deg, 10.0)
        self.assertEqual(backend._inflight_store()["turntable"]["target"], 55.0)

    def test_rtpa_turntable_relative_ack_timeout_blocks_repeat_dispatch(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=10.0)
        backend._turntable_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        backend._axis_inflight = {}
        calls: list[tuple[int, int, int]] = []

        class FakeMotor:
            def move_abs_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                calls.append((mdeg, rpm, timeout_ms))
                raise RuntimeError("rtpa_motor_move_abs_turntable_mdeg failed: -110")

        backend._motor = FakeMotor()
        backend.snapshot = lambda: {
            "motion": {
                "turntable": {
                    "actual": 10.0,
                    "moving": False,
                    "fault": False,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                }
            }
        }

        first = dashboard_server.RtpaMotionBackend.move_turntable_relative(backend, 45.0)
        second = dashboard_server.RtpaMotionBackend.move_turntable_relative(backend, 45.0)

        self.assertTrue(first["ok"], first)
        self.assertEqual(first["results"]["turntable"]["state"], "pending")
        self.assertEqual(backend._axis_inflight["turntable"]["target"], 55.0)
        self.assertTrue(second["ok"])
        self.assertEqual(second["results"]["turntable"]["state"], "pending")
        self.assertEqual(calls, [(55000, 500, 30000)])

    def test_rtpa_turntable_pending_target_commits_after_delayed_arrival(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(turntable_deg=0.0)
        backend._axis_inflight = {
            "turntable": {
                "target": 10.0,
                "started_ms": dashboard_server.monotonic_ms(),
                "phase": "target confirm timeout",
            }
        }
        snapshot = {
            "motion": {
                "turntable": {
                    "actual": 9.91,
                    "moving": False,
                    "fault": False,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                }
            }
        }

        reconciled = backend._reconcile_inflight_snapshot(snapshot)

        self.assertNotIn("turntable", backend._axis_inflight)
        self.assertAlmostEqual(backend.targets.turntable_deg, 9.91)
        self.assertAlmostEqual(reconciled["motion"]["turntable"]["actual"], 9.91)

    def test_rtpa_turntable_timeout_with_space_reason_rolls_back_stale_target(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(turntable_deg=0.0)
        backend._axis_inflight = {
            "turntable": {
                "target": 10.0,
                "started_ms": dashboard_server.monotonic_ms(),
                "phase": "target confirm timeout",
            }
        }
        snapshot = {
            "motion": {
                "turntable": {
                    "actual": 0.0,
                    "moving": False,
                    "fault": False,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                }
            }
        }

        reconciled = backend._reconcile_inflight_snapshot(snapshot)

        self.assertNotIn("turntable", backend._axis_inflight)
        self.assertAlmostEqual(backend.targets.turntable_deg, 0.0)
        self.assertFalse(reconciled["motion"]["turntable"].get("target_confirm_pending", False))

    def test_rtpa_feedback_pending_without_failure_remains_inflight(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(height_mm=20.0)
        backend._axis_inflight = {
            "height": {
                "target": 30.0,
                "started_ms": dashboard_server.monotonic_ms(),
                "phase": "feedback-pending",
            }
        }
        snapshot = {
            "motion": {
                "height": {
                    "actual": 20.0,
                    "moving": False,
                    "fault": False,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                }
            }
        }

        reconciled = backend._reconcile_inflight_snapshot(snapshot)

        self.assertIn("height", backend._axis_inflight)
        self.assertEqual(backend.targets.height_mm, 20.0)
        self.assertTrue(reconciled["motion"]["height"]["target_confirm_pending"])
        self.assertEqual(reconciled["motion"]["height"]["target"], 30.0)

    def test_rtpa_height_inflight_zero_loss_is_not_committed_as_reached(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(height_mm=0.0)
        backend._axis_inflight = {
            "height": {
                "target": 25.0,
                "started_ms": dashboard_server.monotonic_ms(),
                "phase": "feedback-pending",
            }
        }
        snapshot = {
            "motion": {
                "height": {
                    "actual": 25.0,
                    "moving": False,
                    "fault": False,
                    "zero_valid": False,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                }
            }
        }

        reconciled = backend._reconcile_inflight_snapshot(snapshot)

        self.assertNotIn("height", backend._axis_inflight)
        self.assertFalse(reconciled["motion"]["height"]["target_confirm_pending"])
        self.assertEqual(reconciled["motion"]["height"]["target_confirm_reason"], "zero-invalid")

    def test_rtpa_inflight_hardware_fault_is_not_hidden_as_feedback_pending(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend.targets = dashboard_server.MotionTargets(height_mm=20.0)
        backend._axis_inflight = {
            "height": {
                "target": 30.0,
                "started_ms": dashboard_server.monotonic_ms(),
                "phase": "feedback-pending",
            }
        }
        snapshot = {
            "motion": {
                "height": {
                    "actual": 20.0,
                    "moving": False,
                    "fault": True,
                    "zero_valid": True,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 2,
                }
            }
        }

        reconciled = backend._reconcile_inflight_snapshot(snapshot)

        self.assertNotIn("height", backend._axis_inflight)
        self.assertTrue(reconciled["motion"]["height"]["fault"])
        self.assertFalse(reconciled["motion"]["height"]["target_confirm_pending"])
        self.assertEqual(reconciled["motion"]["height"]["target_confirm_reason"], "hardware-fault")

    def test_rtpa_backend_does_not_auto_clear_faulted_stepper_axis(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
            calls.append(("stepper", motor, units))
            return {"ok": True}

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                calls.append(("clear-axis", motor, None))

        backend._dispatch_stepper = dispatch_stepper
        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.0, "fault": True, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 30.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertIn("explicit clear or home required", result["errors"][0])

    def test_rtpa_backend_does_not_clear_bad_param_before_retry(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        calls: list[tuple[str, object, object]] = []

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
            calls.append(("stepper", motor, units))
            raise RuntimeError("rtpa_motor_move_abs_linear_um failed: 4")

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                calls.append(("clear-axis", motor, None))

        backend._dispatch_stepper = dispatch_stepper
        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.0, "fault": True, "zero_valid": True, "last_result": 4, "last_error": 4, "mks_status": 0},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 30.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [])
        self.assertIn("explicit clear or home required", result["results"]["height"]["error"])

    def test_rtpa_backend_rolls_failed_stepper_target_back_to_actual(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=0.378)
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000

        dispatch_calls: list[tuple[int, float, str]] = []

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
            dispatch_calls.append((motor, target, units))
            raise RuntimeError("rtpa_motor_move_abs_linear_um failed: -110")

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                return None

        backend._dispatch_stepper = dispatch_stepper
        backend._motor = FakeMotor()
        backend._probe_stepper_heartbeat_live = lambda: True
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": False},
                "height": {"actual": 0.378, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 358.0})

        self.assertTrue(result["ok"])
        self.assertEqual(backend.targets.height_mm, 0.378)
        self.assertEqual(result["control"]["height"], 0.378)
        self.assertEqual(result["results"]["height"]["state"], "pending")
        self.assertEqual(backend._axis_inflight["height"]["target"], 358.0)

        repeated = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 358.0})

        self.assertTrue(repeated["ok"])
        self.assertEqual(repeated["results"]["height"]["state"], "busy")
        self.assertEqual(dispatch_calls, [(1, 358.0, "mm")])

    def test_rtpa_apply_control_turntable_ack_timeout_blocks_repeat_dispatch(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=10.0)
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        backend._axis_inflight = {}
        backend._probe_stepper_heartbeat_live = lambda: True
        dispatch_calls: list[tuple[int, float, str]] = []

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
            dispatch_calls.append((motor, target, units))
            raise RuntimeError("rtpa_motor_move_abs_turntable_mdeg failed: -110")

        backend._dispatch_stepper = dispatch_stepper
        backend.snapshot = lambda: {
            "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            "motion": {
                "turntable": {
                    "actual": 10.0,
                    "moving": False,
                    "fault": False,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                },
                "height": {"actual": 30.0, "fault": False, "zero_valid": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        first = dashboard_server.RtpaMotionBackend.apply_control(backend, {"turntable": 45.0})
        second = dashboard_server.RtpaMotionBackend.apply_control(backend, {"turntable": 45.0})

        self.assertTrue(first["ok"], first)
        self.assertEqual(first["results"]["turntable"]["state"], "pending")
        self.assertEqual(backend._axis_inflight["turntable"]["target"], 45.0)
        self.assertTrue(second["ok"], second)
        self.assertEqual(second["results"]["turntable"]["state"], "busy")
        self.assertEqual(dispatch_calls, [(0, 45.0, "deg")])

    def test_full_home_includes_turntable_software_zero_and_faulted_gimbal_axes(self) -> None:
        calls: list[tuple[str, ...]] = []

        class HomeBackend(FakeMotionBackend):
            def home_axes(self, axes: tuple[str, ...]) -> dict[str, object]:
                calls.append(tuple(axes))
                return {"ok": True, "results": {axis: {"ok": True, "mode": "home"} for axis in axes}}

            def snapshot(self) -> dict[str, object]:
                data = super().snapshot()
                data["motion"]["pan"]["fault"] = True
                data["motion"]["tilt"]["fault"] = True
                return data

        backend = HomeBackend()
        dashboard_server.motion_backend = backend

        dashboard_server.handle_action({"action": "home"})
        self.assertTrue(dashboard_server.background_action_runner.wait_idle(timeout_s=1.0))

        self.assertEqual(calls, [("turntable", "height", "pan", "tilt")])

    def test_rtpa_home_sets_turntable_zero_and_homes_linear_axis(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object, object]] = []

        class FakeMotor:
            def clear_error(self):
                calls.append(("clear", None, None, None, None))

            def stop(self, motor):
                calls.append(("stop", motor, None, None, None))

            def set_zero(self, motor):
                calls.append(("set-zero", motor, None, None, None))

            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor, current_ma, offset_counts, timeout_ms))

        backend._motor = FakeMotor()
        backend._wait_height_home_confirm = lambda timeout_ms: {"actual": 0.0, "zero_valid": True, "moving": False}
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": False},
                "height": {"actual": 0.0, "fault": False},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("turntable", "height", "pan", "tilt"))

        self.assertFalse(result["ok"])
        self.assertTrue(result["partial_ok"])
        self.assertEqual(result["successful_axes"], ["height", "turntable"])
        self.assertEqual(result["failed_axes"], ["pan", "tilt"])
        self.assertIn(("home", 1, 800, 512, 30000), calls)
        self.assertNotIn(("home", 0, 0, 0, 30000), calls)
        self.assertNotIn(("stop", 0, None, None, None), calls)
        self.assertIn(("set-zero", 0, None, None, None), calls)
        self.assertEqual(result["results"]["turntable"]["mode"], "set-zero")
        self.assertEqual(result["results"]["turntable"]["zero_sync"], "rt-thread")
        self.assertEqual(result["results"]["pan"]["skipped"], "gimbal ABI unavailable")

    def test_rtpa_home_axes_homes_linux_serial_gimbal_when_stepper_heartbeat_stopped(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(pan_deg=31.0, tilt_deg=-18.0)
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 1000
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: False
        calls: list[tuple[str, int, int]] = []

        class FakeSerialGimbal:
            enabled = True

            def move_abs_mdeg(self, axis, target_mdeg, velocity_dps=0, power_mw=0, timeout_ms=0):
                calls.append(("linux-serial", axis, target_mdeg))
                return {"ok": True, "backend": "linux-serial", "target_mdeg": target_mdeg}

        backend._gimbal_serial = FakeSerialGimbal()
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "heartbeat-stopped",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": True},
                "height": {"actual": 0.0, "moving": False, "fault": True},
                "pan": {"actual": 31.0, "fault": True},
                "tilt": {"actual": -18.0, "fault": True},
            },
        }
        dashboard_server.event_log.clear()

        result = dashboard_server.RtpaMotionBackend.home_axes(
            backend,
            ("turntable", "height", "pan", "tilt"),
        )

        self.assertFalse(result["ok"])
        self.assertTrue(result["partial_ok"])
        self.assertEqual(result["successful_axes"], ["pan", "tilt"])
        self.assertEqual(result["failed_axes"], ["height", "turntable"])
        self.assertEqual(calls, [("linux-serial", 0, 0), ("linux-serial", 1, 0)])
        self.assertEqual(result["results"]["pan"]["mode"], "home")
        self.assertEqual(result["results"]["tilt"]["mode"], "home")
        self.assertEqual(result["results"]["pan"]["backend"], "linux-serial")
        self.assertEqual(result["results"]["tilt"]["backend"], "linux-serial")
        self.assertIn("RT-Thread heartbeat stopped", result["results"]["height"]["error"])
        self.assertIn("RT-Thread heartbeat stopped", result["results"]["turntable"]["error"])
        self.assertEqual(dashboard_server.event_log[-1]["level"], "warn")
        self.assertIn("成功=云台 Pan, 云台 Tilt", dashboard_server.event_log[-1]["message"])
        self.assertIn("失败=高度轴", dashboard_server.event_log[-1]["message"])
        self.assertIn("转盘", dashboard_server.event_log[-1]["message"])

    def test_rtpa_turntable_zero_sends_rtthread_set_zero(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=120.138)
        calls: list[tuple[str, object]] = []

        class FakeMotor:
            def stop(self, motor):
                calls.append(("stop", motor))
                raise AssertionError("turntable stop must not be sent during home")

            def set_zero(self, motor):
                calls.append(("set-zero", motor))

        backend._motor = FakeMotor()

        result = dashboard_server.RtpaMotionBackend._turntable_power_on_zero(
            backend,
            {"actual": 0.0, "moving": False, "fault": False, "last_result": 0, "last_error": 0, "can_error_count": 0},
        )

        self.assertTrue(result["ok"])
        self.assertFalse(result["stopped"])
        self.assertEqual(result["zero_sync"], "rt-thread")
        self.assertEqual(result["mode"], "set-zero")
        self.assertFalse(result["skipped"])
        self.assertEqual(backend.targets.turntable_deg, 0.0)
        self.assertEqual(calls, [("set-zero", 0)])

    def test_rtpa_home_does_not_resend_axis_already_moving(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object]] = []

        class FakeMotor:
            def clear_error(self):
                calls.append(("clear", None))

            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor))

        backend._motor = FakeMotor()
        backend._wait_height_home_confirm = lambda timeout_ms: {"actual": 0.0, "zero_valid": True, "moving": False}
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": True},
                "height": {"actual": 0.0, "moving": True, "fault": False},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [])
        self.assertEqual(result["results"]["height"]["state"], "busy")
        self.assertNotIn("errors", result)

    def test_rtpa_home_clears_only_requested_stepper_axis(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object]] = []

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                calls.append(("clear-axis", motor))

            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor))

        backend._motor = FakeMotor()
        backend._wait_height_home_confirm = lambda timeout_ms: {"actual": 0.0, "zero_valid": True, "moving": False}
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": False},
                "height": {"actual": 0.0, "moving": False, "fault": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("clear-axis", 1), ("home", 1)])

    def test_rtpa_height_home_skips_clear_error_when_axis_is_healthy(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=25.0)
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object]] = []

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                calls.append(("clear-axis", motor))

            def home(self, motor, current_ma=0, offset_counts=0, timeout_ms=0):
                calls.append(("home", motor))

        backend._motor = FakeMotor()
        backend._wait_height_home_confirm = lambda timeout_ms: {
            "actual": 25.0,
            "zero_valid": False,
            "moving": True,
            "homing": True,
            "home_confirm_pending": True,
        }
        backend.snapshot = lambda: {
            "rtthread": {
                "stepper_abi": "live",
                "gimbal_abi": "heartbeat-stopped",
            },
            "motion": {
                "turntable": {"actual": 0.0, "moving": False, "fault": False},
                "height": {
                    "actual": 25.0,
                    "moving": False,
                    "homing": False,
                    "fault": False,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                    "zero_valid": True,
                },
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("height",))

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("home", 1)])

    def test_rtpa_snapshot_does_not_auto_clear_idle_latched_stepper_axis(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True
        backend._stepper_recovery_cooldown_ms = 1000
        backend._stepper_recovery_last_ms = {}
        clear_calls: list[int] = []

        def motor_state(motor: int, *, fault: bool = False, moving: bool = False) -> dict[str, int]:
            return {
                "motor": motor,
                "actual_mdeg": 0,
                "actual_linear_um": 0,
                "enabled": 1,
                "is_moving": 1 if moving else 0,
                "homing": 0,
                "zero_valid": 1,
                "node_id": motor + 1,
                "last_result": 5 if fault else 0,
                "last_error": 5 if fault else 0,
                "can_error_count": 2 if fault else 0,
            }

        class FakeMotor:
            cleared = False

            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 10,
                    "motors": [
                        motor_state(0),
                        motor_state(1, fault=not self.cleared),
                    ],
                }

            def clear_error_axis(self, motor: int) -> None:
                clear_calls.append(motor)
                self.cleared = True

            def gimbal_status(self) -> dict[str, object]:
                return {"available": False, "heartbeat": 0, "axes": []}

        backend._motor = FakeMotor()

        snapshot = dashboard_server.RtpaMotionBackend.snapshot(backend)

        self.assertEqual(clear_calls, [])
        self.assertTrue(snapshot["motion"]["height"]["fault"])
        self.assertFalse(snapshot["motion"]["turntable"]["fault"])

    def test_rtpa_snapshot_does_not_display_moving_stepper_axis_as_fault(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True
        backend._stepper_recovery_cooldown_ms = 1000
        backend._stepper_recovery_last_ms = {}
        clear_calls: list[int] = []

        class FakeMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 10,
                    "motors": [
                        {"motor": 0, "actual_mdeg": 0, "enabled": 1, "is_moving": 0, "homing": 0},
                        {
                            "motor": 1,
                            "actual_linear_um": 0,
                            "enabled": 1,
                            "is_moving": 1,
                            "homing": 0,
                            "last_result": 5,
                            "last_error": 5,
                            "can_error_count": 2,
                        },
                    ],
                }

            def clear_error_axis(self, motor: int) -> None:
                clear_calls.append(motor)

            def gimbal_status(self) -> dict[str, object]:
                return {"available": False, "heartbeat": 0, "axes": []}

        backend._motor = FakeMotor()

        snapshot = dashboard_server.RtpaMotionBackend.snapshot(backend)

        self.assertEqual(clear_calls, [])
        self.assertTrue(snapshot["motion"]["height"]["moving"])
        self.assertFalse(snapshot["motion"]["height"]["fault"])
        self.assertTrue(snapshot["motion"]["height"]["fault_latched"])

    def test_rtpa_snapshot_does_not_treat_cumulative_can_error_count_as_live_fault(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True
        backend._stepper_recovery_cooldown_ms = 1000
        backend._stepper_recovery_failure_cooldown_ms = 15000
        backend._stepper_recovery_last_ms = {}
        backend._stepper_recovery_block_until_ms = {}

        class FakeMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 10,
                    "motors": [
                        {
                            "actual_mdeg": 0,
                            "enabled": 1,
                            "is_moving": 0,
                            "homing": 0,
                            "zero_valid": 1,
                            "node_id": 1,
                            "last_result": 0,
                            "last_error": 0,
                            "mks_status": 0,
                            "can_error_count": 519,
                        },
                        {
                            "actual_linear_um": 0,
                            "enabled": 1,
                            "is_moving": 0,
                            "homing": 0,
                            "zero_valid": 1,
                            "node_id": 2,
                            "last_result": 0,
                            "last_error": 0,
                            "mks_status": 0,
                            "can_error_count": 520,
                        },
                    ],
                }

            def clear_error_axis(self, motor: int) -> None:
                raise AssertionError("cumulative CAN errors must not trigger auto-clear")

            def gimbal_status(self) -> dict[str, object]:
                return {"available": False, "heartbeat": 0, "axes": []}

        backend._motor = FakeMotor()

        snapshot = dashboard_server.RtpaMotionBackend.snapshot(backend)

        self.assertFalse(snapshot["motion"]["turntable"]["fault"])
        self.assertFalse(snapshot["motion"]["height"]["fault"])
        self.assertEqual(snapshot["motion"]["turntable"]["can_error_count"], 519)
        self.assertEqual(snapshot["motion"]["height"]["can_error_count"], 520)

    def test_rtpa_snapshot_never_attempts_failed_auto_clear(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = 1000
        backend._stepper_stale = False
        backend._gimbal_available = True
        backend._stepper_recovery_cooldown_ms = 0
        backend._stepper_recovery_failure_cooldown_ms = 5000
        backend._stepper_recovery_last_ms = {}
        clear_calls: list[int] = []
        old_monotonic_ms = dashboard_server.monotonic_ms

        def motor_state(motor: int, *, fault: bool = False) -> dict[str, int]:
            return {
                "motor": motor,
                "actual_mdeg": 0,
                "actual_linear_um": 0,
                "enabled": 1,
                "is_moving": 0,
                "homing": 0,
                "zero_valid": 1,
                "node_id": motor + 1,
                "last_result": 5 if fault else 0,
                "last_error": 5 if fault else 0,
                "can_error_count": 7 if fault else 0,
            }

        class FakeMotor:
            def status(self) -> dict[str, object]:
                return {
                    "heartbeat": 321,
                    "motors": [
                        motor_state(0),
                        motor_state(1, fault=True),
                    ],
                }

            def clear_error_axis(self, motor: int) -> None:
                clear_calls.append(motor)
                raise RuntimeError("rtpa_motor_clear_error_axis failed: 5")

            def gimbal_status(self) -> dict[str, object]:
                return {"available": False, "heartbeat": 0, "axes": []}

        try:
            dashboard_server.monotonic_ms = lambda: 1000
            backend._motor = FakeMotor()

            first = dashboard_server.RtpaMotionBackend.snapshot(backend)
            second = dashboard_server.RtpaMotionBackend.snapshot(backend)
        finally:
            dashboard_server.monotonic_ms = old_monotonic_ms

        self.assertEqual(clear_calls, [])
        self.assertTrue(first["motion"]["height"]["fault"])
        self.assertTrue(second["motion"]["height"]["fault"])
        self.assertFalse(any("auto-clear latched fault" in item["message"] for item in dashboard_server.event_log))

    def test_rtpa_auto_clear_pauses_while_any_stepper_axis_is_busy(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._stepper_recovery_cooldown_ms = 0
        backend._stepper_recovery_failure_cooldown_ms = 0
        backend._stepper_recovery_last_ms = {}
        backend._stepper_recovery_block_until_ms = {}
        clear_calls: list[int] = []

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                clear_calls.append(motor)

        backend._motor = FakeMotor()

        recovered = dashboard_server.RtpaMotionBackend._recover_latched_stepper_faults(
            backend,
            {
                "heartbeat": 123,
                "motors": [
                    {"motor": 0, "is_moving": 1, "homing": 0, "last_result": 0, "last_error": 0, "mks_status": 0},
                    {"motor": 1, "is_moving": 0, "homing": 0, "last_result": 5, "last_error": 5, "mks_status": 0},
                ],
            },
        )

        self.assertFalse(recovered)
        self.assertEqual(clear_calls, [])

    def test_rtpa_probe_stepper_axis_available_does_not_clear_when_read_pos_helper_missing(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        calls: list[int] = []

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                calls.append(motor)
                raise RuntimeError("rtpa_motor_clear_error_axis failed: 5")

        backend._motor = FakeMotor()

        ok, message = dashboard_server.RtpaMotionBackend._probe_stepper_axis_available(
            backend,
            "height",
            1,
            {
                "node_id": 2,
                "last_result": 5,
                "last_error": 5,
                "can_error_count": 3,
                "actual": 0.0,
                "target": 0.0,
            },
        )

        self.assertTrue(ok)
        self.assertEqual(message, "")
        self.assertEqual(calls, [])

    def test_rtpa_probe_stepper_axis_available_uses_read_position_before_clear(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def read_pos(self, motor: int) -> None:
                calls.append(("read-pos", motor))

            def clear_error_axis(self, motor: int) -> None:
                calls.append(("clear-axis", motor))
                raise RuntimeError("clear should not be used for availability probe")

        backend._motor = FakeMotor()

        ok, message = dashboard_server.RtpaMotionBackend._probe_stepper_axis_available(
            backend,
            "height",
            1,
            {"node_id": 2, "last_result": 5, "last_error": 1, "can_error_count": 99},
        )

        self.assertTrue(ok)
        self.assertEqual(message, "")
        self.assertEqual(calls, [("read-pos", 1)])

    def test_rtpa_home_axes_still_attempts_height_home_when_group_probe_fails(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False
        backend._stepper_recovery_cooldown_ms = 3000
        backend._stepper_recovery_failure_cooldown_ms = 15000
        backend._stepper_recovery_last_ms = {}
        backend._stepper_recovery_block_until_ms = {}

        calls: list[tuple[str, int]] = []
        heartbeat = {"value": 10}

        class FakeMotor:
            def status(self):
                heartbeat["value"] += 1
                return {
                    "heartbeat": heartbeat["value"],
                    "last_seq": 2,
                    "last_ack": 2,
                    "last_result": 0,
                    "last_error": 0,
                    "motors": [
                        {
                            "node_id": 1,
                            "enabled": 1,
                            "is_moving": 0,
                            "zero_valid": 0,
                            "last_result": 0,
                            "last_error": 0,
                            "mks_status": 0,
                            "can_error_count": 0,
                            "actual_mdeg": 0,
                        },
                        {
                            "node_id": 2,
                            "enabled": 1,
                            "is_moving": 0,
                            "zero_valid": 0,
                            "last_result": 0,
                            "last_error": 0,
                            "mks_status": 0,
                            "can_error_count": 0,
                            "actual_linear_um": 0,
                        },
                    ],
                }

            def gimbal_status(self):
                return {"available": False, "heartbeat": 0, "axes": []}

            def read_pos(self, motor: int) -> None:
                calls.append(("read-pos", motor))
                if motor == 1:
                    raise RuntimeError("rtpa_motor_read_pos failed: 5")

            def clear_error_axis(self, motor: int) -> None:
                calls.append(("clear-error-axis", motor))

            def home(self, motor: int, current_ma: int = 0, offset_counts: int = 0, timeout_ms: int = 0) -> None:
                calls.append(("home", motor))

            def set_zero(self, motor: int) -> None:
                calls.append(("set-zero", motor))

        backend._motor = FakeMotor()

        result = dashboard_server.RtpaMotionBackend.home_axes(backend, ("turntable", "height"))

        self.assertFalse(result["ok"])
        self.assertIn(("read-pos", 1), calls)
        self.assertNotIn(("set-zero", 1), calls)
        self.assertIn(("home", 1), calls)
        self.assertIn("height", result["failed_axes"])

    def test_rtpa_home_stepper_axis_stops_after_clear_fault_failure(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        calls: list[tuple[str, int]] = []
        old_event_log = list(dashboard_server.event_log)
        dashboard_server.event_log.clear()

        class FakeMotor:
            def clear_error_axis(self, motor: int) -> None:
                calls.append(("clear-error-axis", motor))
                raise RuntimeError("rtpa_motor_clear_error_axis failed: 5")

            def home(self, motor: int, current_ma: int = 0, offset_counts: int = 0, timeout_ms: int = 0) -> None:
                calls.append(("home", motor, offset_counts))

        backend._motor = FakeMotor()

        try:
            with self.assertRaisesRegex(RuntimeError, "home fault clear failed"):
                dashboard_server.RtpaMotionBackend._home_stepper_axis(backend, "height", 1)
        finally:
            dashboard_server.event_log[:] = old_event_log

        self.assertEqual(calls, [("clear-error-axis", 1)])

    def test_stepper_heartbeat_probe_accepts_recent_unchanged_heartbeat(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._last_stepper_heartbeat = 1234
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms()
        backend._stepper_stale = False

        class FreshMotor:
            def status(self):
                return {"heartbeat": 1234}

        backend._motor = FreshMotor()

        self.assertTrue(dashboard_server.RtpaMotionBackend._probe_stepper_heartbeat_live(backend))

    def test_rtpa_backend_rejects_control_when_heartbeat_stops(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets()
        backend._last_stepper_heartbeat = 1234
        backend._last_stepper_heartbeat_ms = dashboard_server.monotonic_ms() - 5000
        backend._stepper_stale = True
        backend._heartbeat_probe_ms = 1
        backend._heartbeat_probe_interval_ms = 1

        class StaleMotor:
            def status(self):
                return {
                    "heartbeat": 1234,
                    "motors": [
                        {"actual_mdeg": 0},
                        {"actual_linear_um": 0},
                    ],
                }

            def gimbal_status(self):
                return {
                    "axes": [
                        {"actual_mdeg": 0},
                        {"actual_mdeg": 0},
                    ],
                }

        backend._motor = StaleMotor()

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"turntable": 90.0})

        self.assertFalse(result["ok"])
        self.assertIn("heartbeat stopped", result["errors"][0])
        self.assertTrue(result["motion"]["turntable"]["fault"])


class DashboardRtThreadRuntimeTest(unittest.TestCase):
    def setUp(self) -> None:
        self._old_run = dashboard_server.subprocess.run

    def tearDown(self) -> None:
        dashboard_server.subprocess.run = self._old_run

    def test_read_rtthread_runtime_survives_probe_sigbus(self) -> None:
        class FakeCompleted:
            returncode = -7
            stdout = ""
            stderr = ""

        dashboard_server.subprocess.run = lambda *args, **kwargs: FakeCompleted()

        runtime = dashboard_server.read_rtthread_runtime()

        self.assertFalse(runtime["available"])
        self.assertIn("probe crashed", runtime["error"])


class RtThreadStepperFirmwareConfigTest(unittest.TestCase):
    def test_rk3588_board_iomux_config_keeps_can1_enabled(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "board" / "rk3588_evb1" / "iomux.c").read_text(encoding="utf-8")

        self.assertIn("rt_hw_iomux_config", source)
        self.assertIn("uart1_m1_iomux_config();", source)
        self.assertIn("uart3_m0_iomux_config();", source)
        self.assertIn("can1_m1_iomux_config();", source)

    def test_mks_clear_stall_rejects_status_zero(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_mks_servo_can.c").read_text(encoding="utf-8")

        clear_start = source.index("int rtpa_mks_servo_can_clear_stall")
        clear_end = source.index("static int rtpa_mks_servo_can_move_internal", clear_start)
        clear_fn = source[clear_start:clear_end]

        self.assertIn("status != 1U", clear_fn)
        self.assertIn("return -RT_ERROR", clear_fn)

    def test_linear_home_default_direction_matches_installed_slide(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_HOME_DIR    1U", source)
        self.assertIn("#define RTPA_MKS_AUTO_HOME_ON_BOOT RT_FALSE", source)

    def test_linear_home_blind_wait_covers_full_slide_travel(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_HOME_ASSUME_DONE_MS 30000U", source)
        self.assertIn("#define RTPA_MKS_LINEAR_HOME_TIMEOUT_MS 60000U", source)

    def test_linear_runtime_uses_verified_positive_command_and_feedback_directions(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_COMMAND_DIR_SIGN  1", source)
        self.assertIn("#define RTPA_MKS_LINEAR_FEEDBACK_DIR_SIGN 1", source)
        self.assertIn("rtpa_stepper_axis_command_dir_sign", source)
        self.assertIn("rtpa_stepper_axis_feedback_dir_sign", source)

    def test_linear_move_dispatch_does_not_require_immediate_mks_status_reply(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        move_start = source.index("static rt_uint32_t rtpa_stepper_move_counts_locked")
        move_end = source.index("static rt_uint32_t rtpa_stepper_home_locked", move_start)
        move_fn = source[move_start:move_end]

        self.assertIn("motor_id == RTPA_STEPPER_MOTOR_LINEAR", move_fn)
        self.assertIn("rtpa_mks_servo_can_move_start(&motor->cfg", move_fn)
        self.assertNotIn("rtpa_mks_servo_can_move_nowait", move_fn)
        self.assertIn("rtpa_mks_servo_can_move(&motor->cfg", move_fn)

    def test_linear_move_blind_wait_requires_verified_position_feedback(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_MOVE_ASSUME_MIN_MS", source)
        self.assertIn("static rt_uint32_t rtpa_stepper_linear_blind_wait_ms", source)

        update_start = source.index("static void rtpa_stepper_update_progress_locked")
        update_end = source.index("static rt_uint32_t rtpa_stepper_stop_locked", update_start)
        update_fn = source[update_start:update_end]
        self.assertIn("motor_id == RTPA_STEPPER_MOTOR_LINEAR", update_fn)
        self.assertIn("motor->linear_blind_move", update_fn)
        self.assertIn("linear verified move done", update_fn)
        self.assertIn("continue waiting for verified feedback", update_fn)
        self.assertIn("rtpa_stepper_finish_move_locked(motor_id)", update_fn)
        self.assertIn("linear blind move waiting", update_fn)
        tolerance_index = update_fn.index("if (delta <= tolerance)")
        self.assertLess(
            tolerance_index,
            update_fn.index("rtpa_stepper_finish_move_locked(motor_id)", tolerance_index),
        )
        self.assertNotIn(
            "actual_position_counts = motor->target_position_counts",
            update_fn,
        )

        move_start = source.index("static rt_uint32_t rtpa_stepper_move_counts_locked")
        move_end = source.index("static rt_uint32_t rtpa_stepper_home_locked", move_start)
        move_fn = source[move_start:move_end]
        self.assertIn("rtpa_stepper_linear_blind_wait_ms", move_fn)
        self.assertIn("motor->linear_blind_move = RT_TRUE;", move_fn)
        self.assertIn("motor->next_stall_watchdog_tick", move_fn)
        self.assertIn("motor->linear_blind_done_tick", move_fn)

    def test_mks_poll_and_retry_intervals_are_relaxed_by_10x(self) -> None:
        stepper_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")
        can_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_mks_servo_can.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_MOVE_POLL_MS       200U", stepper_source)
        self.assertIn("#define RTPA_MKS_HOME_FALLBACK_POLL_MS 50U", stepper_source)
        self.assertIn("#define RTPA_MKS_HOME_STATUS_POLL_MS 1000U", stepper_source)
        self.assertIn("#define RTPA_MKS_CAN_WRITE_RETRY_MS  100U", can_source)

    def test_mks_move_write_is_single_shot_when_tx_completion_is_uncertain(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_mks_servo_can.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_CAN_MOVE_WRITE_RETRIES 1U", source)
        self.assertIn("#define RTPA_MKS_CAN_HOME_WRITE_RETRIES 3U", source)

        retry_start = source.index("static rt_uint32_t rtpa_mks_write_retries_for_cmd")
        retry_end = source.index("static rt_uint32_t rtpa_mks_status_timeout_for_cmd", retry_start)
        retry_fn = source[retry_start:retry_end]
        self.assertIn("cmd == RTPA_MKS_CMD_HOME", retry_fn)
        self.assertIn("return RTPA_MKS_CAN_HOME_WRITE_RETRIES;", retry_fn)
        self.assertIn("return RTPA_MKS_CAN_MOVE_WRITE_RETRIES;", retry_fn)

        write_start = source.index("static int rtpa_mks_write_frame")
        write_end = source.index("static int rtpa_mks_read_frame", write_start)
        write_fn = source[write_start:write_end]
        self.assertIn("mks can motion write completion uncertain", write_fn)
        self.assertIn("return RT_EOK;", write_fn)
        self.assertLess(
            write_fn.index("mks can motion write completion uncertain"),
            write_fn.index("write-fail-recover"),
        )

    def test_gimbal_default_ids_match_linux_serial_assignment(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_abi.h").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_GIMBAL_DEFAULT_PAN_ID   (1U)", source)
        self.assertIn("#define RTPA_GIMBAL_DEFAULT_TILT_ID  (2U)", source)

    def test_rtthread_gimbal_does_not_fallback_tilt_to_id0(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        self.assertNotIn("axis->servo_id = 0U;", source)
        self.assertNotIn("fallback servo id", source)

    def test_rtthread_fsus_move_abs_uses_single_turn_angle_command(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_fsus_servo.c").read_text(encoding="utf-8")

        wrapper_start = source.index("int rtpa_fsus_servo_move_abs(")
        wrapper_end = source.index("int rtpa_fsus_servo_move_abs_velocity(", wrapper_start)
        wrapper = source[wrapper_start:wrapper_end]
        single_turn_start = source.index("static int fsus_move_angle_ex(")
        single_turn_end = source.index("static int fsus_move_angle(", single_turn_start)
        single_turn = source[single_turn_start:single_turn_end]
        normal_start = single_turn_end
        normal_end = source.index("static int fsus_move_angle_velocity(", normal_start)
        normal = source[normal_start:normal_end]

        self.assertIn("ret = fsus_move_angle(servo_id, target_mdeg, interval_ms, power_mw);", wrapper)
        self.assertIn("FSUS_CMD_SET_ANGLE", single_turn)
        self.assertIn("rt_uint8_t payload[7]", single_turn)
        self.assertIn("allow_during_estop", single_turn)
        self.assertIn("RT_FALSE", normal)

    def test_rtthread_gimbal_has_raw_id_scan_command(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        scan_start = source.index("static int gimbal_scanid")
        scan_end = source.index("MSH_CMD_EXPORT(gimbal_scanid", scan_start)
        scan_fn = source[scan_start:scan_end]

        self.assertIn("for (id = start_id; id <= end_id; id++)", scan_fn)
        self.assertIn("rtpa_fsus_servo_ping((rt_uint8_t)id, &online)", scan_fn)
        self.assertIn("gimbal_scanid: hit id=%u", scan_fn)
        self.assertIn("gimbal_scanid: total=%u", scan_fn)
        self.assertIn("static int gimbal_pingid", source)
        self.assertIn("MSH_CMD_EXPORT(gimbal_pingid", source)

    def test_rtthread_gimbal_polls_idle_axes_for_status_detection(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        poll_start = source.index("void rtpa_gimbal_poll")
        poll_end = source.index("void rtpa_gimbal_dump", poll_start)
        poll_fn = source[poll_start:poll_end]

        self.assertIn("#define RTPA_GIMBAL_IDLE_QUERY_MS", source)
        self.assertIn("rt_uint32_t query_ms;", source)
        self.assertIn("query_ms = (axis->moving ||", source)
        self.assertIn("rtpa_gimbal_query_axis_locked(i, RT_FALSE);\n\n        if (g_axes[i].moving ||", poll_fn)

    def test_rtthread_gimbal_uses_half_degree_outer_settle_loop(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        poll_start = source.index("void rtpa_gimbal_poll")
        poll_end = source.index("void rtpa_gimbal_dump", poll_start)
        poll_fn = source[poll_start:poll_end]

        self.assertIn("#define RTPA_GIMBAL_TOL_MDEG            500", source)
        self.assertIn("#define RTPA_GIMBAL_STABLE_SAMPLES     3U", source)
        self.assertIn("#define RTPA_GIMBAL_SETTLE_RETRY_LIMIT 3U", source)
        self.assertIn("settle_ok_count", source)
        self.assertIn("settle_retry_count", source)
        self.assertIn("settle_check_tick", source)
        self.assertIn("rtpa_gimbal_issue_target_locked", source)
        self.assertIn("gimbal settle retry", source)
        self.assertIn("g_axes[i].settle_ok_count++", poll_fn)
        self.assertIn("g_axes[i].settle_ok_count >= RTPA_GIMBAL_STABLE_SAMPLES", poll_fn)
        self.assertIn("g_axes[i].settle_retry_count < RTPA_GIMBAL_SETTLE_RETRY_LIMIT", poll_fn)

    def test_rtthread_gimbal_rejects_new_target_while_axis_pending_without_faulting(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        start_fn = source[
            source.index("static rt_uint32_t rtpa_gimbal_start_locked"):
            source.index("static rt_uint32_t rtpa_gimbal_resume_locked")
        ]

        self.assertIn("RTPA_GIMBAL_RESULT_BUSY", start_fn)
        self.assertIn("RTPA_GIMBAL_AXIS_FLAG_TARGET_PENDING", start_fn)
        busy_guard = start_fn.index("RTPA_GIMBAL_RESULT_BUSY")
        force_query = start_fn.index("rtpa_gimbal_query_axis_locked(axis_id, RT_TRUE)")
        self.assertLess(busy_guard, force_query)

    def test_rtthread_gimbal_rearms_idle_hold_when_position_drifts_outside_tolerance(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        poll_start = source.index("void rtpa_gimbal_poll")
        poll_end = source.index("void rtpa_gimbal_dump", poll_start)
        poll_fn = source[poll_start:poll_end]

        self.assertIn("gimbal idle hold retry", poll_fn)
        self.assertIn("RTPA_GIMBAL_IDLE_HOLD_MS", source)
        self.assertIn("rtpa_gimbal_issue_target_locked(i, RT_FALSE)", poll_fn)

    def test_dashboard_gimbal_moves_do_not_auto_clear_faults_or_log_busy_as_error(self) -> None:
        source = (DASHBOARD_ROOT / "dashboard_server.py").read_text(encoding="utf-8")

        dispatch_start = source.index("    def _dispatch_gimbal_axis(")
        dispatch_end = source.index("    def move_turntable_relative", dispatch_start)
        dispatch_fn = source[dispatch_start:dispatch_end]
        self.assertNotIn("gimbal_clear_error(axis)", dispatch_fn)

        skip_start = source.index("            def skip_busy(axis: str) -> bool:")
        skip_end = source.index("            def skip_safety(axis: str) -> bool:", skip_start)
        skip_fn = source[skip_start:skip_end]
        self.assertIn("warnings.append", skip_fn)
        self.assertNotIn("errors.append", skip_fn)

    def test_low_height_descent_rejects_any_negative_tilt(self) -> None:
        dashboard_source = (DASHBOARD_ROOT / "dashboard_server.py").read_text(encoding="utf-8")
        stepper_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("tilt_actual < GIMBAL_SAFE_TILT_MIN_DEG", dashboard_source)
        self.assertIn("tilt->actual_mdeg < RTPA_MKS_SAFE_TILT_MIN_MDEG", stepper_source)
        self.assertNotIn("RTPA_MKS_SAFE_TILT_TOL_MDEG", stepper_source)

    def test_rtthread_gimbal_offline_and_angle_query_timeouts_are_bounded(self) -> None:
        gimbal_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")
        fsus_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_fsus_servo.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_GIMBAL_OFFLINE_QUERY_MS    5000U", gimbal_source)
        self.assertIn("#define RTPA_FSUS_ANGLE_TIMEOUT_MS    200U", fsus_source)

        query_start = fsus_source.index("static int fsus_query_angle(")
        query_end = fsus_source.index("static int fsus_query_angle_mturn", query_start)
        query_fn = fsus_source[query_start:query_end]
        self.assertIn("fsus_exchange_locked_ex", query_fn)
        self.assertIn("RTPA_FSUS_ANGLE_TIMEOUT_MS", query_fn)
        self.assertIn("RT_TRUE", query_fn)

        angle_cmd_start = gimbal_source.index("static int gimbal_angle")
        angle_cmd_end = gimbal_source.index("MSH_CMD_EXPORT(gimbal_angle", angle_cmd_start)
        angle_cmd = gimbal_source[angle_cmd_start:angle_cmd_end]
        self.assertIn("ret_angle=", angle_cmd)
        self.assertIn("ret_mturn=", angle_cmd)
        self.assertIn("rtpa_gimbal_print_mdeg(angle_mdeg)", angle_cmd)
        self.assertIn("g_axes[axis].actual_mdeg = angle_mdeg", angle_cmd)

    def test_rtthread_gimbal_has_raw_id_set_command(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        setid_start = source.index("static int gimbal_setid_raw")
        setid_end = source.index("MSH_CMD_EXPORT(gimbal_setid_raw", setid_start)
        setid_fn = source[setid_start:setid_end]

        self.assertIn("rtpa_fsus_servo_set_servo_id((rt_uint8_t)current_id, (rt_uint8_t)new_id)", setid_fn)
        self.assertIn("rtpa_fsus_servo_ping((rt_uint8_t)new_id, &new_online)", setid_fn)
        self.assertIn("gimbal_setid_raw: id %u -> %u ret=%d new_online=%u old_online=%u estop=%u", setid_fn)

    def test_linear_software_limit_runs_before_move_dispatch(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_LIMIT_MAX_UM 399000LL", source)
        self.assertIn("static rt_uint32_t rtpa_stepper_apply_linear_limit_locked", source)
        move_start = source.index("static rt_uint32_t rtpa_stepper_move_counts_locked")
        move_end = source.index("static rt_uint32_t rtpa_stepper_home_locked", move_start)
        move_fn = source[move_start:move_end]

        self.assertIn("rtpa_stepper_apply_linear_limit_locked", move_fn)
        limit_start = source.index("static rt_uint32_t rtpa_stepper_apply_linear_limit_locked")
        limit_end = source.index("static void rtpa_stepper_status_write", limit_start)
        limit_fn = source[limit_start:limit_end]

        self.assertIn("return rtpa_stepper_home_locked(&home_cmd);", limit_fn)

    def test_linux_home_uses_unspecified_direction_sentinel(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "tools" / "rtpa_motor.c").read_text(encoding="utf-8")

        home_start = source.index("int rtpa_motor_home")
        home_end = source.index("static int move_axis", home_start)
        home_fn = source[home_start:home_end]

        self.assertIn("req.accel = UINT32_MAX;", home_fn)

    def test_linux_stepper_send_cmd_honors_per_command_timeout(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "tools" / "rtpa_motor.c").read_text(encoding="utf-8")

        send_start = source.index("static int send_cmd")
        send_end = source.index("static int send_gimbal_cmd", send_start)
        send_fn = source[send_start:send_end]

        self.assertIn("uint32_t timeout_ms = ctx->timeout_ms;", send_fn)
        self.assertIn("if (src->timeout_ms != 0U)", send_fn)
        self.assertIn("timeout_ms = src->timeout_ms;", send_fn)
        self.assertIn("wait_ack(block, seq, timeout_ms)", send_fn)

    def test_linear_home_completion_rearms_driver_before_success(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("static rt_bool_t rtpa_stepper_complete_linear_home_locked", source)
        blind_wait = source.index("blind wait done, verify driver before success")
        complete_call = source.index("rtpa_stepper_complete_linear_home_locked(motor_id)", blind_wait)
        finish_call = source.index("rtpa_stepper_finish_home_locked(motor_id)", blind_wait)
        fail_call = source.index("rtpa_stepper_fail_motion_locked(motor_id", blind_wait)

        self.assertLess(complete_call, finish_call)
        self.assertLess(complete_call, fail_call)

    def test_linear_home_completion_does_not_soft_reboot_after_successful_home(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        complete_start = source.index("static rt_bool_t rtpa_stepper_complete_linear_home_locked(rt_uint32_t motor_id)\n{")
        complete_end = source.index("static rt_bool_t rtpa_stepper_recover_driver_locked", complete_start)
        complete_fn = source[complete_start:complete_end]

        self.assertNotIn("rtpa_stepper_reboot_driver_locked", complete_fn)
        self.assertIn("rtpa_stepper_confirm_linear_zero_locked", complete_fn)

    def test_failed_homing_clears_zero_valid_state(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        fail_start = source.index("static void rtpa_stepper_fail_motion_locked(rt_uint32_t motor_id, rt_uint32_t error)\n{")
        fail_end = source.index("static void rtpa_stepper_clear_home_fallback_locked", fail_start)
        fail_fn = source[fail_start:fail_end]

        self.assertIn("was_homing", fail_fn)
        self.assertIn("motor->zero_valid = RT_FALSE;", fail_fn)

    def test_mks_recovery_uses_soft_reboot_after_no_response(self) -> None:
        stepper_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")
        can_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_mks_servo_can.c").read_text(encoding="utf-8")

        recover_start = stepper_source.index("static rt_bool_t rtpa_stepper_recover_driver_locked")
        recover_end = stepper_source.index("static rt_uint32_t rtpa_stepper_probe_driver_error_locked", recover_start)
        recover_fn = stepper_source[recover_start:recover_end]

        self.assertIn("#define RTPA_MKS_CMD_REBOOT          0x41U", can_source)
        self.assertIn("int rtpa_mks_servo_can_reboot", can_source)
        self.assertIn("rtpa_stepper_reboot_driver_locked(motor_id", recover_fn)

    def test_linear_home_does_not_reboot_driver_before_gohome(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        home_start = source.index(
            "static rt_uint32_t rtpa_stepper_home_locked(const struct rtpa_stepper_cmd *cmd)\n{"
        )
        home_end = source.index("static rt_uint32_t rtpa_stepper_set_zero_locked", home_start)
        home_fn = source[home_start:home_end]
        params_call = home_fn.index("rtpa_mks_servo_can_set_home_params")
        home_call = home_fn.index("rtpa_mks_servo_can_home")
        self.assertNotIn("rtpa_mks_servo_can_reboot", home_fn)
        self.assertLess(params_call, home_call)

    def test_reboot_driver_clears_stall_before_soft_reboot(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        helper_start = source.index("static rt_bool_t rtpa_stepper_reboot_driver_locked(rt_uint32_t motor_id, const char *reason)\n{")
        helper_end = source.index("static rt_bool_t rtpa_stepper_confirm_linear_zero_locked", helper_start)
        helper_fn = source[helper_start:helper_end]

        self.assertIn("rtpa_mks_servo_can_clear_stall(&motor->cfg)", helper_fn)
        clear_call = helper_fn.index("rtpa_mks_servo_can_clear_stall(&motor->cfg)")
        reboot_call = helper_fn.index("rtpa_mks_servo_can_reboot(&motor->cfg)")
        self.assertLess(clear_call, reboot_call)

    def test_linear_home_has_no_unconditional_soft_reboot_path(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        home_start = source.index(
            "static rt_uint32_t rtpa_stepper_home_locked(const struct rtpa_stepper_cmd *cmd)\n{"
        )
        home_end = source.index("static rt_uint32_t rtpa_stepper_set_zero_locked", home_start)
        home_fn = source[home_start:home_end]

        self.assertNotIn("rtpa_stepper_reboot_driver_locked", home_fn)
        self.assertNotIn("rtpa_mks_servo_can_reboot", home_fn)
        self.assertIn("rtpa_mks_servo_can_home", home_fn)

    def test_mks_reply_mode_is_restored_before_motion_prepare(self) -> None:
        stepper_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")
        can_source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_mks_servo_can.c").read_text(encoding="utf-8")

        prepare_start = stepper_source.index("static rt_uint32_t rtpa_stepper_prepare_motor_locked_ex")
        probe_call = stepper_source.index("rtpa_stepper_probe_driver_error_locked", prepare_start)
        reply_call = stepper_source.index("rtpa_mks_servo_can_set_reply_mode", prepare_start)

        self.assertIn("#define RTPA_MKS_CMD_REPLY_MODE      0x8CU", can_source)
        self.assertIn("int rtpa_mks_servo_can_set_reply_mode", can_source)
        self.assertLess(reply_call, probe_call)

    def test_turntable_home_short_circuits_before_can_prepare(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")
        home_start = source.index("static rt_uint32_t rtpa_stepper_home_locked")
        turntable_guard = source.index("cmd->motor == RTPA_STEPPER_MOTOR_TURNTABLE", home_start)
        prepare_call = source.index("rtpa_stepper_prepare_motor_locked_ex(cmd->motor", home_start)

        self.assertLess(turntable_guard, prepare_call)


class CameraStatusMonitorTest(unittest.TestCase):
    def setUp(self) -> None:
        self._old_stream_status = dashboard_server.read_xtion_stream_status
        self._old_event_log = list(dashboard_server.event_log)
        dashboard_server.event_log.clear()

    def tearDown(self) -> None:
        dashboard_server.read_xtion_stream_status = self._old_stream_status
        dashboard_server.event_log[:] = self._old_event_log

    def test_restarts_stream_after_repeated_offline_checks_and_respects_cooldown(self) -> None:
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        restarts: list[str] = []

        monitor = dashboard_server.CameraStatusMonitor(
            failure_limit=3,
            restart_cooldown_ms=60000,
            process_running_fn=lambda: False,
            restart_fn=lambda reason, status: restarts.append(reason) or {"ok": True, "message": "started"},
        )

        first = monitor.poll()
        second = monitor.poll()
        third = monitor.poll()
        fourth = monitor.poll()

        self.assertEqual(first["recovery"]["failure_count"], 1)
        self.assertEqual(second["recovery"]["failure_count"], 2)
        self.assertEqual(third["recovery"]["failure_count"], 0)
        self.assertEqual(third["recovery"]["restart_attempts"], 1)
        self.assertEqual(third["recovery"]["last_restart_command_ok"], True)
        self.assertEqual(third["recovery"]["last_restart_ok"], False)
        self.assertIn("waiting for RGB/Depth frames", third["recovery"]["last_restart_message"])
        self.assertEqual(fourth["recovery"]["restart_attempts"], 1)
        self.assertEqual(fourth["recovery"]["failure_count"], 1)
        self.assertEqual(restarts, ["8080 status.json unavailable"])

    def test_offline_stream_does_not_restart_while_four_angle_capture_owns_camera(self) -> None:
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        restarts: list[str] = []
        old_capture_service = dashboard_server.capture_service

        class BusyCaptureService:
            @staticmethod
            def status() -> dict[str, object]:
                return {"busy": True, "state": "running"}

        dashboard_server.capture_service = BusyCaptureService()
        try:
            monitor = dashboard_server.CameraStatusMonitor(
                failure_limit=1,
                restart_cooldown_ms=0,
                process_running_fn=lambda: False,
                restart_fn=lambda reason, status: restarts.append(reason) or {"ok": True},
            )
            status = monitor.poll()
        finally:
            dashboard_server.capture_service = old_capture_service

        self.assertEqual(status["state"], "offline")
        self.assertEqual(status["recovery"]["failure_count"], 0)
        self.assertEqual(status["recovery"]["restart_attempts"], 0)
        self.assertEqual(restarts, [])

    def test_offline_status_restarts_even_while_stale_service_process_is_running(self) -> None:
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {}
        restarts: list[str] = []
        monitor = dashboard_server.CameraStatusMonitor(
            failure_limit=1,
            restart_cooldown_ms=60000,
            process_running_fn=lambda: True,
            restart_fn=lambda reason, status: restarts.append(reason) or {"ok": True, "message": "started"},
        )

        first = monitor.poll()
        second = monitor.poll()

        self.assertEqual(first["state"], "offline")
        self.assertTrue(first["process_running"])
        self.assertEqual(first["recovery"]["restart_attempts"], 1)
        self.assertEqual(second["recovery"]["restart_attempts"], 1)
        self.assertEqual(restarts, ["8080 status.json unavailable"])

    def test_restart_is_only_confirmed_after_frame_counters_become_live(self) -> None:
        samples = iter(
            [
                {},
                {
                    "frame_count": 10,
                    "fps": 30.0,
                    "depth_frame_count": 10,
                    "depth_fps": 30.0,
                },
            ]
        )
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: next(samples)
        monitor = dashboard_server.CameraStatusMonitor(
            failure_limit=1,
            restart_cooldown_ms=0,
            restart_fn=lambda reason, status: {"ok": True, "message": "process started"},
        )

        restarting = monitor.poll()
        recovered = monitor.poll()

        self.assertFalse(restarting["recovery"]["last_restart_ok"])
        self.assertTrue(restarting["recovery"]["last_restart_command_ok"])
        self.assertEqual(recovered["state"], "online")
        self.assertTrue(recovered["recovery"]["last_restart_ok"])
        self.assertIn("frame counters active", recovered["recovery"]["last_restart_message"])

    def test_rgb_only_degraded_stream_restarts_after_failure_limit(self) -> None:
        samples = iter(
            [
                {
                    "frame_count": 10,
                    "fps": 30.0,
                    "depth_frame_count": 0,
                    "depth_fps": 0.0,
                },
                {
                    "frame_count": 11,
                    "fps": 30.0,
                    "depth_frame_count": 0,
                    "depth_fps": 0.0,
                },
                {
                    "frame_count": 12,
                    "fps": 30.0,
                    "depth_frame_count": 0,
                    "depth_fps": 0.0,
                },
            ]
        )
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: next(samples)
        restarts: list[str] = []
        monitor = dashboard_server.CameraStatusMonitor(
            failure_limit=2,
            restart_cooldown_ms=0,
            restart_fn=lambda reason, status: restarts.append(reason) or {"ok": True, "message": "process started"},
        )

        first = monitor.poll()
        second = monitor.poll()
        third = monitor.poll()

        self.assertEqual(first["state"], "degraded")
        self.assertFalse(first["online"])
        self.assertTrue(first["rgb_live"])
        self.assertFalse(first["depth_live"])
        self.assertIn("Depth", first["reason"])
        self.assertEqual(second["state"], "degraded")
        self.assertEqual(third["state"], "degraded")
        self.assertEqual(second["recovery"]["restart_attempts"], 1)
        self.assertEqual(third["recovery"]["failure_count"], 1)
        self.assertEqual(third["recovery"]["restart_attempts"], 1)
        self.assertEqual(restarts, ["RGB frame counter active; Depth frame counter stopped"])

    def test_both_stalled_streams_restart_after_failure_limit(self) -> None:
        now_ms = [1000]
        old_monotonic_ms = dashboard_server.monotonic_ms
        dashboard_server.monotonic_ms = lambda: now_ms[0]
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {
            "frame_count": 20,
            "fps": 30.0,
            "depth_frame_count": 10,
            "depth_fps": 30.0,
        }
        restarts: list[str] = []
        try:
            monitor = dashboard_server.CameraStatusMonitor(
                stale_ms=100,
                failure_limit=2,
                restart_cooldown_ms=60000,
                restart_fn=lambda reason, status: restarts.append(reason) or {"ok": True, "message": "process started"},
            )

            live = monitor.poll()
            now_ms[0] = 1200
            first_stale = monitor.poll()
            second_stale = monitor.poll()
            third_stale = monitor.poll()
        finally:
            dashboard_server.monotonic_ms = old_monotonic_ms

        self.assertEqual(live["state"], "online")
        self.assertEqual(first_stale["state"], "stale")
        self.assertEqual(first_stale["recovery"]["failure_count"], 1)
        self.assertEqual(second_stale["recovery"]["restart_attempts"], 1)
        self.assertEqual(third_stale["recovery"]["restart_attempts"], 1)
        self.assertEqual(len(restarts), 1)

    def test_camera_error_details_are_written_into_event_log(self) -> None:
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {
            "backend": "cpp-rga-mpp",
            "error": "OpenNI device read failed",
            "last_error": "depth frame timeout",
            "fps": 0.0,
            "frame_count": 0,
            "depth_frame_count": 0,
        }

        monitor = dashboard_server.CameraStatusMonitor()
        status = monitor.poll()

        self.assertEqual(status["state"], "stale")
        self.assertIn("OpenNI device read failed", status["reason"])
        self.assertIn("depth frame timeout", status["reason"])
        self.assertTrue(any("OpenNI device read failed" in item["message"] for item in dashboard_server.event_log))

    def test_depth_readframe_error_is_visible_in_degraded_reason(self) -> None:
        dashboard_server.read_xtion_stream_status = lambda timeout=0.35: {
            "backend": "cpp-rga-mpp",
            "frame_count": 10,
            "fps": 30.0,
            "depth_frame_count": 0,
            "depth_fps": 0.0,
            "depth_state": "read_error",
            "depth_last_status": 1,
            "depth_read_error_count": 10,
            "depth_last_error": "depth readFrame failed status=1: USB transfer failed",
        }

        monitor = dashboard_server.CameraStatusMonitor(restart_fn=None)
        status = monitor.poll()

        self.assertEqual(status["state"], "degraded")
        self.assertIn("depth readFrame failed status=1", status["reason"])


class DashboardVisionRoiTest(unittest.TestCase):
    def tearDown(self) -> None:
        dashboard_server._vision_roi_cache.clear()
        dashboard_server._vision_roi_cache.update({"key": None, "roi": None})

    def test_roi_calibration_applies_offset_and_expansion_within_image_bounds(self) -> None:
        old_offset_x = getattr(dashboard_server, "VISION_ROI_OFFSET_X_PX", 0)
        old_offset_y = getattr(dashboard_server, "VISION_ROI_OFFSET_Y_PX", 0)
        old_expand = getattr(dashboard_server, "VISION_ROI_EXPAND_PX", 0)
        dashboard_server.VISION_ROI_OFFSET_X_PX = 12
        dashboard_server.VISION_ROI_OFFSET_Y_PX = -8
        dashboard_server.VISION_ROI_EXPAND_PX = 6
        try:
            roi = dashboard_server._apply_vision_roi_calibration(
                {
                    "visible": True,
                    "source": "unit",
                    "x": 4,
                    "y": 10,
                    "w": 80,
                    "h": 60,
                    "image_width": 100,
                    "image_height": 90,
                    "confidence": 0.8,
                }
            )
        finally:
            dashboard_server.VISION_ROI_OFFSET_X_PX = old_offset_x
            dashboard_server.VISION_ROI_OFFSET_Y_PX = old_offset_y
            dashboard_server.VISION_ROI_EXPAND_PX = old_expand

        self.assertEqual(roi["x"], 10)
        self.assertEqual(roi["y"], 0)
        self.assertEqual(roi["w"], 90)
        self.assertEqual(roi["h"], 72)
        self.assertEqual(roi["calibration"]["offset_x_px"], 12)
        self.assertEqual(roi["calibration"]["offset_y_px"], -8)
        self.assertEqual(roi["calibration"]["expand_px"], 6)

    def test_rgb_turntable_roi_prefers_dark_round_disk_over_edge_background(self) -> None:
        width, height = 640, 480
        pixels = bytearray([116, 126, 105] * width * height)

        def put_pixel(x: int, y: int, color: tuple[int, int, int]) -> None:
            offset = (y * width + x) * 3
            pixels[offset:offset + 3] = bytes(color)

        def fill_rect(x0: int, y0: int, x1: int, y1: int, color: tuple[int, int, int]) -> None:
            for y in range(max(0, y0), min(height, y1 + 1)):
                for x in range(max(0, x0), min(width, x1 + 1)):
                    put_pixel(x, y, color)

        fill_rect(430, 0, 639, 360, (26, 25, 25))
        fill_rect(0, 280, 175, 479, (54, 54, 54))
        cx, cy, radius = 275, 305, 130
        for y in range(cy - radius, cy + radius + 1):
            for x in range(cx - radius, cx + radius + 1):
                if (x - cx) * (x - cx) + (y - cy) * (y - cy) <= radius * radius:
                    put_pixel(x, y, (18, 20, 19))
        fill_rect(230, 380, 320, 479, (18, 20, 19))
        fill_rect(260, 160, 285, 190, (150, 150, 150))

        class FakeRgbImage:
            size = (width, height)

            def tobytes(self) -> bytes:
                return bytes(pixels)

        image = FakeRgbImage()

        roi = dashboard_server._estimate_turntable_roi_from_rgb_image(image, ("unit", 1), "unit-rgb")

        self.assertTrue(roi["visible"])
        self.assertEqual(roi["source"], "unit-rgb")
        self.assertLessEqual(roi["x"], 145)
        self.assertLessEqual(roi["y"], 175)
        self.assertGreaterEqual(roi["x"] + roi["w"], 405)
        self.assertGreaterEqual(roi["y"] + roi["h"], 435)
        self.assertLess(roi["x"], 220)
        self.assertLess(roi["w"], 360)

    def test_live_rgb_roi_reuses_recent_cache_across_frame_counter_changes(self) -> None:
        cached_roi = {
            "visible": False,
            "source": "live-rgb-turntable",
            "reason": "turntable disk not found",
            "x": 0,
            "y": 0,
            "w": 0,
            "h": 0,
            "image_width": 640,
            "image_height": 480,
            "confidence": 0.0,
            "updated_at": "cached",
        }
        dashboard_server._vision_roi_cache.update(
            {
                "key": ("live-rgb-turntable", 100),
                "roi": cached_roi,
                "cached_at_ms": dashboard_server.monotonic_ms(),
                "live_source": "live-rgb-turntable",
            }
        )

        old_urlopen = dashboard_server.urlopen
        dashboard_server.urlopen = lambda *args, **kwargs: (_ for _ in ()).throw(AssertionError("must not fetch a new live frame"))
        try:
            roi = dashboard_server.estimate_turntable_roi(
                Path("missing-rgb.png"),
                Path("missing-depth.png"),
                {"rgb_live": True, "raw": {"frame_count": 101}},
            )
        finally:
            dashboard_server.urlopen = old_urlopen

        self.assertEqual(roi, cached_roi)


class DashboardStaticShellTest(unittest.TestCase):
    def test_busy_action_is_not_rendered_as_a_new_accepted_command(self) -> None:
        js = (Path(__file__).resolve().parents[1] / "static" / "app.js").read_text(encoding="utf-8")
        message_start = js.index("function actionResultMessage(action, result)")
        message_end = js.index("function actionErrorDetail(result)", message_start)
        message_fn = js[message_start:message_end]
        event_start = js.index("function actionResultEvent(label, result)")
        event_end = js.index("function axisIsFaulted(axis)", event_start)
        event_fn = js[event_start:event_end]
        post_start = js.index("async function postAction(action)")
        post_end = js.index("async function postControl()", post_start)
        post_fn = js[post_start:post_end]

        self.assertIn('if (resultState === "busy")', message_fn)
        self.assertLess(message_fn.index('if (resultState === "busy")'), message_fn.index("if (result.background"))
        self.assertIn('if (resultState === "busy")', event_fn)
        self.assertNotIn('rememberUiEvent(`${label}：开始执行`', post_fn)

    def test_busy_rejection_is_rendered_as_busy_even_when_ok_is_false(self) -> None:
        js = (Path(__file__).resolve().parents[1] / "static" / "app.js").read_text(encoding="utf-8")
        state_start = js.index("function actionResultState(result)")
        state_end = js.index("function actionResultEvent(label, result)", state_start)
        state_fn = js[state_start:state_end]

        self.assertIn('String(result?.state || "").toLowerCase() === "busy"', state_fn)
        self.assertLess(
            state_fn.index('String(result?.state || "").toLowerCase() === "busy"'),
            state_fn.index("result.ok === false"),
        )

    def test_action_feedback_separates_acceptance_from_arrival(self) -> None:
        js = (Path(__file__).resolve().parents[1] / "static" / "app.js").read_text(encoding="utf-8")
        message_start = js.index("function actionResultMessage(action, result)")
        message_end = js.index("function actionErrorDetail(result)", message_start)
        message_fn = js[message_start:message_end]
        event_start = js.index("function actionResultEvent(label, result)")
        event_end = js.index("function axisIsFaulted(axis)", event_start)
        event_fn = js[event_start:event_end]

        self.assertIn("已接受，运动中", message_fn)
        self.assertIn("到位完成", message_fn)
        self.assertIn("已接受，运动中", event_fn)
        self.assertIn("到位完成", event_fn)

    def test_unavailable_measurements_render_as_dash_instead_of_zero(self) -> None:
        js = (Path(__file__).resolve().parents[1] / "static" / "app.js").read_text(encoding="utf-8")
        fmt_start = js.index("function fmt(value, digits = 1)")
        fmt_end = js.index("function fmtPercent", fmt_start)
        fmt_fn = js[fmt_start:fmt_end]
        result_start = js.index("function fmtResult(value, digits = 1)")
        result_end = js.index("function resultStatusLabel", result_start)
        result_fn = js[result_start:result_end]

        self.assertIn('if (value == null || value === "") return "--";', fmt_fn)
        self.assertIn('if (value == null || value === "") return "--";', result_fn)

    def test_msh_linkage_busy_is_rendered_as_warning_not_error(self) -> None:
        js = (DASHBOARD_ROOT / "static" / "app.js").read_text(encoding="utf-8")
        start = js.index("async function postMshCommand(command")
        end = js.index("async function postAction(action)", start)
        post_msh = js[start:end]

        self.assertIn('if (String(result.state || "").toLowerCase() === "busy")', post_msh)
        self.assertIn('setMshState("联动忙", "busy")', post_msh)
        self.assertIn('rememberUiEvent(`MSH 已阻断：${trimmed}`, "warn")', post_msh)

    def test_index_shell_exposes_sidebar_and_center_title_hooks(self) -> None:
        html = (DASHBOARD_ROOT / "static" / "index.html").read_text(encoding="utf-8")
        js = (DASHBOARD_ROOT / "static" / "app.js").read_text(encoding="utf-8")
        css = (DASHBOARD_ROOT / "static" / "style.css").read_text(encoding="utf-8")
        server_source = (DASHBOARD_ROOT / "dashboard_server.py").read_text(encoding="utf-8")

        self.assertIn('id="sidebar"', html)
        self.assertIn('id="sidebar-toggle"', html)
        self.assertIn('class="topbar-title"', html)
        self.assertIn('id="vision-rgb"', html)
        self.assertIn('id="vision-depth"', html)
        self.assertIn('id="vision-capture-indicator"', html)
        self.assertIn('id="vision-capture-dots"', html)
        self.assertLess(html.index('class="scan-stage vision-stage"'), html.index('class="focus-copy"'))
        self.assertIn('class="system-quick"', html)
        self.assertIn('class="quick-gauge"', html)
        self.assertIn('class="gauge-ring"', html)
        self.assertIn('class="focus-metrics"', html)
        self.assertIn('class="focus-motion-control"', html)
        self.assertIn('class="motion-head-actions"', html)
        self.assertIn('id="action-feedback"', html)
        self.assertIn('class="motion-flow-bar"', html)
        self.assertIn("captureActivityDots", js)
        self.assertIn("renderVisionCaptureIndicator", js)
        self.assertIn("数据采集中", js)
        self.assertIn("function captureConnectionLabel", js)
        self.assertIn("updateConnectionCaptureDots", js)
        self.assertIn("captureConnectionLabel(latestStatus)", js)
        self.assertIn(".vision-capture-indicator", css)
        self.assertLess(html.index('class="focus-copy"'), html.index('class="focus-metrics"'))
        self.assertLess(html.index('class="focus-metrics"'), html.index('class="focus-motion-control"'))
        self.assertLess(html.index('id="dim-x"'), html.index('class="console-grid"'))
        self.assertLess(html.index('id="status-shell"'), html.index('id="pan-angle"'))
        self.assertLess(html.index('id="pan-angle"'), html.index('id="settings-shell"'))
        self.assertLess(html.index('class="motion-head-actions"'), html.index('class="motion-flow-bar"'))
        self.assertIn('id="settings-shell"', html)
        self.assertIn('class="settings-board"', html)
        self.assertIn('class="theme-option"', html)
        self.assertIn('class="background-option"', html)
        self.assertIn('class="scale-option"', html)
        self.assertIn('id="scale-slider"', html)
        self.assertIn('min="100"', html)
        self.assertIn('max="1000"', html)
        self.assertIn('step="1"', html)
        self.assertIn('id="scale-slider-bubble"', html)
        self.assertIn('class="scale-slider-bubble"', html)
        self.assertIn('id="reset-settings"', html)
        self.assertIn('id="active-background-label"', html)
        for quick_scale in ("100%", "125%", "150%", "175%", "200%"):
            self.assertIn(f">{quick_scale}</button>", html)
        for control_id in (
            "realtime-follow",
            "apply-control",
            "reset-control",
            "pan-angle",
            "pan-value",
            "tilt-angle",
            "tilt-value",
            "turntable-angle",
            "turntable-value",
            "height-mm",
            "height-value",
        ):
            self.assertEqual(html.count(f'id="{control_id}"'), 1)
        self.assertIn('data-action="home"', html)
        self.assertIn('data-action="scan-4"', html)
        self.assertIn('data-action="merge-ply"', html)
        self.assertIn('data-action="measure-refresh"', html)
        self.assertIn('data-action="events-clear"', html)
        self.assertIn("清空", html)
        self.assertIn('"events-clear"', js)
        self.assertLess(html.index('data-action="height-home"'), html.index('data-action="height-up-25"'))
        self.assertLess(html.index('data-action="height-up-100"'), html.index('data-action="height-down-25"'))
        self.assertIn('class="height-action-row height-action-row-home"', html)
        self.assertIn('class="height-action-row height-action-row-up"', html)
        self.assertIn('class="height-action-row height-action-row-down"', html)
        for action, label in (
            ("height-home", "回零"),
            ("height-up-25", "上升25mm"),
            ("height-up-50", "上升50mm"),
            ("height-up-75", "上升75mm"),
            ("height-up-100", "上升100mm"),
            ("height-down-25", "下降25mm"),
            ("height-down-50", "下降50mm"),
            ("height-down-75", "下降75mm"),
            ("height-down-100", "下降100mm"),
        ):
            self.assertIn(f'data-action="{action}"', html)
            self.assertIn(label, html)
            self.assertIn(f'"{action}"', js)
        for old_action, old_label in (
            ("height-up", "上升10mm"),
            ("height-down", "下降10mm"),
        ):
            self.assertNotIn(f'data-action="{old_action}"', html)
            self.assertNotIn(f'"{old_action}":', js)
            self.assertNotIn(old_label, html)
        self.assertIn('const HEIGHT_MAX_MM = 399;', js)
        self.assertIn('id="height-mm" type="range" min="0" max="399"', html)
        self.assertIn('id="height-value" type="number" min="0" max="399"', html)
        self.assertIn("controlDraft.height = axisDraft(heightAxis, HEIGHT_MIN_MM, HEIGHT_MAX_MM);", js)
        self.assertIn('class="preset-group" aria-label="Pan presets"', html)
        self.assertIn('class="preset-group" aria-label="Tilt presets"', html)
        for action in ("gimbal--10", "gimbal--5", "gimbal-0", "gimbal-5", "gimbal-10"):
            self.assertIn(f'data-action="{action}"', html)
            self.assertIn(f'"{action}"', js)
        for action in ("tilt--10", "tilt--5", "tilt-0", "tilt-5", "tilt-10"):
            self.assertIn(f'data-action="{action}"', html)
            self.assertIn(f'"{action}"', js)
        pan_group = html.split('aria-label="Pan presets"', 1)[1].split("</div>", 1)[0]
        tilt_group = html.split('aria-label="Tilt presets"', 1)[1].split("</div>", 1)[0]
        self.assertLess(pan_group.index('data-action="gimbal--10"'), pan_group.index('data-action="gimbal--5"'))
        self.assertLess(pan_group.index('data-action="gimbal--5"'), pan_group.index('data-action="gimbal-0"'))
        self.assertLess(pan_group.index('data-action="gimbal-0"'), pan_group.index('data-action="gimbal-5"'))
        self.assertLess(pan_group.index('data-action="gimbal-5"'), pan_group.index('data-action="gimbal-10"'))
        self.assertLess(tilt_group.index('data-action="tilt--10"'), tilt_group.index('data-action="tilt--5"'))
        self.assertLess(tilt_group.index('data-action="tilt--5"'), tilt_group.index('data-action="tilt-0"'))
        self.assertLess(tilt_group.index('data-action="tilt-0"'), tilt_group.index('data-action="tilt-5"'))
        self.assertLess(tilt_group.index('data-action="tilt-5"'), tilt_group.index('data-action="tilt-10"'))
        self.assertIn(".preset-group {\n  display: grid;\n  grid-template-columns: repeat(5, minmax(0, 1fr));", css)
        flow_html = html.split('<div class="motion-flow-bar">', 1)[1].split("</div>", 1)[0]
        self.assertEqual(flow_html.count("<button "), 5)
        for action in ("home", "scan-4", "linkage-abort", "merge-ply", "measure-refresh"):
            self.assertIn(f'data-action="{action}"', flow_html)
        flow_css = css.split(".motion-flow-bar {", 1)[1].split("}", 1)[0]
        self.assertIn("grid-template-columns: repeat(5, minmax(0, 1fr));", flow_css)
        self.assertNotIn("repeat(4, minmax(0, 1fr))", flow_css)
        self.assertIn(".motion-flow-bar button {\n  min-width: 0;\n  min-height: 28px;\n  padding: 0 8px;\n  font-size: 13px;", css)
        self.assertIn(".focus-motion-control .preset,\n.focus-motion-control .control-actions button,\n.focus-motion-control .control-toolbar-actions button {\n  min-height: 26px;\n  padding: 0 6px;\n  font-size: 13px;", css)
        for action in (
            "turntable-zero",
            "turntable-rel--45",
            "turntable-rel-45",
            "turntable-rel--90",
            "turntable-rel-90",
        ):
            self.assertIn(f'data-action="{action}"', html)
            self.assertIn(f'"{action}"', js)
        self.assertLess(html.index('data-action="turntable-zero"'), html.index('data-action="turntable-rel--45"'))
        self.assertIn(".preset-wide", css)
        for old_action in ("turntable-0", "turntable-90", "turntable-180", "turntable-270"):
            self.assertNotIn(f'data-action="{old_action}"', html)
            self.assertNotIn(f'"{old_action}":', js)
        self.assertIn('class="motion-text-status"', js)
        self.assertIn(".motion-text-status", css)
        fault_function = js.split("function axisHasFault(axis) {", 1)[1].split("\n}", 1)[0]
        self.assertNotIn("can_error_count", fault_function)
        self.assertNotIn("can_errors", fault_function)
        self.assertIn("function axisTransportMeta(axis, transport)", js)
        self.assertIn("function axisStateLabel(state, severity)", js)
        self.assertIn("axisStateLabel(state, severity)", js)
        axis_state_fn = js.split("function axisState(axis) {", 1)[1].split("\n}", 1)[0]
        self.assertIn('"moving": "运动中"', js)
        warning_fn = js.split("function axisHasWarning(axis, state) {", 1)[1].split("\n}", 1)[0]
        self.assertIn("if (axisIsBusy(axis)) return false;", warning_fn)
        self.assertNotIn("function axisNeedsTargetResend(axis)", js)
        self.assertNotIn("axesWithPositionWarning", js)
        self.assertNotIn("include target resend axes when feedback shows position warning", js)
        self.assertIn('"ready": "就绪"', js)
        self.assertIn('"moving": "运动中"', js)
        self.assertIn('"fault": "故障"', js)
        self.assertIn('"disabled": "未使能"', js)
        self.assertIn('"warning": "偏差"', js)
        self.assertIn("串口错误", js)
        self.assertIn("串口ID", js)
        self.assertIn('motionAxisTile("云台 Pan", pan, "serial")', js)
        self.assertIn('motionAxisTile("云台 Tilt", tilt, "serial")', js)
        self.assertNotIn('stageClass("motion-stage-rail"', js)
        self.assertNotIn('stageClass("motion-stage-gimbal"', js)
        self.assertNotIn(".console-motion {\n  grid-column: 1 / -1;", css)
        self.assertNotIn('data-mode="msh"', html)
        self.assertIn('id="msh-shell"', html)
        self.assertIn('id="msh-command"', html)
        self.assertIn('id="msh-send"', html)
        self.assertIn('id="msh-clear"', html)
        self.assertIn('id="msh-output"', html)
        self.assertIn("共享内存 MSH / 串口日志镜像", html)
        self.assertIn("共享内存 MSH / 串口日志镜像", html)
        self.assertIn("msh-output", html)
        self.assertIn("appendMshConsoleLog", js)
        self.assertIn("appendHighlightedTerminalText", js)
        self.assertIn("highlightTerminalToken", js)
        self.assertIn("msh_console", js)
        self.assertIn('app.js?v=20260709-gimbal-pending', html)
        self.assertIn('style.css?v=20260709-pending-roi', html)
        self.assertIn("openPlyViewer", js)
        self.assertIn("data-result-delete", js)
        self.assertIn('data-msh-command="help"', html)
        self.assertIn('data-msh-command="mks_status"', html)
        self.assertIn("postMshCommand", js)
        self.assertIn("/api/msh", js)
        self.assertIn("requires_confirmation", js)
        self.assertIn("motionHardwareBusy", js)
        self.assertIn("motionHardwareBusyMessage", js)
        self.assertIn("点击后最多等待 500ms 自动下发", js)
        self.assertIn("const requestBusy = Boolean(actionRequestBusy || controlRequestBusy);", js)
        self.assertIn('["scan-4", "merge-ply"].includes(action)', js)
        self.assertIn('const blockedByRequest = requestBusy && action !== "events-clear";', js)
        self.assertIn("button.disabled = blockedByRequest || locksCaptureAction;", js)
        self.assertNotIn("button.disabled = requestBusy || (motionHardwareBusy", js)
        self.assertIn("updateMotionReadiness", js)
        self.assertIn("isActionAllowedWhileMotionBusy", js)
        self.assertIn('"linkage-abort"', js)
        self.assertIn("命令完成，无文本输出", js)
        self.assertIn("result.stdout", js)
        self.assertIn('height_homing = bool(height.get("homing", 0))', server_source)
        self.assertIn("homing=height_homing", server_source)
        self.assertIn(".msh-terminal", css)
        self.assertIn(".term-error", css)
        self.assertIn(".term-warn", css)
        self.assertIn(".term-ok", css)
        self.assertIn(".term-key", css)
        self.assertIn(".term-axis", css)
        self.assertIn(".msh-command-row", css)
        self.assertNotIn('class="metrics-strip"', html)
        self.assertIn('id="hero-soc-temp"', html)
        self.assertIn('id="hero-cpu-usage"', html)
        self.assertIn('id="hero-gpu-load"', html)
        self.assertIn('id="hero-npu-load"', html)
        self.assertIn("实时深度流", html)
        self.assertIn("点云原始点", html)
        self.assertIn("测量滤波点", html)
        self.assertNotIn("<dt>原始点</dt>", html)
        self.assertNotIn("<dt>滤波后</dt>", html)
        self.assertIn('data-vision-mode="depth"', html)
        self.assertIn(">Depth</button>", html)
        self.assertNotIn("深度画面 (Depth) 640 × 480@30fps</button>", html)
        self.assertNotIn('data-vision-mode="pointcloud"', html)
        self.assertNotIn('id="vision-pointcloud"', html)
        self.assertIn("depth", js)
        self.assertIn("depth_stream", js)
        self.assertIn("camera_status", js)
        self.assertIn("freshMediaUrl", js)
        self.assertIn("is-placeholder", js)
        self.assertIn(".vision-frame.is-placeholder", css)
        self.assertNotIn("vision-stamp", html)
        self.assertNotIn('id="vision-source"', html)
        self.assertNotIn('id="vision-mtime"', html)
        self.assertNotIn("vision-source", js)
        self.assertNotIn("vision-mtime", js)
        self.assertIn("settings-shell", js)
        self.assertIn("applyTheme", js)
        self.assertIn("applyBackground", js)
        self.assertIn("applyScale", js)
        self.assertIn("loadSettings", js)
        self.assertIn("THEME_KEY", js)
        self.assertIn("BACKGROUND_KEY", js)
        self.assertIn("SCALE_KEY", js)
        self.assertIn("串口ID", js)
        self.assertIn("setActionFeedback", js)
        self.assertIn("正在执行", js)
        self.assertIn("actionHasPartialResult", js)
        self.assertIn("successfulAxesFromResult", js)
        self.assertIn("部分执行", js)
        self.assertIn("if (result.ok !== false) {\n      markControlClean();", js)
        self.assertIn("markSuccessfulControlAxesClean(result);", js)
        self.assertIn("串口ID", js)
        self.assertIn("串口ID", js)
        self.assertIn("串口ID", js)
        self.assertIn("dirtyAxes: new Set()", js)
        self.assertIn('bindPair("height-mm", "height-value", "height")', js)
        self.assertIn("const axesToSend = new Set(controlDraft.dirtyAxes);", js)
        self.assertIn("axesToSend.forEach", js)
        self.assertIn("axisHasFault", js)
        self.assertIn("axisHasWarning", js)
        self.assertIn("axis-${severity}", js)
        self.assertIn(".axis-warning", css)
        self.assertIn(".axis-fault", css)
        self.assertNotIn("filter(([axis]) => !axisIsFaulted(axis))", js)
        self.assertIn('id="cpu-load"', html)
        self.assertIn('id="cpu-usage"', html)
        self.assertIn('id="cpu-freq"', html)
        self.assertIn('id="gpu-load"', html)
        self.assertIn('id="gpu-freq"', html)
        self.assertIn('id="npu-load"', html)
        self.assertIn('id="npu-driver-load"', html)
        self.assertIn('id="npu-freq"', html)
        self.assertIn("cpu-load", js)
        self.assertIn("gpu-load", js)
        self.assertIn("npu-load", js)
        self.assertIn("npu-driver-load", js)
        self.assertIn("hero-soc-temp", js)
        self.assertIn("hero-cpu-usage", js)
        self.assertIn("hero-gpu-load", js)
        self.assertIn("hero-npu-load", js)
        self.assertIn("setGaugeValue", js)
        self.assertNotIn("max-height: min(44vh, 460px)", css)
        self.assertIn(".motion-head-actions", css)
        self.assertIn(".action-feedback", css)
        self.assertIn(".motion-flow-bar", css)
        self.assertIn("grid-template-columns: minmax(0, 1.08fr) minmax(0, 1fr) minmax(0, 1fr)", css)
        self.assertIn("grid-template-rows: minmax(0, 1fr)", css)
        self.assertIn("min-height: 62px", css)
        self.assertIn("align-content: end", css)
        self.assertIn("aspect-ratio: 4 / 3", css)
        self.assertIn(".focus-motion-control", css)
        self.assertIn("#settings-shell", css)
        self.assertIn(".settings-board", css)
        self.assertIn(".theme-option", css)
        self.assertIn(".background-option", css)
        self.assertIn(".background-swatch", css)
        self.assertIn(".scale-option", css)
        self.assertIn(".scale-slider", css)
        self.assertIn(".scale-slider-bubble", css)
        self.assertIn("left: var(--scale-slider-left)", css)
        self.assertIn(".settings-actions", css)
        self.assertIn("height: 300px", css)
        self.assertIn("grid-template-columns: repeat(5, minmax(0, 1fr))", css)
        self.assertIn("conic-gradient", css)
        self.assertIn("aspect-ratio: 4 / 3", css)
        self.assertIn("height: auto", css)
        self.assertIn("align-self: start", css)
        self.assertIn("align-content: start", css)
        self.assertIn("max-width: 560px", css)
        self.assertIn("min-height: 0", css)
        self.assertIn("mock-fallback", js)
        self.assertIn("renderVisionMedia", js)
        self.assertIn('class="rtthread-runtime"', html)
        self.assertIn('id="rt-thread-cpu"', html)
        self.assertIn('id="rt-thread-idle"', html)
        self.assertIn('id="rt-thread-heartbeat"', html)
        self.assertIn('id="rt-thread-threads"', html)
        self.assertIn("renderRtThreadRuntime", js)
        self.assertIn("rt-thread-cpu", js)
        self.assertIn("grid-column: 1 / -1", css)

    def test_static_msh_console_delta_uses_text_prefix_not_write_seq_as_chars(self) -> None:
        js = (DASHBOARD_ROOT / "static" / "app.js").read_text(encoding="utf-8")

        self.assertIn("let lastMshConsoleText", js)
        self.assertIn("function mshConsoleDeltaText", js)
        self.assertNotIn("writeSeq - lastMshConsoleSeq", js)

    def test_static_height_axis_buttons_use_home_up_down_rows(self) -> None:
        css = (DASHBOARD_ROOT / "static" / "style.css").read_text(encoding="utf-8")

        height_actions = css.split(".focus-motion-control .motion-control-grid .height-actions {", 1)[1].split("}", 1)[0]
        turntable_actions = css.split(".focus-motion-control .motion-control-grid .preset-grid {", 1)[1].split("}", 1)[0]

        self.assertIn("grid-template-columns: minmax(0, 1fr);", height_actions)
        self.assertIn("grid-template-rows: repeat(3, minmax(var(--motion-action-row-h), 1fr));", height_actions)
        self.assertIn("height: var(--motion-action-stack-h);", height_actions)
        self.assertIn("min-height: var(--motion-action-stack-h);", height_actions)
        self.assertIn("padding-top: 0;", height_actions)
        self.assertIn("gap: var(--motion-action-row-gap);", height_actions)
        self.assertIn("grid-template-rows: repeat(3, minmax(var(--motion-action-row-h), 1fr));", turntable_actions)
        self.assertIn("height: var(--motion-action-stack-h);", turntable_actions)
        self.assertIn("min-height: var(--motion-action-stack-h);", turntable_actions)
        self.assertIn("gap: var(--motion-action-row-gap);", turntable_actions)
        self.assertIn(".height-action-row {\n  display: grid;", css)
        self.assertIn("min-height: var(--motion-action-row-h);", css)
        self.assertIn(".height-action-row-home {\n  grid-template-columns: minmax(0, 1fr);", css)
        self.assertIn(
            ".height-action-row-up,\n"
            ".height-action-row-down {\n"
            "  grid-template-columns: repeat(4, minmax(0, 1fr));\n"
            "}",
            css,
        )


if __name__ == "__main__":
    unittest.main()
