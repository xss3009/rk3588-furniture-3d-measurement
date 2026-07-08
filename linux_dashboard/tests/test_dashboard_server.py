from __future__ import annotations

import errno
import os
import sys
import threading
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from linux_vision.dashboard import dashboard_server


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


class FakeBusyLinkageMotionBackend(FakeMotionBackend):
    def __init__(self) -> None:
        super().__init__()
        self.abort_calls = 0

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


class DashboardServerMotionTest(unittest.TestCase):
    def setUp(self) -> None:
        self._old_backend = dashboard_server.motion_backend
        self._old_capture_service = dashboard_server.capture_service
        self._old_measurement_get = dashboard_server.measurement_cache.get
        self._old_stream_status = dashboard_server.read_xtion_stream_status
        self._old_rtthread_runtime = dashboard_server.read_rtthread_runtime
        self._old_camera_monitor = dashboard_server.camera_monitor
        self._old_event_log = list(dashboard_server.event_log)

    def tearDown(self) -> None:
        dashboard_server.motion_backend = self._old_backend
        dashboard_server.capture_service = self._old_capture_service
        dashboard_server.measurement_cache.get = self._old_measurement_get
        dashboard_server.read_xtion_stream_status = self._old_stream_status
        dashboard_server.read_rtthread_runtime = self._old_rtthread_runtime
        dashboard_server.camera_monitor = self._old_camera_monitor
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
        self.assertEqual(service.calls, 1)
        self.assertEqual(measurements, [True])
        self.assertEqual(result["measurement"]["size_mm"], [1, 2, 3])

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
        self.assertEqual(result["action"], "apply-control")
        self.assertIn("联动任务运行中", result["error"])
        self.assertIn("linkage", result)
        self.assertEqual(backend.applied, [])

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

        up_25 = dashboard_server.handle_action({"action": "height-up-25"})
        down_25 = dashboard_server.handle_action({"action": "height-down-25"})
        up_50 = dashboard_server.handle_action({"action": "height-up-50"})
        down_50 = dashboard_server.handle_action({"action": "height-down-50"})

        self.assertTrue(up_25["ok"])
        self.assertTrue(down_25["ok"])
        self.assertTrue(up_50["ok"])
        self.assertTrue(down_50["ok"])
        self.assertEqual(backend.height_relative_moves, [25.0, -25.0, 50.0, -50.0])

    def test_turntable_zero_button_uses_software_home_only(self) -> None:
        backend = FakeMotionBackend()
        dashboard_server.motion_backend = backend

        result = dashboard_server.handle_action({"action": "turntable-zero"})

        self.assertTrue(result["ok"])
        self.assertEqual(backend.homed_axes, [("turntable",)])
        self.assertEqual(backend.applied, [])
        self.assertEqual(backend.turntable_relative_moves, [])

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
                "height": {
                    "actual": 0.0,
                    "target": backend.targets.height_mm,
                    "moving": False,
                    "fault": False,
                    "zero_valid": True,
                }
            }
        }

        result = backend.move_height_relative(10.0)

        self.assertTrue(result["ok"])
        self.assertEqual(backend._motor.height_abs_um, [10000])
        self.assertEqual(backend.targets.height_mm, 10.0)

    def test_height_control_is_limited_to_399mm(self) -> None:
        self.assertEqual(dashboard_server.HEIGHT_MAX_MM, 399.0)
        self.assertEqual(dashboard_server.normalize_control_payload({"height": 450.0})["height"], 399.0)

    def test_turntable_relative_presets_return_relative_delta(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel--45"), {"turntable_relative": -45.0})
        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel-45"), {"turntable_relative": 45.0})
        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel--90"), {"turntable_relative": -90.0})
        self.assertEqual(dashboard_server._apply_preset_control("turntable-rel-90"), {"turntable_relative": 90.0})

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

    def test_gimbal_preset_clamps_pan_to_software_limit(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        self.assertEqual(
            dashboard_server._apply_preset_control("gimbal-270"),
            {"pan": dashboard_server.PAN_MAX_DEG},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("gimbal--270"),
            {"pan": dashboard_server.PAN_MIN_DEG},
        )

    def test_tilt_presets_control_tilt_axis_only(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        self.assertEqual(
            dashboard_server._apply_preset_control("tilt--60"),
            {"tilt": -60.0},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("tilt-0"),
            {"tilt": 0.0},
        )
        self.assertEqual(
            dashboard_server._apply_preset_control("tilt-60"),
            {"tilt": 60.0},
        )

    def test_static_gimbal_controls_use_wide_test_limit(self) -> None:
        static_dir = dashboard_server.STATIC_DIR
        index_html = (static_dir / "index.html").read_text(encoding="utf-8")
        app_js = (static_dir / "app.js").read_text(encoding="utf-8")

        self.assertIn('id="pan-angle" type="range" min="-180" max="180"', index_html)
        self.assertIn('id="pan-value" type="number" min="-180" max="180"', index_html)
        self.assertIn('id="tilt-angle" type="range" min="-180" max="180"', index_html)
        self.assertIn('id="tilt-value" type="number" min="-180" max="180"', index_html)
        self.assertIn("const PAN_MIN_DEG = -180;", app_js)
        self.assertIn("const PAN_MAX_DEG = 180;", app_js)
        self.assertIn("const TILT_MIN_DEG = -180;", app_js)
        self.assertIn("const TILT_MAX_DEG = 180;", app_js)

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

    def test_msh_scan_command_executes_without_confirmation(self) -> None:
        dashboard_server.motion_backend = FakeMotionBackend()

        result = dashboard_server.handle_msh({"command": "mks_scan500"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["command"], "mks_scan500")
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
                "tilt": {"actual": 0.0, "fault": False},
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
                "height": {"actual": 50.0, "fault": False},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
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
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 30.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("linux-serial", 0, -30000)])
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
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 10.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("linux-serial", 0, -10000), ("rtthread", 0, -10000)])
        self.assertEqual(result["results"]["pan"]["backend"], "rtthread")

    def test_linux_serial_gimbal_auto_disables_when_no_tty_exists(self) -> None:
        old_candidate_ttys = dashboard_server.LinuxFsusGimbalSerialBackend._candidate_ttys
        old_backend = os.environ.get("RTPA_GIMBAL_BACKEND")
        dashboard_server.LinuxFsusGimbalSerialBackend._candidate_ttys = staticmethod(lambda: [])
        try:
            os.environ["RTPA_GIMBAL_BACKEND"] = "auto"
            self.assertFalse(dashboard_server.LinuxFsusGimbalSerialBackend().enabled)

            os.environ["RTPA_GIMBAL_BACKEND"] = "linux"
            self.assertTrue(dashboard_server.LinuxFsusGimbalSerialBackend().enabled)
        finally:
            dashboard_server.LinuxFsusGimbalSerialBackend._candidate_ttys = old_candidate_ttys
            if old_backend is None:
                os.environ.pop("RTPA_GIMBAL_BACKEND", None)
            else:
                os.environ["RTPA_GIMBAL_BACKEND"] = old_backend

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
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 60.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [(0, -30000)])
        self.assertEqual(result["results"]["pan"]["target"], 30.0)
        self.assertEqual(backend.targets.pan_deg, 30.0)
        self.assertIn("低位防撞", result["warnings"][0])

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
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": 60.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move", 0, -30000)])
        self.assertEqual(result["results"]["pan"]["target"], 30.0)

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

    def test_rtpa_backend_retries_stepper_axis_when_fault_is_latched(self) -> None:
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
                "height": {"actual": 0.0, "fault": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 10.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [("stepper", 1, "mm")])
        self.assertIn("rtpa_motor_move_abs_linear_um failed: 5", result["errors"][0])
        self.assertNotIn("axis fault; skipped", result["errors"][0])

    def test_rtpa_height_relative_move_uses_absolute_linear_target(self) -> None:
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
                "height": {"actual": 120.0, "moving": False, "fault": False},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, 10.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 130000, 500, 30000)])
        self.assertEqual(result["results"]["height"]["mode"], "absolute-from-relative")
        self.assertEqual(backend.targets.height_mm, 130.0)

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
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, -10.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 0, 500, 30000)])
        self.assertEqual(result["results"]["height"]["target"], 0.0)
        self.assertEqual(result["results"]["height"]["mode"], "absolute-from-relative")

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
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            }
        }

        result = dashboard_server.RtpaMotionBackend.move_height_relative(backend, -25.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-abs-linear", 0, 500, 30000)])
        self.assertEqual(result["results"]["height"]["target"], 0.0)
        self.assertEqual(result["results"]["height"]["mode"], "absolute-from-relative")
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

        self.assertFalse(result["ok"])
        self.assertIn("height: height axis moving", result["errors"])
        self.assertEqual(result["results"]["height"]["state"], "busy")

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

        self.assertFalse(result["ok"])
        self.assertIn("height: height axis homing", result["errors"])
        self.assertEqual(result["results"]["height"]["state"], "busy")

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

    def test_rtpa_turntable_relative_move_uses_relative_angle_command(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(turntable_deg=90.0)
        backend._turntable_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._probe_stepper_heartbeat_live = lambda: True
        calls: list[tuple[str, object, object, object]] = []

        class FakeMotor:
            def move_rel_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                calls.append(("move-rel-turntable", mdeg, rpm, timeout_ms))

            def move_abs_turntable_mdeg(self, mdeg, rpm=0, timeout_ms=0):
                raise AssertionError("relative turntable buttons must not use absolute move")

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

        result = dashboard_server.RtpaMotionBackend.move_turntable_relative(backend, 45.0)

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("move-rel-turntable", 45000, 500, 30000)])
        self.assertEqual(result["results"]["turntable"]["mode"], "relative")
        self.assertEqual(backend.targets.turntable_deg, 135.0)

    def test_rtpa_backend_clears_only_faulted_stepper_axis_before_retry(self) -> None:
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
                "height": {"actual": 0.0, "fault": True},
                "pan": {"actual": 0.0, "fault": True},
                "tilt": {"actual": 0.0, "fault": True},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 10.0})

        self.assertTrue(result["ok"])
        self.assertEqual(calls, [("clear-axis", 1, None), ("stepper", 1, "mm")])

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
                "height": {"actual": 0.0, "fault": True, "last_result": 4, "last_error": 4, "mks_status": 0},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 20.0})

        self.assertFalse(result["ok"])
        self.assertEqual(calls, [("stepper", 1, "mm")])
        self.assertIn("参数错误", result["results"]["height"]["error"])

    def test_rtpa_backend_rolls_failed_stepper_target_back_to_actual(self) -> None:
        backend = object.__new__(dashboard_server.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = dashboard_server.MotionTargets(height_mm=0.378)
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._gimbal_velocity_dps = 90
        backend._gimbal_power_mw = 300
        backend._move_timeout_ms = 30000

        def dispatch_stepper(motor: int, target: float, units: str) -> dict[str, object]:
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
                "height": {"actual": 0.378, "fault": True},
                "pan": {"actual": 0.0, "fault": False},
                "tilt": {"actual": 0.0, "fault": False},
            },
        }

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"height": 358.0})

        self.assertFalse(result["ok"])
        self.assertEqual(backend.targets.height_mm, 0.378)
        self.assertEqual(result["control"]["height"], 0.378)
        self.assertIn("rtpa_motor_move_abs_linear_um failed: -110", result["results"]["height"]["error"])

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

        self.assertEqual(calls, [("turntable", "height", "pan", "tilt")])

    def test_rtpa_home_skips_turntable_home_and_homes_linear_axis(self) -> None:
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

        self.assertTrue(result["ok"])
        self.assertIn(("home", 1, 800, 512, 30000), calls)
        self.assertNotIn(("home", 0, 0, 0, 30000), calls)
        self.assertNotIn(("stop", 0, None, None, None), calls)
        self.assertNotIn(("set-zero", 0, None, None, None), calls)
        self.assertEqual(result["results"]["turntable"]["mode"], "power-on-default-zero")
        self.assertTrue(result["results"]["turntable"]["skipped"])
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

    def test_rtpa_turntable_power_on_zero_skips_all_hardware_commands(self) -> None:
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
                raise AssertionError("turntable set_zero must not be sent during home")

        backend._motor = FakeMotor()

        result = dashboard_server.RtpaMotionBackend._turntable_power_on_zero(
            backend,
            {"actual": 0.0, "moving": False, "fault": False, "last_result": 0, "last_error": 0, "can_error_count": 0},
        )

        self.assertTrue(result["ok"])
        self.assertFalse(result["stopped"])
        self.assertEqual(result["zero_sync"], "skipped")
        self.assertTrue(result["skipped"])
        self.assertEqual(backend.targets.turntable_deg, 0.0)
        self.assertEqual(calls, [])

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
        self.assertEqual(result["results"]["height"]["state"], "already-moving")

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

    def test_rtpa_snapshot_auto_recovers_idle_latched_stepper_axis(self) -> None:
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

        self.assertEqual(clear_calls, [1])
        self.assertFalse(snapshot["motion"]["height"]["fault"])
        self.assertFalse(snapshot["motion"]["turntable"]["fault"])

    def test_rtpa_snapshot_does_not_auto_clear_moving_faulted_stepper_axis(self) -> None:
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
        self.assertTrue(snapshot["motion"]["height"]["fault"])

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

    def test_rtpa_snapshot_failed_auto_clear_is_rate_limited_and_logs_context(self) -> None:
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

        self.assertEqual(clear_calls, [1])
        self.assertTrue(first["motion"]["height"]["fault"])
        self.assertTrue(second["motion"]["height"]["fault"])
        self.assertTrue(any(
            "height auto-clear latched fault failed" in item["message"]
            and "node_id=2" in item["message"]
            and "can_error_count=7" in item["message"]
            and "heartbeat=321" in item["message"]
            for item in dashboard_server.event_log
        ))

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

        self.assertTrue(result["ok"])
        self.assertIn(("read-pos", 1), calls)
        self.assertIn(("home", 1), calls)
        self.assertNotIn("warnings", result)

    def test_rtpa_home_stepper_axis_continues_after_clear_fault_failure(self) -> None:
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
            result = dashboard_server.RtpaMotionBackend._home_stepper_axis(backend, "height", 1)
        finally:
            dashboard_server.event_log[:] = old_event_log

        self.assertTrue(result["ok"])
        self.assertEqual(result["mode"], "home")
        self.assertEqual(calls, [("clear-error-axis", 1), ("home", 1, 512)])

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
        self.assertIn("#define RTPA_MKS_AUTO_HOME_ON_BOOT RT_TRUE", source)

    def test_linear_home_blind_wait_covers_full_slide_travel(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_HOME_ASSUME_DONE_MS 30000U", source)
        self.assertIn("#define RTPA_MKS_LINEAR_HOME_TIMEOUT_MS 60000U", source)

    def test_linear_runtime_direction_matches_positive_height(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_DIR_SIGN    1", source)

    def test_linear_move_dispatch_does_not_require_immediate_mks_status_reply(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        move_start = source.index("static rt_uint32_t rtpa_stepper_move_counts_locked")
        move_end = source.index("static rt_uint32_t rtpa_stepper_home_locked", move_start)
        move_fn = source[move_start:move_end]

        self.assertIn("motor_id == RTPA_STEPPER_MOTOR_LINEAR", move_fn)
        self.assertIn("rtpa_mks_servo_can_move_nowait(&motor->cfg", move_fn)
        self.assertIn("rtpa_mks_servo_can_move(&motor->cfg", move_fn)

    def test_linear_move_blind_completion_releases_busy_without_position_feedback(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_LINEAR_MOVE_ASSUME_MIN_MS", source)
        self.assertIn("static rt_uint32_t rtpa_stepper_estimate_linear_move_ms", source)

        update_start = source.index("static void rtpa_stepper_update_progress_locked")
        update_end = source.index("static rt_uint32_t rtpa_stepper_stop_locked", update_start)
        update_fn = source[update_start:update_end]
        self.assertIn("motor_id == RTPA_STEPPER_MOTOR_LINEAR", update_fn)
        self.assertIn("motor->linear_blind_move", update_fn)
        self.assertIn("linear blind move done", update_fn)
        self.assertIn("rtpa_stepper_finish_move_locked(motor_id)", update_fn)
        self.assertIn("linear blind move waiting", update_fn)
        waiting_index = update_fn.index("linear blind move waiting")
        self.assertLess(
            waiting_index,
            update_fn.index("feedback_updated = rtpa_stepper_feedback_update_locked", waiting_index),
        )

        move_start = source.index("static rt_uint32_t rtpa_stepper_move_counts_locked")
        move_end = source.index("static rt_uint32_t rtpa_stepper_home_locked", move_start)
        move_fn = source[move_start:move_end]
        self.assertIn("rtpa_stepper_estimate_linear_move_ms", move_fn)
        self.assertIn("motor->linear_blind_move = (motor_id == RTPA_STEPPER_MOTOR_LINEAR)", move_fn)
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

    def test_rtthread_fsus_move_abs_uses_single_turn_angle_command(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_fsus_servo.c").read_text(encoding="utf-8")

        wrapper_start = source.index("int rtpa_fsus_servo_move_abs(")
        wrapper_end = source.index("int rtpa_fsus_servo_move_abs_velocity(", wrapper_start)
        wrapper = source[wrapper_start:wrapper_end]
        single_turn_start = source.index("static int fsus_move_angle(")
        single_turn_end = source.index("static int fsus_move_angle_velocity(", single_turn_start)
        single_turn = source[single_turn_start:single_turn_end]

        self.assertIn("ret = fsus_move_angle(servo_id, target_mdeg, interval_ms, power_mw);", wrapper)
        self.assertIn("FSUS_CMD_SET_ANGLE", single_turn)
        self.assertIn("rt_uint8_t payload[7]", single_turn)

    def test_rtthread_gimbal_has_raw_id_scan_command(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        scan_start = source.index("static int gimbal_scanid")
        scan_end = source.index("MSH_CMD_EXPORT(gimbal_scanid", scan_start)
        scan_fn = source[scan_start:scan_end]

        self.assertIn("for (id = start_id; id <= end_id; id++)", scan_fn)
        self.assertIn("rtpa_fsus_servo_ping((rt_uint8_t)id, &online)", scan_fn)
        self.assertIn("gimbal_scanid: hit id=%u", scan_fn)
        self.assertIn("gimbal_scanid: total=%u", scan_fn)

    def test_rtthread_gimbal_has_raw_id_set_command(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_gimbal.c").read_text(encoding="utf-8")

        setid_start = source.index("static int gimbal_setid_raw")
        setid_end = source.index("MSH_CMD_EXPORT(gimbal_setid_raw", setid_start)
        setid_fn = source[setid_start:setid_end]

        self.assertIn("rtpa_fsus_servo_set_servo_id((rt_uint8_t)current_id, (rt_uint8_t)new_id)", setid_fn)
        self.assertIn("rtpa_fsus_servo_ping((rt_uint8_t)new_id, &online)", setid_fn)
        self.assertIn("gimbal_setid_raw: old_id=%u new_id=%u ret=%d online=%u", setid_fn)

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
        self.assertIn("accept software zero without driver reboot", complete_fn)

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

    def test_linear_home_reboots_driver_and_waits_before_gohome(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        self.assertIn("#define RTPA_MKS_PRE_HOME_REBOOT_WAIT_MS 5000U", source)

        helper_start = source.index("static void rtpa_stepper_pre_home_reboot_locked")
        helper_end = source.index("static rt_uint32_t rtpa_stepper_probe_driver_error_locked", helper_start)
        helper_fn = source[helper_start:helper_end]
        self.assertIn("rtpa_mks_servo_can_reboot(&motor->cfg)", helper_fn)
        self.assertIn("rt_thread_mdelay(RTPA_MKS_PRE_HOME_REBOOT_WAIT_MS)", helper_fn)
        self.assertIn("continue to GoHome", helper_fn)

        home_start = source.index("static rt_uint32_t rtpa_stepper_home_locked")
        home_end = source.index("static rt_uint32_t rtpa_stepper_set_zero_locked", home_start)
        home_fn = source[home_start:home_end]
        reboot_call = home_fn.index("rtpa_stepper_pre_home_reboot_locked(cmd->motor")
        params_call = home_fn.index("rtpa_mks_servo_can_set_home_params")
        home_call = home_fn.index("rtpa_mks_servo_can_home")
        self.assertLess(reboot_call, params_call)
        self.assertLess(reboot_call, home_call)

    def test_reboot_driver_clears_stall_before_soft_reboot(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        helper_start = source.index("static rt_bool_t rtpa_stepper_reboot_driver_locked(rt_uint32_t motor_id, const char *reason)\n{")
        helper_end = source.index("static void rtpa_stepper_pre_home_reboot_locked", helper_start)
        helper_fn = source[helper_start:helper_end]

        self.assertIn("rtpa_mks_servo_can_clear_stall(&motor->cfg)", helper_fn)
        clear_call = helper_fn.index("rtpa_mks_servo_can_clear_stall(&motor->cfg)")
        reboot_call = helper_fn.index("rtpa_mks_servo_can_reboot(&motor->cfg)")
        self.assertLess(clear_call, reboot_call)

    def test_linear_home_pre_reboot_clears_stall_before_soft_reboot(self) -> None:
        source = (ROOT / "bsp" / "rockchip" / "rk3588-64" / "applications" / "rtpa_stepper.c").read_text(encoding="utf-8")

        helper_start = source.index("static void rtpa_stepper_pre_home_reboot_locked(rt_uint32_t motor_id, const char *reason)\n{")
        helper_end = source.index("static rt_bool_t rtpa_stepper_complete_linear_home_locked", helper_start)
        helper_fn = source[helper_start:helper_end]

        self.assertIn("rtpa_mks_servo_can_clear_stall(&motor->cfg)", helper_fn)
        clear_call = helper_fn.index("rtpa_mks_servo_can_clear_stall(&motor->cfg)")
        reboot_call = helper_fn.index("rtpa_mks_servo_can_reboot(&motor->cfg)")
        self.assertLess(clear_call, reboot_call)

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
        self.assertEqual(third["recovery"]["last_restart_ok"], True)
        self.assertEqual(fourth["recovery"]["restart_attempts"], 1)
        self.assertEqual(fourth["recovery"]["failure_count"], 1)
        self.assertEqual(restarts, ["8080 status.json unavailable"])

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


class DashboardStaticShellTest(unittest.TestCase):
    def test_index_shell_exposes_sidebar_and_center_title_hooks(self) -> None:
        html = (ROOT / "linux_vision" / "dashboard" / "static" / "index.html").read_text(encoding="utf-8")
        js = (ROOT / "linux_vision" / "dashboard" / "static" / "app.js").read_text(encoding="utf-8")
        css = (ROOT / "linux_vision" / "dashboard" / "static" / "style.css").read_text(encoding="utf-8")
        server_source = (ROOT / "linux_vision" / "dashboard" / "dashboard_server.py").read_text(encoding="utf-8")

        self.assertIn('id="sidebar"', html)
        self.assertIn('id="sidebar-toggle"', html)
        self.assertIn('class="topbar-title"', html)
        self.assertIn('id="vision-rgb"', html)
        self.assertIn('id="vision-depth"', html)
        self.assertLess(html.index('class="scan-stage vision-stage"'), html.index('class="focus-copy"'))
        self.assertIn('class="system-quick"', html)
        self.assertIn('class="quick-gauge"', html)
        self.assertIn('class="gauge-ring"', html)
        self.assertIn('class="focus-metrics"', html)
        self.assertIn('class="focus-motion-control"', html)
        self.assertIn('class="motion-head-actions"', html)
        self.assertIn('id="action-feedback"', html)
        self.assertIn('class="motion-flow-bar"', html)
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
        self.assertLess(html.index('data-action="height-home"'), html.index('data-action="height-up-25"'))
        for action, label in (
            ("height-home", "回零"),
            ("height-up-50", "上升50mm"),
            ("height-down-50", "下降50mm"),
            ("height-up-25", "上升25mm"),
            ("height-down-25", "下降25mm"),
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
        for action in ("tilt--60", "tilt-0", "tilt-60"):
            self.assertIn(f'data-action="{action}"', html)
            self.assertIn(f'"{action}"', js)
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
        self.assertIn("共享内存 MSH / 串口日志镜像已就绪。", html)
        self.assertIn("MSH_READY_TEXT", js)
        self.assertIn("appendMshConsoleLog", js)
        self.assertIn("appendHighlightedTerminalText", js)
        self.assertIn("highlightTerminalToken", js)
        self.assertIn("msh_console", js)
        self.assertIn('app.js?v=20260708-motion-ready', html)
        self.assertIn('style.css?v=20260708-motion-ready', html)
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
        self.assertIn("button.disabled = requestBusy;", js)
        self.assertNotIn("button.disabled = requestBusy || (motionHardwareBusy", js)
        self.assertIn("updateMotionReadiness", js)
        self.assertIn("isActionAllowedWhileMotionBusy", js)
        self.assertIn('"linkage-abort"', js)
        self.assertIn("命令完成，无文本输出", js)
        self.assertIn("result.stdout", js)
        self.assertIn("homing=bool(height.get", server_source)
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
        self.assertIn("updateScaleSliderPreview", js)
        self.assertIn("setActionFeedback", js)
        self.assertIn("正在执行", js)
        self.assertIn("actionHasPartialResult", js)
        self.assertIn("successfulAxesFromResult", js)
        self.assertIn("部分执行", js)
        self.assertIn("if (result.ok !== false) {\n      markControlClean();", js)
        self.assertIn("markSuccessfulControlAxesClean(result);", js)
        self.assertIn('"scale-slider")?.addEventListener("change"', js)
        self.assertIn('"scale-slider")?.addEventListener("input"', js)
        self.assertIn("updateScaleSliderPreview(Number(event.target.value) / 100", js)
        self.assertIn("dirtyAxes: new Set()", js)
        self.assertIn('bindPair("height-mm", "height-value", "height")', js)
        self.assertIn("controlDraft.dirtyAxes.forEach", js)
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


if __name__ == "__main__":
    unittest.main()
