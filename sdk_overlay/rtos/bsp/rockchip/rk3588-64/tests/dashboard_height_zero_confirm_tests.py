from __future__ import annotations

import importlib.util
import os
import sys
import threading
import types
import unittest
from pathlib import Path


def resolve_dashboard_path() -> Path:
    override = os.environ.get("RTPA_DASHBOARD_SERVER_PY")
    if override:
        return Path(override).expanduser().resolve()

    test_path = Path(__file__).resolve()
    for ancestor in test_path.parents:
        candidate = ancestor / "linux_dashboard" / "dashboard_server.py"
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        f"cannot find linux_dashboard/dashboard_server.py above {test_path}; "
        "set RTPA_DASHBOARD_SERVER_PY for an external checkout"
    )


def load_dashboard():
    dashboard_path = resolve_dashboard_path()
    spec = importlib.util.spec_from_file_location("dashboard_server_under_test", dashboard_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load dashboard_server.py from {dashboard_path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    temporary_modules: dict[str, types.ModuleType] = {}
    if os.name == "nt" and "termios" not in sys.modules:
        temporary_modules["termios"] = types.ModuleType("termios")
        sys.modules["termios"] = temporary_modules["termios"]
    try:
        spec.loader.exec_module(module)
    finally:
        for name, stub in temporary_modules.items():
            if sys.modules.get(name) is stub:
                del sys.modules[name]
    return module


class DashboardHeightZeroConfirmTest(unittest.TestCase):
    def setUp(self) -> None:
        self.dashboard = load_dashboard()
        self._events: list[tuple[str, str]] = []
        self.dashboard.push_event = lambda message, level="info": self._events.append((level, message))
        self.dashboard.HEIGHT_HOME_WEB_CONFIRM_TIMEOUT_MS = 1
        self.dashboard.MOTION_DISPATCH_POLL_MS = 0

    def _new_backend(self, motor, snapshots):
        backend = object.__new__(self.dashboard.RtpaMotionBackend)
        backend._lock = threading.RLock()
        backend.targets = self.dashboard.MotionTargets(height_mm=0.0)
        backend._motor = motor
        backend._last_stepper_heartbeat = None
        backend._last_stepper_heartbeat_ms = self.dashboard.monotonic_ms()
        backend._stepper_stale = False
        backend._gimbal_available = True
        backend._turntable_speed_rpm = 500
        backend._linear_speed_rpm = 500
        backend._move_timeout_ms = 30000
        backend._home_current_ma = 800
        backend._home_offset_counts = 512
        backend._stepper_recovery_cooldown_ms = 3000
        backend._stepper_recovery_failure_cooldown_ms = 15000
        backend._stepper_recovery_last_ms = {}
        backend._stepper_recovery_block_until_ms = {}
        backend._gimbal_serial = None

        snapshot_iter = iter(snapshots)

        def fake_snapshot():
            try:
                return next(snapshot_iter)
            except StopIteration:
                return snapshots[-1]

        backend.snapshot = fake_snapshot
        backend._hardware_snapshot = fake_snapshot
        return backend

    def test_height_relative_at_physical_zero_requires_confirmed_home(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def set_zero(self, motor: int) -> None:
                calls.append(("set_zero", motor))

            def move_abs_linear_um(self, um: int, rpm: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("move_abs_linear_um", um))

        snapshots = [
            {
                "motion": {
                    "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": False},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 1.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 25.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)

        result = self.dashboard.RtpaMotionBackend.move_height_relative(backend, 25.0)

        self.assertFalse(result["ok"], result)
        self.assertEqual(calls, [])
        self.assertIn("height axis not zeroed; run height home first", result["errors"][0])
        self.assertNotIn("successful_axes", result)

    def test_height_relative_waits_until_target_is_reached(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def move_abs_linear_um(self, um: int, rpm: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("move_abs_linear_um", um))

        snapshots = [
            {
                "motion": {
                    "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 1.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 25.05, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend._move_timeout_ms = 1000

        result = self.dashboard.RtpaMotionBackend.move_height_relative(backend, 25.0)

        self.assertTrue(result["ok"], result)
        self.assertEqual(calls, [("move_abs_linear_um", 25000)])
        self.assertEqual(result["results"]["height"]["state"], "reached")

    def test_height_relative_from_zero_dispatches_only_requested_target(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def move_abs_linear_um(self, um: int, rpm: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("move_abs_linear_um", um))

        snapshots = [
            {
                "motion": {
                    "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 1.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 25.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend._move_timeout_ms = 1000

        result = self.dashboard.RtpaMotionBackend.move_height_relative(backend, 25.0)

        self.assertTrue(result["ok"], result)
        self.assertEqual(calls, [("move_abs_linear_um", 25000)])
        self.assertEqual(result["results"]["height"]["state"], "reached")

    def test_height_relative_reports_error_when_motion_stops_before_target(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def move_abs_linear_um(self, um: int, rpm: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("move_abs_linear_um", um))

        snapshots = [
            {
                "motion": {
                    "height": {"actual": 50.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 50.0, "moving": True, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {
                        "actual": 50.0,
                        "moving": False,
                        "homing": False,
                        "fault": True,
                        "last_result": 5,
                        "last_error": 5,
                        "zero_valid": True,
                    },
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend._move_timeout_ms = 1000

        result = self.dashboard.RtpaMotionBackend.move_height_relative(backend, -25.0)

        self.assertFalse(result["ok"], result)
        self.assertEqual(calls, [("move_abs_linear_um", 25000)])
        self.assertIn("height target confirm fault", result["errors"][0])

    def test_height_home_does_not_report_success_until_zero_valid(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def home(self, motor: int, current_ma: int = 0, offset_counts: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("home", motor))

            def set_zero(self, motor: int) -> None:
                calls.append(("set_zero", motor))

        snapshots = [
            {
                "motion": {
                    "height": {"actual": 12.0, "moving": False, "homing": False, "fault": False, "zero_valid": False},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": False},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend._move_timeout_ms = 1

        with self.assertRaisesRegex(RuntimeError, "did not confirm zero_valid"):
            self.dashboard.RtpaMotionBackend._home_stepper_axis(
                backend,
                "height",
                1,
                snapshots[0]["motion"]["height"],
            )
        self.assertEqual(calls, [("home", 1)])

    def test_height_home_succeeds_only_after_zero_valid_feedback(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def home(self, motor: int, current_ma: int = 0, offset_counts: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("home", motor))

            def set_zero(self, motor: int) -> None:
                calls.append(("set_zero", motor))

        snapshots = [
            {
                "motion": {
                    "height": {"actual": 12.0, "moving": True, "homing": True, "fault": False, "zero_valid": False},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "height": {"actual": 0.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend._move_timeout_ms = 1
        backend.targets.height_mm = 25.0

        result = self.dashboard.RtpaMotionBackend._home_stepper_axis(
            backend,
            "height",
            1,
            snapshots[0]["motion"]["height"],
        )

        self.assertTrue(result["ok"], result)
        self.assertEqual(result["target"], 0.0)
        self.assertEqual(backend.targets.height_mm, 0.0)
        self.assertEqual(calls, [("home", 1)])

    def test_height_home_in_progress_is_pending_not_successful(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def home(self, motor: int, current_ma: int = 0, offset_counts: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("home", motor))

            def set_zero(self, motor: int) -> None:
                calls.append(("set_zero", motor))

        snapshots = [
            {
                "motion": {
                    "height": {"actual": 12.0, "moving": True, "homing": True, "fault": False, "zero_valid": False},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        self.dashboard.HEIGHT_HOME_WEB_CONFIRM_TIMEOUT_MS = 0

        result = self.dashboard.RtpaMotionBackend._home_stepper_axis(
            backend,
            "height",
            1,
            snapshots[0]["motion"]["height"],
        )

        self.assertTrue(result["ok"], result)
        self.assertEqual(result["state"], "pending")
        self.assertEqual(result["home_confirm"], "pending")
        self.assertIn("still running", result["warning"])
        self.assertEqual(calls, [("home", 1)])

        payload: dict[str, object] = {}
        self.dashboard.annotate_axis_payload(payload, {"height": result}, [], [], "height home")
        self.assertNotIn("successful_axes", payload)
        self.assertEqual(payload["pending_axes"], ["height"])

    def test_pending_axis_is_not_reported_as_successful(self) -> None:
        payload: dict[str, object] = {}
        results = {
            "turntable": {
                "ok": True,
                "state": "pending",
                "note": "feedback pending: target=45.000deg actual=0.000deg",
            }
        }

        self.dashboard.annotate_axis_payload(payload, results, [], [], "turntable test")

        self.assertNotIn("successful_axes", payload)
        self.assertEqual(payload["pending_axes"], ["turntable"])
        self.assertEqual(payload["notes"], ["turntable: feedback pending: target=45.000deg actual=0.000deg"])
        self.assertNotIn("warnings", payload)

    def test_turntable_apply_control_does_not_update_target_until_reached(self) -> None:
        calls: list[tuple[str, int]] = []
        self.dashboard.MOTION_DISPATCH_GRACE_MS = 1

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def move_abs_turntable_mdeg(self, mdeg: int, rpm: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("move_abs_turntable_mdeg", mdeg))

        snapshots = [
            {
                "motion": {
                    "turntable": {"actual": 0.0, "moving": False, "fault": False, "zero_valid": True},
                    "height": {"actual": 50.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                    "pan": {"actual": 0.0, "moving": False, "fault": False},
                    "tilt": {"actual": 10.0, "moving": False, "fault": False},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
            {
                "motion": {
                    "turntable": {"actual": 0.0, "moving": False, "fault": False, "zero_valid": True},
                    "height": {"actual": 50.0, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                    "pan": {"actual": 0.0, "moving": False, "fault": False},
                    "tilt": {"actual": 10.0, "moving": False, "fault": False},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend.targets.turntable_deg = 0.0

        result = self.dashboard.RtpaMotionBackend.apply_control(backend, {"turntable": 45.0})

        self.assertTrue(result["ok"], result)
        self.assertEqual(calls, [("move_abs_turntable_mdeg", 45000)])
        self.assertEqual(result["results"]["turntable"]["state"], "pending")
        self.assertEqual(backend.targets.turntable_deg, 0.0)


if __name__ == "__main__":
    unittest.main()
