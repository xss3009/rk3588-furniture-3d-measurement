from __future__ import annotations

import importlib.util
import os
import sys
import threading
import unittest
from pathlib import Path


DEFAULT_DASHBOARD = Path(__file__).resolve().parent / "board_dashboard_current" / "dashboard_server.py"


def load_dashboard():
    dashboard_path = Path(os.environ.get("RTPA_DASHBOARD_SERVER_PY", str(DEFAULT_DASHBOARD)))
    spec = importlib.util.spec_from_file_location("dashboard_server_under_test", dashboard_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load dashboard_server.py from {dashboard_path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class DashboardHeightZeroConfirmTest(unittest.TestCase):
    def setUp(self) -> None:
        self.dashboard = load_dashboard()
        self._events: list[tuple[str, str]] = []
        self.dashboard.push_event = lambda message, level="info": self._events.append((level, message))
        self.dashboard.HEIGHT_HOME_CONFIRM_TIMEOUT_MS = 1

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

    def test_height_relative_at_physical_zero_sets_zero_before_move(self) -> None:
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

        self.assertTrue(result["ok"], result)
        self.assertEqual(
            calls[:3],
            [("set_zero", 1), ("move_abs_linear_um", 1000), ("move_abs_linear_um", 25000)],
        )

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
                    "height": {"actual": 25.2, "moving": False, "homing": False, "fault": False, "zero_valid": True},
                },
                "rtthread": {"stepper_abi": "live", "gimbal_abi": "live"},
            },
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend._move_timeout_ms = 1000

        result = self.dashboard.RtpaMotionBackend.move_height_relative(backend, 25.0)

        self.assertTrue(result["ok"], result)
        self.assertEqual(calls, [("move_abs_linear_um", 1000), ("move_abs_linear_um", 25000)])
        self.assertEqual(result["results"]["height"]["state"], "reached")

    def test_height_relative_from_zero_releases_limit_before_large_up_move(self) -> None:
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
        self.assertEqual(calls, [("move_abs_linear_um", 1000), ("move_abs_linear_um", 25000)])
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
        self.assertIn("did not reach target", result["errors"][0])

    def test_height_home_does_not_report_success_until_zero_valid(self) -> None:
        calls: list[tuple[str, int]] = []

        class FakeMotor:
            def status(self):
                return {"heartbeat": 2, "motors": []}

            def home(self, motor: int, current_ma: int = 0, offset_counts: int = 0, timeout_ms: int = 30000) -> None:
                calls.append(("home", motor))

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

        with self.assertRaises(RuntimeError):
            self.dashboard.RtpaMotionBackend._home_stepper_axis(backend, "height", 1)
        self.assertEqual(calls, [("home", 1)])

    def test_height_home_syncs_zero_when_physical_home_reached_before_zero_valid(self) -> None:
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
        ]
        backend = self._new_backend(FakeMotor(), snapshots)
        backend._move_timeout_ms = 1
        backend.targets.height_mm = 25.0

        result = self.dashboard.RtpaMotionBackend._home_stepper_axis(backend, "height", 1)

        self.assertTrue(result["ok"], result)
        self.assertEqual(result["target"], 0.0)
        self.assertEqual(backend.targets.height_mm, 0.0)
        self.assertEqual(calls, [("home", 1), ("set_zero", 1)])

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
        self.assertIn("warnings", payload)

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
