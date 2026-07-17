from __future__ import annotations

import sys
import threading
import time
import unittest
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
DASHBOARD_ROOT = REPO_ROOT / "linux_dashboard"
if str(DASHBOARD_ROOT) not in sys.path:
    sys.path.insert(0, str(DASHBOARD_ROOT))

import dashboard_server


class FakeMotor:
    enabled = True

    def __init__(self) -> None:
        self.move_abs_mdeg_calls: list[tuple[int, int]] = []

    def move_abs_mdeg(
        self,
        axis: int,
        target_mdeg: int,
        velocity_dps: int = 0,
        power_mw: int = 0,
        timeout_ms: int = 0,
    ) -> dict[str, str]:
        self.move_abs_mdeg_calls.append((axis, target_mdeg))
        return {"backend": "fake-serial"}

    def linkage_status(self) -> dict[str, object]:
        return {"available": True, "busy": False, "task_state": "idle"}


def make_trusted_backend(height_mm: float) -> tuple[dashboard_server.RtpaMotionBackend, FakeMotor]:
    backend = object.__new__(dashboard_server.RtpaMotionBackend)
    backend._lock = threading.RLock()
    backend.targets = dashboard_server.MotionTargets(
        height_mm=height_mm,
        pan_deg=0.0,
        tilt_deg=0.0,
    )
    backend._axis_inflight = {}
    backend._gimbal_velocity_dps = 90
    backend._gimbal_power_mw = 300
    backend._move_timeout_ms = 30000

    motor = FakeMotor()
    backend._motor = motor
    backend._gimbal_serial = motor
    backend._probe_stepper_heartbeat_live = lambda: True

    def snapshot() -> dict[str, object]:
        trusted_gimbal_axis = {
            "actual": 0.0,
            "target": 0.0,
            "enabled": True,
            "fault": False,
            "moving": False,
            "backend": "live",
            "flags": 0,
            "serial_last_error": 0,
        }
        return {
            "rtthread": {
                "amp": "fake-live",
                "shared_memory": "fake",
                "stepper_abi": "live",
                "gimbal_abi": "live",
            },
            "motion": {
                "turntable": {"actual": 0.0, "fault": False, "moving": False},
                "height": {
                    "actual": height_mm,
                    "target": height_mm,
                    "enabled": True,
                    "fault": False,
                    "moving": False,
                    "zero_valid": True,
                    "last_result": 0,
                    "last_error": 0,
                    "mks_status": 0,
                },
                "pan": dict(trusted_gimbal_axis),
                "tilt": dict(trusted_gimbal_axis),
            },
            "linkage": motor.linkage_status(),
        }

    backend.snapshot = snapshot
    backend._wait_motion_axes_ready = lambda axes, current: (current, [])
    backend._wait_gimbal_axis_target_reached = lambda axis, target, **kwargs: {
        "actual": target,
        "target": target,
        "enabled": True,
        "fault": False,
        "moving": False,
        "backend": "live",
        "flags": 0,
        "serial_last_error": 0,
        "target_confirm_target_matched": True,
    }
    return backend, motor


@contextmanager
def installed_action_backend(
    height_mm: float,
) -> Iterator[tuple[dashboard_server.RtpaMotionBackend, FakeMotor, dashboard_server.BackgroundActionRunner]]:
    backend, motor = make_trusted_backend(height_mm)
    runner = dashboard_server.BackgroundActionRunner()
    old_backend = dashboard_server.motion_backend
    old_runner = dashboard_server.background_action_runner
    dashboard_server.motion_backend = backend
    dashboard_server.background_action_runner = runner
    try:
        yield backend, motor, runner
    finally:
        runner.wait_idle(timeout_s=1.0)
        dashboard_server.motion_backend = old_backend
        dashboard_server.background_action_runner = old_runner


class LowHeightTiltRejectionTest(unittest.TestCase):
    def test_negative_tilt_is_blocked_before_hardware_dispatch_at_low_height(self) -> None:
        for height_mm in (10.0, 0.0):
            with self.subTest(height_mm=height_mm):
                backend, motor = make_trusted_backend(height_mm)

                result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": -5.0})

                self.assertFalse(result["ok"])
                self.assertFalse(result["results"]["tilt"]["ok"])
                self.assertEqual(result["results"]["tilt"]["state"], "blocked")
                self.assertIn("低位", result["results"]["tilt"]["error"])
                self.assertIn("Tilt", result["results"]["tilt"]["error"])
                self.assertEqual(motor.move_abs_mdeg_calls, [])
                self.assertEqual(backend.targets.tilt_deg, 0.0)
                self.assertFalse(any("调整到" in warning for warning in result.get("warnings", [])))

    def test_negative_tilt_is_dispatched_above_low_height_envelope(self) -> None:
        backend, motor = make_trusted_backend(dashboard_server.GIMBAL_SAFE_HEIGHT_MAX_MM + 1.0)

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": -5.0})

        self.assertTrue(result["ok"])
        self.assertEqual(result["results"]["tilt"]["state"], "reached")
        self.assertEqual(result["results"]["tilt"]["target"], -5.0)
        self.assertEqual(motor.move_abs_mdeg_calls, [(1, -5000)])

    def test_zero_tilt_is_dispatched_at_low_height(self) -> None:
        backend, motor = make_trusted_backend(10.0)

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"tilt": 0.0})

        self.assertTrue(result["ok"])
        self.assertEqual(result["results"]["tilt"]["state"], "reached")
        self.assertEqual(result["results"]["tilt"]["target"], 0.0)
        self.assertEqual(motor.move_abs_mdeg_calls, [(1, 0)])


class LowHeightTiltShortcutRejectionTest(unittest.TestCase):
    def test_negative_tilt_shortcut_is_accepted_then_worker_blocks_at_low_height(self) -> None:
        for height_mm in (10.0, 0.0):
            with self.subTest(height_mm=height_mm), installed_action_backend(height_mm) as (_, motor, runner):
                started = time.monotonic()
                accepted = dashboard_server.handle_action({"action": "tilt--5"})
                elapsed = time.monotonic() - started

                self.assertLess(elapsed, 0.5)
                self.assertTrue(accepted["ok"])
                self.assertTrue(accepted["background"])
                self.assertEqual(accepted["state"], "running")
                self.assertIn("operation_id", accepted)
                self.assertTrue(runner.wait_idle(timeout_s=1.0))
                final = runner.last_result("tilt--5")
                self.assertIsNotNone(final)
                assert final is not None
                self.assertFalse(final["ok"])
                self.assertEqual(final["state"], "blocked")
                self.assertEqual(final["results"]["tilt"]["state"], "blocked")
                self.assertIn("低位", final["results"]["tilt"]["error"])
                self.assertIn("Tilt", final["results"]["tilt"]["error"])
                status = runner.status_snapshot()
                self.assertEqual(status["operation_id"], accepted["operation_id"])
                self.assertEqual(status["state"], "failed")
                self.assertEqual(motor.move_abs_mdeg_calls, [])

    def test_negative_tilt_shortcut_starts_background_operation_above_low_height_envelope(self) -> None:
        height_mm = dashboard_server.GIMBAL_SAFE_HEIGHT_MAX_MM + 1.0
        with installed_action_backend(height_mm) as (_, motor, runner):
            started = time.monotonic()
            accepted = dashboard_server.handle_action({"action": "tilt--5"})
            elapsed = time.monotonic() - started

            self.assertLess(elapsed, 0.5)
            self.assertTrue(accepted["ok"])
            self.assertTrue(accepted["background"])
            self.assertEqual(accepted["state"], "running")
            self.assertIn("operation_id", accepted)
            self.assertTrue(runner.wait_idle(timeout_s=1.0))
            final = runner.last_result("tilt--5")
            self.assertIsNotNone(final)
            assert final is not None
            self.assertTrue(final["ok"])
            self.assertEqual(final["results"]["tilt"]["state"], "reached")
            status = runner.status_snapshot()
            self.assertEqual(status["operation_id"], accepted["operation_id"])
            self.assertEqual(status["state"], "completed")
            self.assertEqual(motor.move_abs_mdeg_calls, [(1, -5000)])

    def test_zero_tilt_shortcut_starts_background_operation_at_low_height(self) -> None:
        with installed_action_backend(10.0) as (_, motor, runner):
            started = time.monotonic()
            accepted = dashboard_server.handle_action({"action": "tilt-0"})
            elapsed = time.monotonic() - started

            self.assertLess(elapsed, 0.5)
            self.assertTrue(accepted["ok"])
            self.assertTrue(accepted["background"])
            self.assertEqual(accepted["state"], "running")
            self.assertIn("operation_id", accepted)
            self.assertTrue(runner.wait_idle(timeout_s=1.0))
            final = runner.last_result("tilt-0")
            self.assertIsNotNone(final)
            assert final is not None
            self.assertTrue(final["ok"])
            self.assertEqual(final["results"]["tilt"]["state"], "reached")
            status = runner.status_snapshot()
            self.assertEqual(status["operation_id"], accepted["operation_id"])
            self.assertEqual(status["state"], "completed")
            self.assertEqual(motor.move_abs_mdeg_calls, [(1, 0)])


if __name__ == "__main__":
    unittest.main()
