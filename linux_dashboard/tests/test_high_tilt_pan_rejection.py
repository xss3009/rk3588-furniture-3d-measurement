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


def make_trusted_backend(
    *,
    tilt_actual_deg: float,
    tilt_target_deg: float,
    pan_actual_deg: float = 0.0,
    pan_target_deg: float = 0.0,
) -> tuple[dashboard_server.RtpaMotionBackend, FakeMotor]:
    height_mm = 30.001
    backend = object.__new__(dashboard_server.RtpaMotionBackend)
    backend._lock = threading.RLock()
    backend.targets = dashboard_server.MotionTargets(
        height_mm=height_mm,
        pan_deg=pan_target_deg,
        tilt_deg=tilt_target_deg,
    )
    backend._axis_inflight = {}
    backend._gimbal_velocity_dps = 90
    backend._gimbal_power_mw = 300
    backend._move_timeout_ms = 30000

    motor = FakeMotor()
    backend._motor = motor
    backend._gimbal_serial = motor
    backend._probe_stepper_heartbeat_live = lambda: True

    def gimbal_axis(actual: float, target: float) -> dict[str, object]:
        return {
            "actual": actual,
            "target": target,
            "enabled": True,
            "fault": False,
            "moving": False,
            "backend": "live",
            "flags": 0,
            "serial_last_error": 0,
        }

    def snapshot() -> dict[str, object]:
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
                "pan": gimbal_axis(pan_actual_deg, pan_target_deg),
                "tilt": gimbal_axis(tilt_actual_deg, tilt_target_deg),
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
    *,
    tilt_actual_deg: float,
    tilt_target_deg: float,
    pan_actual_deg: float = 0.0,
    pan_target_deg: float = 0.0,
) -> Iterator[tuple[dashboard_server.RtpaMotionBackend, FakeMotor, dashboard_server.BackgroundActionRunner]]:
    backend, motor = make_trusted_backend(
        tilt_actual_deg=tilt_actual_deg,
        tilt_target_deg=tilt_target_deg,
        pan_actual_deg=pan_actual_deg,
        pan_target_deg=pan_target_deg,
    )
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


class HighTiltPanRejectionTest(unittest.TestCase):
    def assert_high_tilt_block(self, result: dict[str, object], axis: str = "pan") -> None:
        self.assertFalse(result["ok"])
        axis_result = result["results"][axis]
        self.assertEqual(axis_result["state"], "blocked")
        self.assertIn("高 Tilt 防撞", axis_result["error"])
        self.assertIn("±1°", axis_result["error"])

    def assert_runner_not_started(
        self,
        runner: dashboard_server.BackgroundActionRunner,
        action: str,
    ) -> None:
        status = runner.status_snapshot()
        self.assertEqual(status["state"], "idle")
        self.assertIsNone(status["operation_id"])
        self.assertIsNone(runner._thread)
        self.assertIsNone(runner.last_result(action))

    def test_apply_control_blocks_pan_for_reported_target_or_trusted_actual_high_tilt(self) -> None:
        high_tilt_states = (
            {"tilt_actual_deg": 64.8, "tilt_target_deg": 65.0},
            {"tilt_actual_deg": 60.0, "tilt_target_deg": 59.5},
        )
        for state in high_tilt_states:
            with self.subTest(**state), installed_action_backend(**state) as (_, motor, runner):
                result = dashboard_server.handle_action(
                    {"action": "apply-control", "control": {"pan": -10.0}}
                )

                self.assert_high_tilt_block(result)
                self.assertEqual(result["state"], "blocked")
                self.assertNotIn("operation_id", result)
                self.assertIn("60°", result["results"]["pan"]["error"])
                self.assertIn("65°", result["results"]["pan"]["error"])
                self.assert_runner_not_started(runner, "apply-control")
                self.assertEqual(motor.move_abs_mdeg_calls, [])

    def test_backend_apply_control_blocks_pan_at_high_tilt_release_boundary(self) -> None:
        backend, motor = make_trusted_backend(
            tilt_actual_deg=60.0,
            tilt_target_deg=59.5,
        )

        result = dashboard_server.RtpaMotionBackend.apply_control(backend, {"pan": -10.0})

        self.assert_high_tilt_block(result)
        self.assertEqual(motor.move_abs_mdeg_calls, [])

    def test_pan_shortcut_is_accepted_then_worker_blocks_reported_or_actual_high_tilt(self) -> None:
        high_tilt_states = (
            {"tilt_actual_deg": 64.8, "tilt_target_deg": 65.0},
            {"tilt_actual_deg": 60.0, "tilt_target_deg": 59.5},
        )
        for state in high_tilt_states:
            with self.subTest(**state), installed_action_backend(**state) as (_, motor, runner):
                started = time.monotonic()
                accepted = dashboard_server.handle_action({"action": "gimbal--10"})
                elapsed = time.monotonic() - started

                self.assertLess(elapsed, 0.5)
                self.assertTrue(accepted["ok"])
                self.assertTrue(accepted["background"])
                self.assertEqual(accepted["state"], "running")
                self.assertIn("operation_id", accepted)
                self.assertTrue(runner.wait_idle(timeout_s=1.0))
                final = runner.last_result("gimbal--10")
                self.assertIsNotNone(final)
                assert final is not None
                self.assert_high_tilt_block(final)
                self.assertEqual(final["state"], "blocked")
                status = runner.status_snapshot()
                self.assertEqual(status["operation_id"], accepted["operation_id"])
                self.assertEqual(status["state"], "failed")
                self.assertEqual(motor.move_abs_mdeg_calls, [])

    def test_tilt_shortcut_blocks_requested_high_tilt_when_pan_is_outside_center(self) -> None:
        with installed_action_backend(
            tilt_actual_deg=55.0,
            tilt_target_deg=55.0,
            pan_actual_deg=-10.0,
            pan_target_deg=-10.0,
        ) as (_, motor, runner):
            started = time.monotonic()
            accepted = dashboard_server.handle_action({"action": "tilt-10"})
            elapsed = time.monotonic() - started

            self.assertLess(elapsed, 0.5)
            self.assertTrue(accepted["ok"])
            self.assertTrue(accepted["background"])
            self.assertEqual(accepted["state"], "running")
            self.assertIn("operation_id", accepted)
            self.assertTrue(runner.wait_idle(timeout_s=1.0))
            final = runner.last_result("tilt-10")
            self.assertIsNotNone(final)
            assert final is not None
            self.assert_high_tilt_block(final, axis="tilt")
            self.assertEqual(final["state"], "blocked")
            self.assertIn("65°", final["results"]["tilt"]["error"])
            status = runner.status_snapshot()
            self.assertEqual(status["operation_id"], accepted["operation_id"])
            self.assertEqual(status["state"], "failed")
            self.assertEqual(motor.move_abs_mdeg_calls, [])

    def test_pan_apply_and_shortcut_are_allowed_after_tilt_release(self) -> None:
        for action in ("apply-control", "gimbal--10"):
            with self.subTest(action=action), installed_action_backend(
                tilt_actual_deg=59.9,
                tilt_target_deg=64.9,
            ) as (_, motor, runner):
                payload = (
                    {"action": action, "control": {"pan": -10.0}}
                    if action == "apply-control"
                    else {"action": action}
                )
                started = time.monotonic()
                result = dashboard_server.handle_action(payload)
                elapsed = time.monotonic() - started

                self.assertTrue(result["ok"])
                if action == "apply-control":
                    self.assertEqual(result["results"]["pan"]["state"], "reached")
                    self.assert_runner_not_started(runner, action)
                else:
                    self.assertLess(elapsed, 0.5)
                    self.assertTrue(result["background"])
                    self.assertEqual(result["state"], "running")
                    self.assertIn("operation_id", result)
                    self.assertTrue(runner.wait_idle(timeout_s=1.0))
                    final = runner.last_result(action)
                    self.assertIsNotNone(final)
                    assert final is not None
                    self.assertTrue(final["ok"])
                    self.assertEqual(final["results"]["pan"]["state"], "reached")
                    status = runner.status_snapshot()
                    self.assertEqual(status["operation_id"], result["operation_id"])
                    self.assertEqual(status["state"], "completed")
                self.assertEqual(motor.move_abs_mdeg_calls, [(0, 10000)])


if __name__ == "__main__":
    unittest.main()
