import contextlib
import io
import importlib.util
import tempfile
import unittest
from pathlib import Path


MODULE_PATH = Path(__file__).with_name("motion_boundary_acceptance.py")
SPEC = importlib.util.spec_from_file_location("motion_boundary_acceptance", MODULE_PATH)
mba = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(mba)


def healthy_status(*, heartbeat=11, height=50.0, tilt=0.0, zero_valid=True, command_ack=10):
    return {
        "rtthread": {
            "stepper_abi": "live",
            "gimbal_abi": "live",
            "runtime": {
                "available": True,
                "version": 1,
                "size": 256,
                "heartbeat": heartbeat,
                "last_error": 0,
            },
        },
        "motion": {
            "turntable": {
                "target": 0.0,
                "actual": 0.0,
                "moving": False,
                "fault": False,
                "zero_valid": zero_valid,
                "enabled": True,
                "last_result": 0,
                "last_error": 0,
                "mks_status": 0,
                "can_error_count": 0,
                "command_seq": command_ack,
                "command_ack": command_ack,
            },
            "height": {
                "target": height,
                "actual": height,
                "moving": False,
                "homing": False,
                "fault": False,
                "zero_valid": zero_valid,
                "enabled": True,
                "last_result": 0,
                "last_error": 0,
                "mks_status": 0,
                "can_error_count": 0,
                "command_seq": command_ack,
                "command_ack": command_ack,
            },
            "pan": {
                "target": 0.0,
                "actual": 0.0,
                "moving": False,
                "fault": False,
                "enabled": True,
                "last_result": 0,
                "last_error": 0,
            },
            "tilt": {
                "target": tilt,
                "actual": tilt,
                "moving": False,
                "fault": False,
                "enabled": True,
                "last_result": 0,
                "last_error": 0,
            },
        },
        "linkage": {
            "available": True,
            "version": 1,
            "size": 192,
            "heartbeat": 99,
            "busy": False,
            "abort_requested": False,
            "fault_flags": 0,
            "last_result": 0,
            "last_error": 0,
        },
        "safety": {"emergency_stop": False},
    }


class StatusParsingTests(unittest.TestCase):
    def test_parse_axis_normalizes_fields(self):
        axis = mba.parse_axis(healthy_status(), "height")
        self.assertEqual(axis.actual, 50.0)
        self.assertEqual(axis.target, 50.0)
        self.assertFalse(axis.busy)
        self.assertTrue(axis.zero_valid)
        self.assertEqual(axis.command_ack, 10)

    def test_parse_axis_rejects_missing_numeric_feedback(self):
        status = healthy_status()
        del status["motion"]["height"]["actual"]
        with self.assertRaisesRegex(mba.StatusError, "height.actual"):
            mba.parse_axis(status, "height")

    def test_emergency_stop_aliases_are_detected(self):
        status = healthy_status()
        status.pop("safety")
        status["motion"]["tilt"]["estop"] = 1
        present, active, sources = mba.read_emergency_stop(status)
        self.assertTrue(present)
        self.assertTrue(active)
        self.assertIn("motion.tilt.estop", sources)


class PreflightTests(unittest.TestCase):
    def test_healthy_preflight_requires_advancing_heartbeat(self):
        result = mba.evaluate_preflight(healthy_status(heartbeat=10), healthy_status(heartbeat=11))
        self.assertTrue(result.ok, result.failures)

    def test_preflight_fails_closed_when_estop_signal_missing(self):
        first = healthy_status(heartbeat=10)
        second = healthy_status(heartbeat=11)
        first.pop("safety")
        second.pop("safety")
        result = mba.evaluate_preflight(first, second)
        self.assertIn("emergency-stop signal missing", result.failures)

    def test_preflight_rejects_stale_heartbeat_bad_abi_estop_fault_and_zero(self):
        first = healthy_status(heartbeat=10)
        second = healthy_status(heartbeat=10, zero_valid=False)
        second["rtthread"]["gimbal_abi"] = "mock"
        second["safety"]["emergency_stop"] = True
        second["motion"]["pan"]["fault"] = True
        result = mba.evaluate_preflight(first, second)
        text = " | ".join(result.failures)
        self.assertIn("heartbeat did not advance", text)
        self.assertIn("gimbal ABI is not live", text)
        self.assertIn("emergency stop is active", text)
        self.assertIn("pan fault", text)
        self.assertIn("zero_valid", text)


class CommandGateTests(unittest.TestCase):
    def test_action_requires_armed_and_exact_second_confirmation(self):
        self.assertFalse(mba.action_gate(False, mba.SAFETY_CONFIRMATION).allowed)
        self.assertFalse(mba.action_gate(True, "yes").allowed)
        self.assertTrue(mba.action_gate(True, mba.SAFETY_CONFIRMATION).allowed)

    def test_scan4_is_always_blocked(self):
        decision = mba.validate_command("scan4", {}, healthy_status())
        self.assertFalse(decision.allowed)
        self.assertIn("disabled", decision.reason)

    def test_low_height_negative_tilt_is_rejected_and_above_20_is_allowed(self):
        low = mba.validate_command("move", {"axis": "tilt", "target": -5.0}, healthy_status(height=20.0))
        high = mba.validate_command("move", {"axis": "tilt", "target": -5.0}, healthy_status(height=20.1))
        self.assertFalse(low.allowed)
        self.assertTrue(high.allowed)

    def test_height_descent_to_low_zone_requires_nonnegative_tilt(self):
        status = healthy_status(height=25.0, tilt=-1.0)
        decision = mba.validate_command("move", {"axis": "height", "target": 20.0}, status)
        self.assertFalse(decision.allowed)

    def test_out_of_range_targets_are_rejected(self):
        for axis, target in (("height", -0.1), ("height", 399.1), ("pan", 180.1), ("tilt", -180.1)):
            with self.subTest(axis=axis, target=target):
                self.assertFalse(mba.validate_command("move", {"axis": axis, "target": target}, healthy_status()).allowed)

    def test_turntable_move_requires_valid_zero(self):
        decision = mba.validate_command(
            "move", {"axis": "turntable", "target": 10.0}, healthy_status(zero_valid=False)
        )
        self.assertFalse(decision.allowed)
        self.assertIn("zero_valid", decision.reason)

    def test_only_motion_suites_require_action_gate(self):
        self.assertFalse(mba.suite_requires_action_gate("can-probe"))
        self.assertFalse(mba.suite_requires_action_gate("boundary-plan"))
        self.assertTrue(mba.suite_requires_action_gate("turntable"))
        self.assertTrue(mba.suite_requires_action_gate("height-recovery"))

    def test_cli_rejects_nonpositive_timing_and_negative_roundtrips(self):
        parser = mba.build_parser()
        for argv in (
            ["--poll-interval", "0"],
            ["--http-timeout", "-1"],
            ["--random-roundtrips", "-1"],
        ):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    parser.parse_args(argv)


class MotionDecisionTests(unittest.TestCase):
    def test_busy_is_pending_not_failure(self):
        status = healthy_status()
        status["motion"]["height"].update(actual=49.0, target=50.0, moving=True)
        decision = mba.judge_motion(status, "height", 50.0, 0.1, observed_motion=True)
        self.assertEqual(decision.state, "pending")

    def test_reached_uses_axis_tolerance(self):
        status = healthy_status()
        status["motion"]["height"].update(actual=49.91, target=50.0)
        decision = mba.judge_motion(status, "height", 50.0, 0.1, observed_motion=True)
        self.assertEqual(decision.state, "reached")

    def test_target_mismatch_is_stacking_failure(self):
        status = healthy_status()
        status["motion"]["turntable"].update(actual=5.0, target=10.0)
        decision = mba.judge_motion(status, "turntable", 5.0, 0.3, observed_motion=True)
        self.assertEqual(decision.state, "fatal")
        self.assertIn("target mismatch", decision.reason)

    def test_busy_axis_with_old_target_remains_pending(self):
        status = healthy_status()
        status["motion"]["height"].update(target=50.0, actual=50.0, moving=True)
        decision = mba.judge_motion(status, "height", 51.0, 0.1, observed_motion=True)
        self.assertEqual(decision.state, "pending")

    def test_idle_without_motion_or_arrival_is_false_success(self):
        status = healthy_status()
        status["motion"]["pan"].update(actual=0.0, target=5.0)
        decision = mba.judge_motion(status, "pan", 5.0, 0.5, observed_motion=False)
        self.assertEqual(decision.state, "fatal")
        self.assertIn("false success", decision.reason)

    def test_stable_arrival_pair_requires_fresh_heartbeat_and_small_position_delta(self):
        self.assertTrue(mba.stable_arrival_pair(10.02, 10.04, 100, 101, 0.1))
        self.assertFalse(mba.stable_arrival_pair(9.91, 10.09, 100, 101, 0.1))
        self.assertFalse(mba.stable_arrival_pair(10.02, 10.03, 100, 100, 0.1))

    def test_height_home_confirmation_requires_homing_or_new_command_ack(self):
        before = mba.parse_axis(healthy_status(command_ack=10), "height")
        stale = mba.parse_axis(healthy_status(command_ack=10, height=0.0), "height")
        fresh = mba.parse_axis(healthy_status(command_ack=11, height=0.0), "height")
        self.assertFalse(mba.home_confirmation_fresh(before, stale, False))
        self.assertTrue(mba.home_confirmation_fresh(before, fresh, False))
        self.assertFalse(mba.home_confirmation_fresh(before, stale, True))

    def test_stepper_command_progress_requires_exactly_one_seq_ack(self):
        before = mba.parse_axis(healthy_status(command_ack=10), "height")
        accepted = mba.parse_axis(healthy_status(command_ack=11), "height")
        duplicated = mba.parse_axis(healthy_status(command_ack=12), "height")
        self.assertTrue(mba.evaluate_stepper_command_progress(before, accepted).allowed)
        self.assertFalse(mba.evaluate_stepper_command_progress(before, duplicated).allowed)

    def test_inactive_axis_drift_stops_run(self):
        before = healthy_status()
        after = healthy_status()
        after["motion"]["tilt"]["actual"] = 1.0
        drift = mba.detect_inactive_axis_drift(before, after, active_axis="pan")
        self.assertIn("tilt", drift)

    def test_can_probe_rejects_error_counter_change(self):
        baseline = healthy_status()
        current = healthy_status()
        baseline["motion"]["height"].update(node_id=2, can_error_count=3)
        current["motion"]["height"].update(node_id=2, can_error_count=4)
        decision = mba.evaluate_can_probe_sample(baseline, current, "height", 2)
        self.assertFalse(decision.allowed)
        self.assertIn("can_error_count changed", decision.reason)

    def test_can_probe_accepts_stable_node_feedback(self):
        baseline = healthy_status()
        current = healthy_status()
        baseline["motion"]["turntable"].update(node_id=1, can_error_count=0)
        current["motion"]["turntable"].update(node_id=1, can_error_count=0)
        self.assertTrue(mba.evaluate_can_probe_sample(baseline, current, "turntable", 1).allowed)


class PlanGenerationTests(unittest.TestCase):
    def test_turntable_matrix_contains_requested_angles(self):
        targets = [step.target for step in mba.turntable_steps() if step.kind == "move"]
        self.assertEqual(targets, [1.0, -1.0, 10.0, -10.0, 45.0, -45.0, 90.0, -90.0, 0.0])

    def test_height_plan_contains_key_points_and_is_deterministic(self):
        first = mba.height_steps(seed=260712, random_roundtrips=4)
        second = mba.height_steps(seed=260712, random_roundtrips=4)
        self.assertEqual(first, second)
        targets = [step.target for step in first if step.kind == "move"]
        for point in (0, 1, 5, 10, 20, 21, 25, 50, 375, 390, 399):
            self.assertIn(float(point), targets)
        self.assertEqual(first[0].kind, "home")

    def test_can_probe_is_100_samples_for_two_nodes(self):
        plan = mba.can_probe_steps()
        self.assertEqual(len(plan), 200)
        self.assertEqual({step.node_id for step in plan}, {1, 2})

    def test_collision_boundary_plan_is_manual_only(self):
        plan = mba.collision_boundary_plan()
        self.assertTrue(plan)
        self.assertTrue(all(step.manual_observation and step.kind == "manual" for step in plan))

    def test_height_recovery_plan_is_staged_and_returns_to_zero_each_time(self):
        plan = mba.height_recovery_steps(rounds=2, levels=(1.0, 2.0, 5.0))
        self.assertEqual(plan[0], mba.Step("home", "height", 0.0, label="real height home"))
        targets = [step.target for step in plan[1:]]
        self.assertEqual(targets, [1.0, 0.0, 1.0, 0.0, 2.0, 0.0, 2.0, 0.0, 5.0, 0.0, 5.0, 0.0])


class MksDiagnosticTests(unittest.TestCase):
    SAMPLE = (
        "mks_diag1 run_ret=0 run=1(stopped) error_ret=0  error_raw=27436  "
        "error_mdeg=192909 enable_ret=0 enabled=0 io_ret=0 io=0x0b "
        "in1=1 in2=1 out1=0 out2=1 position_ret=0  "
        "raw_motor=0x000000000000048e  logical=-0x000000000000048e  um=-711\n"
    )

    def test_parse_mks_diag_extracts_signed_driver_state(self):
        diag = mba.parse_mks_diag(self.SAMPLE)
        self.assertEqual(diag.run, 1)
        self.assertEqual(diag.error_raw, 27436)
        self.assertFalse(diag.enabled)
        self.assertEqual(diag.position_um, -711)

    def test_mks_diag_gate_requires_stopped_enabled_and_small_following_error(self):
        blocked = mba.evaluate_mks_diag(mba.parse_mks_diag(self.SAMPLE))
        self.assertFalse(blocked.allowed)
        self.assertIn("following-position error", blocked.reason)
        healthy = mba.MksDiag(0, 1, 0, 100, 0, True, 0, 0, -12)
        self.assertTrue(mba.evaluate_mks_diag(healthy).allowed)
        self.assertFalse(mba.evaluate_mks_diag(mba.MksDiag(0, 1, 0, 600, 0, True, 0, 0, 0), 512).allowed)
        self.assertFalse(mba.evaluate_mks_diag(mba.MksDiag(0, 1, 0, 100, 0, True, -2, 0, 0)).allowed)

    def test_mks_position_must_match_expected_height(self):
        matching = mba.MksDiag(0, 1, 0, 100, 0, True, 0, 0, 50020)
        self.assertTrue(mba.evaluate_mks_position(matching, 50.0, 0.1).allowed)
        self.assertFalse(mba.evaluate_mks_position(matching, 49.0, 0.1).allowed)

    def test_mks_diag_parser_rejects_incomplete_output(self):
        with self.assertRaisesRegex(mba.StatusError, "mks_diag1 output"):
            mba.parse_mks_diag("mks_diag1 run_ret=0")

    def test_parse_mks_stall_requires_successful_clear_state(self):
        stall = mba.parse_mks_stall("mks_stall1 ret=0 status=0\n")
        self.assertEqual(stall, mba.MksStall(0, 0))
        self.assertTrue(mba.evaluate_mks_stall(stall).allowed)
        self.assertFalse(mba.evaluate_mks_stall(mba.MksStall(0, 1)).allowed)
        self.assertFalse(mba.evaluate_mks_stall(mba.MksStall(-2, 0)).allowed)


class ExecutionGuardTests(unittest.TestCase):
    def test_http_client_guard_blocks_before_request(self):
        class NoNetworkClient(mba.HttpClient):
            def __init__(self):
                super().__init__("http://example.invalid", 1.0, False, mba.SAFETY_CONFIRMATION)
                self.request_count = 0

            def _request(self, method, path, payload=None):
                self.request_count += 1
                return {"ok": True}

        client = NoNetworkClient()
        with self.assertRaisesRegex(mba.AcceptanceStop, "internal POST guard"):
            client.post_action("apply-control", {"height": 50.0})
        self.assertEqual(client.request_count, 0)
        self.assertEqual(client.post_count, 0)

    def test_readonly_mks_diag_does_not_require_motion_arm_gate(self):
        class ReadOnlyClient(mba.HttpClient):
            def __init__(self):
                super().__init__("http://example.invalid", 1.0, False, "")
                self.requests = []

            def _request(self, method, path, payload=None):
                self.requests.append((method, path, payload))
                return {"ok": True, "output": MksDiagnosticTests.SAMPLE, "requires_confirmation": False}

        client = ReadOnlyClient()
        diag = client.get_mks_diag()
        self.assertEqual(diag.error_raw, 27436)
        self.assertEqual(client.post_count, 0)
        self.assertEqual(client.requests[0][0:2], ("POST", "/api/msh"))

    def test_readonly_mks_stall_does_not_require_motion_arm_gate(self):
        class ReadOnlyClient(mba.HttpClient):
            def __init__(self):
                super().__init__("http://example.invalid", 1.0, False, "")

            def _request(self, method, path, payload=None):
                return {"ok": True, "output": "mks_stall1 ret=0 status=0\n", "requires_confirmation": False}

        client = ReadOnlyClient()
        self.assertEqual(client.get_mks_stall(), mba.MksStall(0, 0))
        self.assertEqual(client.post_count, 0)

    def test_height_stop_uses_two_phase_msh_confirmation_without_motion_retry(self):
        class StopClient(mba.HttpClient):
            def __init__(self):
                super().__init__("http://example.invalid", 1.0, True, mba.SAFETY_CONFIRMATION)
                self.requests = []

            def _request(self, method, path, payload=None):
                self.requests.append((method, path, payload))
                if len(self.requests) == 1:
                    return {"ok": False, "requires_confirmation": True, "confirm_token": "stop-token"}
                return {"ok": True, "requires_confirmation": True, "output": "mks_stop1 ret=0\n"}

        client = StopClient()
        result = client.stop_height()
        self.assertTrue(result["ok"])
        self.assertEqual(client.post_count, 0)
        self.assertEqual(client.stop_count, 1)
        self.assertEqual(client.requests[1][2]["confirm_token"], "stop-token")

    def test_motion_step_posts_exactly_once_and_only_polls_status(self):
        pre = healthy_status(height=50.0)
        reached = healthy_status(heartbeat=12, height=50.0)
        reached["motion"]["pan"].update(target=5.0, actual=5.0)
        reached2 = healthy_status(heartbeat=13, height=50.0)
        reached2["motion"]["pan"].update(target=5.0, actual=5.0)

        class ScriptedClient:
            def __init__(self):
                self.statuses = [pre, reached, reached2]
                self.post_count = 0

            def get_status(self):
                return self.statuses.pop(0)

            def post_action(self, action, control=None):
                self.post_count += 1
                return {"ok": True, "results": {"pan": {"ok": True, "state": "reached"}}}

        client = ScriptedClient()
        with tempfile.TemporaryDirectory() as tmp:
            reporter = mba.Reporter(Path(tmp), "gimbal")
            mba._run_motion_step(
                client, reporter, mba.Step("move", "pan", 5.0, label="single dispatch"),
                index=1, timeout=1.0, home_timeout=1.0, poll=0.0,
            )
        self.assertEqual(client.post_count, 1)

    def test_height_motion_requires_mks_gate_before_and_after_single_dispatch(self):
        pre = healthy_status(height=50.0)
        reached = healthy_status(heartbeat=12, height=51.0, command_ack=11)
        reached2 = healthy_status(heartbeat=13, height=51.0, command_ack=11)
        diags = [
            mba.MksDiag(0, 1, 0, 100, 0, True, 0, 0, 50000),
            mba.MksDiag(0, 1, 0, 100, 0, True, 0, 0, 51000),
            mba.MksDiag(0, 1, 0, 100, 0, True, 0, 0, 51000),
        ]
        stall = mba.MksStall(0, 0)

        class ScriptedClient:
            def __init__(self):
                self.statuses = [pre, reached, reached2]
                self.post_count = 0
                self.diag_count = 0
                self.stall_count = 0

            def get_status(self):
                return self.statuses.pop(0)

            def get_mks_diag(self):
                self.diag_count += 1
                return diags.pop(0)

            def get_mks_stall(self):
                self.stall_count += 1
                return stall

            def post_action(self, action, control=None):
                self.post_count += 1
                return {"ok": True, "results": {"height": {"ok": True, "state": "pending"}}}

        client = ScriptedClient()
        with tempfile.TemporaryDirectory() as tmp:
            reporter = mba.Reporter(Path(tmp), "height-recovery")
            mba._run_motion_step(
                client,
                reporter,
                mba.Step("move", "height", 51.0, label="guarded height move"),
                index=1,
                timeout=1.0,
                home_timeout=1.0,
                poll=0.0,
            )
        self.assertEqual(client.post_count, 1)
        self.assertEqual(client.diag_count, 3)
        self.assertEqual(client.stall_count, 3)

    def test_height_motion_does_not_dispatch_when_mks_gate_fails(self):
        pre = healthy_status(height=50.0)
        bad_diag = mba.MksDiag(0, 1, 0, 5000, 0, True, 0, 0, 50000)

        class BlockedClient:
            def __init__(self):
                self.post_count = 0

            def get_status(self):
                return pre

            def get_mks_diag(self):
                return bad_diag

            def get_mks_stall(self):
                return mba.MksStall(0, 0)

            def post_action(self, action, control=None):
                self.post_count += 1
                return {"ok": True}

        client = BlockedClient()
        with tempfile.TemporaryDirectory() as tmp:
            reporter = mba.Reporter(Path(tmp), "height-recovery")
            with self.assertRaisesRegex(mba.AcceptanceStop, "following-position error"):
                mba._run_motion_step(
                    client,
                    reporter,
                    mba.Step("move", "height", 51.0, label="blocked height move"),
                    index=1,
                    timeout=1.0,
                    home_timeout=1.0,
                    poll=0.0,
                )
        self.assertEqual(client.post_count, 0)

    def test_height_failure_sends_one_safety_stop_and_does_not_retry_motion(self):
        pre = healthy_status(height=50.0)
        faulted = healthy_status(heartbeat=12, height=50.2)
        faulted["motion"]["height"].update(target=51.0, fault=True, last_result=5, last_error=5)
        diag = mba.MksDiag(0, 1, 0, 100, 0, True, 0, 0, 50000)

        class FailingClient:
            def __init__(self):
                self.statuses = [pre, faulted, faulted]
                self.post_count = 0
                self.stop_count = 0

            def get_status(self):
                return self.statuses.pop(0)

            def get_mks_diag(self):
                return diag

            def get_mks_stall(self):
                return mba.MksStall(0, 0)

            def post_action(self, action, control=None):
                self.post_count += 1
                return {"ok": True, "results": {"height": {"ok": True, "state": "pending"}}}

            def stop_height(self):
                self.stop_count += 1
                return {"ok": True}

        client = FailingClient()
        with tempfile.TemporaryDirectory() as tmp:
            reporter = mba.Reporter(Path(tmp), "height-recovery")
            with self.assertRaisesRegex(mba.AcceptanceStop, "fault asserted"):
                mba._run_motion_step(
                    client,
                    reporter,
                    mba.Step("move", "height", 51.0, label="faulted height move"),
                    index=1,
                    timeout=1.0,
                    home_timeout=1.0,
                    poll=0.0,
                )
        self.assertEqual(client.post_count, 1)
        self.assertEqual(client.stop_count, 1)


class MotionSmokeScriptStaticTest(unittest.TestCase):
    def test_scan4_ignores_stale_terminal_capture_state_during_start_grace(self):
        script = (Path(__file__).parents[1] / "tools" / "motion_smoke_test.ps1").read_text(encoding="utf-8")

        self.assertIn("$sawFreshStart", script)
        self.assertIn("$terminalBelongsToScan", script)
        self.assertIn("$linkageComplete", script)
        self.assertIn("$linkage.capture_ready_seq -eq 4", script)
        self.assertIn("$linkage.capture_done_seq -eq 4", script)
        self.assertIn("$linkage.fault_flags -eq 0", script)


if __name__ == "__main__":
    unittest.main()
