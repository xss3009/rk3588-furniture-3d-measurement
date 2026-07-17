import copy
import importlib.util
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock


MODULE_PATH = Path(__file__).resolve().parents[1] / "tools" / "board_motion_acceptance.py"
SPEC = importlib.util.spec_from_file_location("board_motion_acceptance", MODULE_PATH)
bma = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = bma
assert SPEC.loader is not None
SPEC.loader.exec_module(bma)


AXES = ("turntable", "height", "pan", "tilt")


def healthy_status(
    *,
    heartbeat=10,
    positions=None,
    targets=None,
    moving=(),
    fault=(),
    command_seq=10,
    command_ack=None,
    session_dir="old-session",
    capture_state="idle",
    capture_busy=False,
    linkage=None,
    rgb_frames=100,
    depth_frames=200,
    camera_live=True,
    background_busy=False,
    background_state=None,
):
    positions = dict(positions or {})
    targets = dict(targets or positions)
    command_ack = command_seq if command_ack is None else command_ack
    units = {"turntable": "deg", "height": "mm", "pan": "deg", "tilt": "deg"}
    motion = {}
    for axis in AXES:
        actual = float(positions.get(axis, 0.0))
        target = float(targets.get(axis, actual))
        state = {
            "target": target,
            "actual": actual,
            "error": actual - target,
            "unit": units[axis],
            "moving": axis in moving,
            "homing": False,
            "fault": axis in fault,
            "enabled": True,
            "zero_valid": True if axis in {"turntable", "height"} else None,
            "last_result": 0,
            "last_error": 0,
        }
        if axis in {"turntable", "height"}:
            state.update(
                {
                    "command_seq": command_seq,
                    "command_ack": command_ack,
                    "can_error_count": 0,
                }
            )
        motion[axis] = state

    linkage_state = {
        "available": True,
        "version": 1,
        "size": 192,
        "update_seq": 2,
        "busy": False,
        "task_type": 0,
        "task_state": 0,
        "capture_index": 0,
        "capture_ready_seq": 0,
        "capture_done_seq": 0,
        "moving_flags": 0,
        "fault_flags": 0,
        "block_reason": 0,
        "abort_requested": False,
    }
    linkage_state.update(linkage or {})
    return {
        "time": f"sample-{heartbeat}",
        "rtthread": {
            "stepper_abi": "live",
            "gimbal_abi": "live",
            "runtime": {
                "available": True,
                "version": 1,
                "size": 256,
                "heartbeat": heartbeat,
            },
        },
        "motion": motion,
        "linkage": linkage_state,
        "safety": {"emergency_stop": False},
        "background_action": {
            "busy": background_busy,
            "state": background_state or ("running" if background_busy else "idle"),
            "action": "scan-4" if background_busy else "",
        },
        "vision": {
            "camera_status": {
                "state": "online" if camera_live else "stale",
                "rgb_live": camera_live,
                "depth_live": camera_live,
                "rgb": {"frame_count": rgb_frames, "live": camera_live},
                "depth": {"frame_count": depth_frames, "live": camera_live},
                "raw": {"frame_count": rgb_frames, "depth_frame_count": depth_frames},
            },
            "capture": {
                "busy": capture_busy,
                "state": capture_state,
                "step": "capture" if capture_busy else "",
                "angle_deg": None,
                "session_dir": session_dir,
                "error": "",
            },
        },
    }


class ScriptedTransport:
    def __init__(self, statuses, responses=()):
        self.statuses = [copy.deepcopy(item) for item in statuses]
        self.responses = [copy.deepcopy(item) for item in responses]
        self.requests = []

    def request(self, method, path, payload=None):
        self.requests.append((method, path, copy.deepcopy(payload)))
        if method == "GET" and path == "/api/status":
            if not self.statuses:
                raise AssertionError("unexpected GET /api/status")
            return self.statuses.pop(0)
        if method == "POST" and path == "/api/action":
            if not self.responses:
                raise AssertionError("unexpected POST /api/action")
            return self.responses.pop(0)
        raise AssertionError(f"unexpected request: {method} {path}")


class AdvancingClock:
    def __init__(self, step=0.05):
        self.value = 0.0
        self.step = step

    def __call__(self):
        self.value += self.step
        return self.value


def make_reporter():
    stream = io.StringIO()
    return bma.JsonlReporter(stream), stream


def axis_ranges(**values):
    return {name: bma.AxisRange(float(low), float(high)) for name, (low, high) in values.items()}


def config(mode="preflight", *, execute=False, axes=(), ranges=None):
    return bma.Config(
        mode=mode,
        execute=execute,
        confirmation=bma.EXECUTION_CONFIRMATION if execute else "",
        axes=tuple(axes),
        ranges=dict(ranges or {}),
        poll_interval=0.01,
        timeout=1.0,
        scan_timeout=2.0,
    )


class CliSafetyTests(unittest.TestCase):
    def test_axis_range_accepts_feedback_tolerance_without_relaxing_declared_limit(self):
        allowed = bma.AxisRange(0.0, 25.1)

        self.assertFalse(allowed.contains(25.106))
        self.assertTrue(allowed.contains(25.106, tolerance=0.1))
        self.assertFalse(allowed.contains(25.201, tolerance=0.1))

    def test_default_cli_is_read_only_preflight(self):
        parsed = bma.parse_args([])
        self.assertEqual(parsed.mode, "preflight")
        self.assertFalse(parsed.execute)
        self.assertEqual(parsed.axes, ())

    def test_execute_requires_exact_confirmation_axes_and_matching_ranges(self):
        with self.assertRaisesRegex(bma.ConfigurationError, "confirmation"):
            bma.parse_args(
                [
                    "--mode",
                    "height",
                    "--execute",
                    "--axes",
                    "height",
                    "--range",
                    "height:0:100",
                ]
            )
        parsed = bma.parse_args(
            [
                "--mode",
                "height",
                "--execute",
                "--confirm",
                bma.EXECUTION_CONFIRMATION,
                "--axes",
                "height",
                "--range",
                "height:0:100",
            ]
        )
        self.assertTrue(parsed.execute)
        self.assertEqual(parsed.axes, ("height",))

    def test_motion_suite_rejects_missing_or_extra_axis_range(self):
        with self.assertRaisesRegex(bma.ConfigurationError, "axes"):
            bma.parse_args(["--mode", "pan-tilt", "--axes", "pan", "--range", "pan:-5:5"])
        with self.assertRaisesRegex(bma.ConfigurationError, "range"):
            bma.parse_args(
                [
                    "--mode",
                    "height",
                    "--axes",
                    "height",
                    "--range",
                    "height:0:100",
                    "--range",
                    "pan:-5:5",
                ]
            )

    def test_range_parser_rejects_nonfinite_reversed_and_physical_overflow(self):
        for value in ("height:nan:10", "height:20:10", "height:0:400"):
            with self.subTest(value=value), self.assertRaises(bma.ConfigurationError):
                bma.parse_axis_range(value)


class PlanTests(unittest.TestCase):
    def test_manual_motion_plans_are_single_axis_and_deterministic(self):
        height = config("height", axes=("height",), ranges=axis_ranges(height=(10, 20)))
        self.assertEqual([step.target for step in bma.build_plan(height)], [10.0, 20.0, 10.0])

        pan_tilt = config(
            "pan-tilt",
            axes=("pan", "tilt"),
            ranges=axis_ranges(pan=(-5, 5), tilt=(0, 10)),
        )
        steps = bma.build_plan(pan_tilt)
        self.assertTrue(steps)
        self.assertTrue(all(step.axis in {"pan", "tilt"} for step in steps))
        self.assertTrue(all(step.action == "apply-control" for step in steps))

    def test_collision_plan_contains_backend_rejection_checks_and_safe_restore(self):
        cfg = config(
            "collision",
            axes=("height", "pan", "tilt"),
            ranges=axis_ranges(height=(20, 30), pan=(-5, 5), tilt=(-5, 70)),
        )
        steps = bma.build_plan(cfg)
        rejected = [step for step in steps if step.expect_reject]
        self.assertEqual([(step.axis, step.target) for step in rejected], [("height", 20.0), ("tilt", -5.0), ("pan", -5.0)])
        descent_index = next(index for index, step in enumerate(steps) if step.label == "enter low-height guard zone")
        safe_tilt = steps[descent_index - 1]
        self.assertEqual(safe_tilt.axis, "tilt")
        self.assertGreaterEqual(safe_tilt.target, 5.0)
        self.assertEqual((steps[-2].axis, steps[-2].target), ("tilt", 0.0))
        self.assertEqual((steps[-1].axis, steps[-1].target), ("pan", 0.0))

    def test_scan4_plan_is_exactly_three_serial_rounds(self):
        cfg = config(
            "scan4",
            axes=AXES,
            ranges=axis_ranges(turntable=(-180, 180), height=(0, 399), pan=(-10, 10), tilt=(0, 90)),
        )
        steps = bma.build_plan(cfg)
        self.assertEqual(len(steps), 3)
        self.assertEqual([step.round_index for step in steps], [1, 2, 3])
        self.assertTrue(all(step.action == "scan-4" for step in steps))


class EvidenceAndPreflightTests(unittest.TestCase):
    def test_evidence_records_axis_ack_linkage_token_and_camera_frames(self):
        status = healthy_status(command_seq=17, command_ack=16)
        status["motion"]["height"].update(
            {
                "can_error_count": 3,
                "mks_status": 7,
                "position_warning": True,
                "target_confirm_pending": True,
                "target_confirm_reason": "feedback_pending",
                "node_id": 2,
            }
        )
        evidence = bma.extract_evidence(status)
        height = evidence["axes"]["height"]
        for field in (
            "target",
            "actual",
            "error",
            "moving",
            "fault",
            "zero_valid",
            "command_seq",
            "command_ack",
            "can_error_count",
            "mks_status",
            "position_warning",
            "target_confirm_pending",
            "target_confirm_reason",
            "node_id",
        ):
            self.assertIn(field, height)
        self.assertEqual(height["can_error_count"], 3)
        self.assertEqual(height["node_id"], 2)
        self.assertEqual(evidence["linkage_token"]["capture_ready_seq"], 0)
        self.assertEqual(evidence["camera_frames"]["rgb"], 100)
        self.assertEqual(evidence["camera_frames"]["depth"], 200)

    def test_preflight_fails_closed_on_fault_stale_heartbeat_or_scan_camera(self):
        cfg = config("preflight")
        stale = bma.evaluate_preflight(healthy_status(heartbeat=1), healthy_status(heartbeat=1), cfg)
        self.assertFalse(stale.ok)
        self.assertIn("heartbeat", " ".join(stale.failures))

        faulty = bma.evaluate_preflight(
            healthy_status(heartbeat=1), healthy_status(heartbeat=2, fault=("height",)), cfg
        )
        self.assertFalse(faulty.ok)
        self.assertIn("height fault", " ".join(faulty.failures))

        scan_cfg = config(
            "scan4",
            axes=AXES,
            ranges=axis_ranges(turntable=(-180, 180), height=(0, 399), pan=(-10, 10), tilt=(0, 90)),
        )
        camera = bma.evaluate_preflight(
            healthy_status(heartbeat=1), healthy_status(heartbeat=2, camera_live=False), scan_cfg
        )
        self.assertFalse(camera.ok)
        self.assertIn("camera", " ".join(camera.failures).lower())

    def test_preflight_treats_real_background_action_state_as_busy(self):
        result = bma.evaluate_preflight(
            healthy_status(heartbeat=1),
            healthy_status(heartbeat=2, background_state="running"),
            config("preflight"),
        )
        self.assertFalse(result.ok)
        self.assertIn("background action", " ".join(result.failures))

    def test_preflight_allows_feedback_inside_axis_tolerance_at_declared_boundary(self):
        cfg = config(
            "height",
            axes=("height",),
            ranges=axis_ranges(height=(0.0, 25.1)),
        )
        first = healthy_status(
            heartbeat=1,
            positions={"height": 25.106},
            targets={"height": 25.106},
        )
        second = healthy_status(
            heartbeat=2,
            positions={"height": 25.106},
            targets={"height": 25.106},
        )

        result = bma.evaluate_preflight(first, second, cfg)

        self.assertTrue(result.ok, result.failures)

    def test_preflight_never_extends_physical_limit_with_arrival_tolerance(self):
        cfg = config(
            "height",
            axes=("height",),
            ranges=axis_ranges(height=(0.0, 399.0)),
        )
        first = healthy_status(heartbeat=1, positions={"height": 399.05})
        second = healthy_status(heartbeat=2, positions={"height": 399.05})

        result = bma.evaluate_preflight(first, second, cfg)

        self.assertFalse(result.ok)
        self.assertIn("physical", " ".join(result.failures).lower())


class RunnerTests(unittest.TestCase):
    def test_dry_run_performs_only_status_gets_and_emits_jsonl(self):
        cfg = config("height", axes=("height",), ranges=axis_ranges(height=(0, 100)))
        transport = ScriptedTransport(
            [
                healthy_status(heartbeat=1, positions={"height": 50}),
                healthy_status(heartbeat=2, positions={"height": 50}),
            ]
        )
        reporter, stream = make_reporter()
        summary = bma.AcceptanceRunner(
            transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        ).run(cfg)

        self.assertTrue(summary["ok"])
        self.assertTrue(summary["dry_run"])
        self.assertEqual([request[0] for request in transport.requests], ["GET", "GET"])
        rows = [json.loads(line) for line in stream.getvalue().splitlines()]
        run_start = next(row for row in rows if row.get("event") == "run_start")
        self.assertRegex(run_start["script_sha256"], r"^[0-9a-f]{64}$")
        self.assertIn("script_path", run_start)
        self.assertEqual(run_start["tolerances"], bma.TOLERANCES)
        self.assertEqual(run_start["http_timeout"], cfg.http_timeout)
        self.assertEqual(run_start["poll_interval"], cfg.poll_interval)
        self.assertEqual(run_start["motion_timeout"], cfg.timeout)
        self.assertEqual(rows[-1]["event"], "summary")
        self.assertTrue(any(row.get("event") == "plan" for row in rows))
        status_row = next(row for row in rows if row.get("event") == "status")
        self.assertIn("command_ack", status_row["evidence"]["axes"]["height"])

    def test_status_check_aborts_on_stepper_can_error_evidence(self):
        status = healthy_status(heartbeat=3)
        status["motion"]["height"]["can_error_count"] = 1
        evidence = bma.extract_evidence(status)
        reporter, _ = make_reporter()
        runner = bma.AcceptanceRunner(
            ScriptedTransport([]), reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        )

        with self.assertRaisesRegex(bma.AcceptanceAbort, "height.*CAN"):
            runner._check_status(
                status,
                evidence,
                config("height", axes=("height",), ranges=axis_ranges(height=(0, 100))),
            )

    def test_declared_range_does_not_abort_transient_motion_overshoot(self):
        cfg = config(
            "pan-tilt",
            axes=("pan", "tilt"),
            ranges=axis_ranges(pan=(-10, 10), tilt=(-5, 65)),
        )
        reporter, _ = make_reporter()
        runner = bma.AcceptanceRunner(
            ScriptedTransport([]), reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        )
        moving = healthy_status(
            heartbeat=3,
            positions={"tilt": -5.7},
            targets={"tilt": -5.0},
            moving=("tilt",),
        )

        runner._check_status(moving, bma.extract_evidence(moving), cfg)

        stopped = healthy_status(
            heartbeat=4,
            positions={"tilt": -5.7},
            targets={"tilt": -5.0},
        )
        with self.assertRaisesRegex(bma.AcceptanceAbort, "tilt actual"):
            runner._check_status(stopped, bma.extract_evidence(stopped), cfg)

    def test_manual_steps_wait_for_two_stable_arrival_samples_before_next_post(self):
        cfg = config(
            "height",
            execute=True,
            axes=("height",),
            ranges=axis_ranges(height=(10, 20)),
        )
        statuses = [
            healthy_status(heartbeat=1, positions={"height": 15}, command_seq=10),
            healthy_status(heartbeat=2, positions={"height": 15}, command_seq=10),
        ]
        heartbeat = 3
        seq = 10
        current = 15.0
        for target in (10.0, 20.0, 10.0):
            seq += 1
            statuses.extend(
                [
                    healthy_status(
                        heartbeat=heartbeat,
                        positions={"height": current},
                        targets={"height": target},
                        moving=("height",),
                        command_seq=seq,
                    ),
                    healthy_status(
                        heartbeat=heartbeat + 1,
                        positions={"height": target},
                        targets={"height": target},
                        command_seq=seq,
                    ),
                    healthy_status(
                        heartbeat=heartbeat + 2,
                        positions={"height": target},
                        targets={"height": target},
                        command_seq=seq,
                    ),
                ]
            )
            heartbeat += 3
            current = target
        responses = [{"ok": True, "state": "accepted", "results": {"height": {"ok": True}}}] * 3
        transport = ScriptedTransport(statuses, responses)
        reporter, _ = make_reporter()
        summary = bma.AcceptanceRunner(
            transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        ).run(cfg)

        self.assertTrue(summary["ok"], summary)
        posts = [(index, request) for index, request in enumerate(transport.requests) if request[0] == "POST"]
        self.assertEqual(len(posts), 3)
        for _, request in posts:
            self.assertEqual(request[1], "/api/action")
            self.assertEqual(len(request[2]["control"]), 1)
        for (left, _), (right, _) in zip(posts, posts[1:]):
            self.assertGreaterEqual(sum(req[0] == "GET" for req in transport.requests[left + 1 : right]), 2)

    def test_pending_target_and_forward_command_seq_are_accepted_before_real_arrival(self):
        cfg = config(
            "height",
            execute=True,
            axes=("height",),
            ranges=axis_ranges(height=(0, 25)),
        )
        before_status = healthy_status(
            heartbeat=2,
            positions={"height": 0},
            targets={"height": 0},
            command_seq=10,
        )
        before = bma.extract_evidence(before_status)
        statuses = [
            healthy_status(
                heartbeat=3,
                positions={"height": 0},
                targets={"height": 0},
                command_seq=11,
                command_ack=10,
            ),
            healthy_status(
                heartbeat=4,
                positions={"height": 25.0},
                targets={"height": 25.0},
                command_seq=11,
                command_ack=11,
            ),
            healthy_status(
                heartbeat=5,
                positions={"height": 25.0},
                targets={"height": 25.0},
                command_seq=11,
                command_ack=11,
            ),
        ]
        response = {
            "ok": True,
            "state": "pending",
            "results": {
                "height": {"ok": True, "state": "pending", "target": 25.0},
            },
        }
        transport = ScriptedTransport(statuses, [response])
        reporter, _ = make_reporter()
        runner = bma.AcceptanceRunner(
            transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        )

        _, final = runner._run_motion_step(
            cfg,
            bma.Step("apply-control", "height", 25.0, label="pending height target"),
            before_status,
            before,
        )

        self.assertEqual(final["axes"]["height"]["actual"], 25.0)
        self.assertEqual(sum(request[0] == "POST" for request in transport.requests), 1)
        self.assertEqual(sum(request[0] == "GET" for request in transport.requests), 3)

    def test_stepper_arrival_requires_final_ack_to_match_confirmed_command(self):
        cfg = config(
            "height",
            execute=True,
            axes=("height",),
            ranges=axis_ranges(height=(0, 25)),
        )
        before_status = healthy_status(
            heartbeat=2,
            positions={"height": 0},
            targets={"height": 0},
            command_seq=10,
        )
        before = bma.extract_evidence(before_status)
        statuses = [
            healthy_status(
                heartbeat=3,
                positions={"height": 25},
                targets={"height": 25},
                command_seq=11,
                command_ack=10,
            ),
            healthy_status(
                heartbeat=4,
                positions={"height": 25},
                targets={"height": 25},
                command_seq=11,
                command_ack=10,
            ),
        ]
        transport = ScriptedTransport(
            statuses,
            [{"ok": True, "state": "pending", "results": {"height": {"ok": True, "state": "pending"}}}],
        )
        reporter, _ = make_reporter()
        runner = bma.AcceptanceRunner(
            transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        )

        with self.assertRaisesRegex(bma.AcceptanceAbort, "ack"):
            runner._run_motion_step(
                cfg,
                bma.Step("apply-control", "height", 25.0, label="lagging ACK"),
                before_status,
                before,
            )

    def test_gimbal_background_dispatch_allows_one_stale_status_before_target_publish(self):
        cfg = config(
            "pan-tilt",
            execute=True,
            axes=("pan", "tilt"),
            ranges=axis_ranges(pan=(-5, 5), tilt=(0, 10)),
        )
        before_status = healthy_status(heartbeat=2)
        before = bma.extract_evidence(before_status)
        statuses = [
            healthy_status(heartbeat=3),
            healthy_status(
                heartbeat=4,
                positions={"pan": 0},
                targets={"pan": -5},
                moving=("pan",),
            ),
            healthy_status(heartbeat=5, positions={"pan": -5}, targets={"pan": -5}),
            healthy_status(heartbeat=6, positions={"pan": -5}, targets={"pan": -5}),
        ]
        transport = ScriptedTransport(
            statuses,
            [{"ok": True, "state": "running", "background": True}],
        )
        reporter, _ = make_reporter()
        runner = bma.AcceptanceRunner(
            transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        )

        _, final = runner._run_motion_step(
            cfg,
            bma.Step("apply-control", "pan", -5.0, label="delayed pan dispatch"),
            before_status,
            before,
        )

        self.assertEqual(final["axes"]["pan"]["actual"], -5.0)
        self.assertEqual(sum(req[0] == "POST" for req in transport.requests), 1)

    def test_pending_numeric_target_and_command_seq_advance_continue_until_arrival(self):
        cfg = config(
            "height",
            execute=True,
            axes=("height",),
            ranges=axis_ranges(height=(0, 100)),
        )
        before_status = healthy_status(
            heartbeat=2,
            positions={"height": 0},
            targets={"height": 0},
            command_seq=10,
        )
        before = bma.extract_evidence(before_status)
        statuses = [
            healthy_status(
                heartbeat=3,
                positions={"height": 0},
                targets={"height": 0},
                moving=("height",),
                command_seq=11,
            ),
            healthy_status(
                heartbeat=4,
                positions={"height": 15},
                targets={"height": 25},
                moving=("height",),
                command_seq=11,
            ),
            healthy_status(
                heartbeat=5,
                positions={"height": 25},
                targets={"height": 25},
                command_seq=11,
            ),
            healthy_status(
                heartbeat=6,
                positions={"height": 25},
                targets={"height": 25},
                command_seq=11,
            ),
        ]
        response = {
            "ok": True,
            "results": {
                "height": {
                    "ok": True,
                    "state": "pending",
                    "target": 25.0,
                    "actual": 0.0,
                }
            },
        }
        transport = ScriptedTransport(statuses, [response])
        reporter, _ = make_reporter()
        runner = bma.AcceptanceRunner(
            transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        )

        _, final = runner._run_motion_step(
            cfg,
            bma.Step("apply-control", "height", 25.0, label="pending height target"),
            before_status,
            before,
        )

        self.assertEqual(final["axes"]["height"]["actual"], 25.0)
        self.assertEqual(final["axes"]["height"]["target"], 25.0)
        self.assertEqual(sum(req[0] == "POST" for req in transport.requests), 1)

    def test_height_exit_from_low_zone_allows_bounded_tilt_safe_hold_correction(self):
        before = bma.extract_evidence(
            healthy_status(
                heartbeat=2,
                positions={"height": 0.0, "tilt": 1.0},
                targets={"height": 0.0, "tilt": 0.0},
            )
        )
        correcting = bma.extract_evidence(
            healthy_status(
                heartbeat=3,
                positions={"height": 25.0, "tilt": 0.9},
                targets={"height": 25.0, "tilt": 0.0},
                moving=("tilt",),
            )
        )

        bma.AcceptanceRunner._inactive_axis_guard(before, correcting, "height")

    def test_height_motion_still_rejects_unsafe_or_uncommanded_tilt_motion(self):
        before = bma.extract_evidence(
            healthy_status(
                heartbeat=2,
                positions={"height": 0.0, "tilt": 1.0},
                targets={"height": 0.0, "tilt": 0.0},
            )
        )
        cases = (
            healthy_status(
                heartbeat=3,
                positions={"height": 0.0, "tilt": 0.9},
                targets={"height": 25.0, "tilt": 0.0},
                moving=("tilt",),
            ),
            healthy_status(
                heartbeat=3,
                positions={"height": 25.0, "tilt": 0.9},
                targets={"height": 25.0, "tilt": 2.0},
                moving=("tilt",),
            ),
            healthy_status(
                heartbeat=3,
                positions={"height": 25.0, "tilt": -0.1},
                targets={"height": 25.0, "tilt": 0.0},
                moving=("tilt",),
            ),
            healthy_status(
                heartbeat=3,
                positions={"height": 25.0, "tilt": 1.1},
                targets={"height": 25.0, "tilt": 0.0},
                moving=("tilt",),
            ),
        )
        for status in cases:
            with self.subTest(status=status["motion"]), self.assertRaisesRegex(
                bma.AcceptanceAbort, "inactive axis tilt"
            ):
                bma.AcceptanceRunner._inactive_axis_guard(
                    before,
                    bma.extract_evidence(status),
                    "height",
                )

    def test_fault_or_ack_stacking_aborts_without_dispatching_next_step(self):
        cfg = config(
            "height",
            execute=True,
            axes=("height",),
            ranges=axis_ranges(height=(10, 20)),
        )
        cases = [
            healthy_status(
                heartbeat=3,
                positions={"height": 15},
                targets={"height": 10},
                fault=("height",),
                command_seq=11,
            ),
            healthy_status(
                heartbeat=3,
                positions={"height": 15},
                targets={"height": 10},
                moving=("height",),
                command_seq=12,
            ),
        ]
        for terminal in cases:
            with self.subTest(terminal=terminal["motion"]["height"]):
                transport = ScriptedTransport(
                    [
                        healthy_status(heartbeat=1, positions={"height": 15}, command_seq=10),
                        healthy_status(heartbeat=2, positions={"height": 15}, command_seq=10),
                        terminal,
                    ],
                    [{"ok": True, "state": "accepted", "results": {"height": {"ok": True}}}],
                )
                reporter, _ = make_reporter()
                summary = bma.AcceptanceRunner(
                    transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
                ).run(cfg)
                self.assertFalse(summary["ok"])
                self.assertTrue(summary["aborted"])
                self.assertEqual(sum(req[0] == "POST" for req in transport.requests), 1)

    def test_rejection_classifier_requires_explicit_backend_rejection(self):
        accepted = bma.classify_action_response({"ok": True, "state": "accepted"}, expect_reject=True)
        rejected = bma.classify_action_response(
            {"ok": True, "results": {"tilt": {"ok": False, "state": "blocked", "error": "collision"}}},
            expect_reject=True,
            axis="tilt",
        )
        self.assertFalse(accepted.ok)
        self.assertTrue(rejected.ok)

    def test_numeric_position_error_in_pending_result_is_not_backend_failure(self):
        response = {
            "ok": True,
            "results": {
                "height": {
                    "ok": True,
                    "target": 25.0,
                    "actual": 0.0,
                    "error": 25.0,
                    "state": "pending",
                    "note": "target confirm timeout: target=25.000mm actual=0.000mm",
                }
            },
        }

        decision = bma.classify_action_response(response, expect_reject=False, axis="height")

        self.assertTrue(decision.ok, decision)
        self.assertFalse(decision.rejected)
        self.assertEqual(decision.reason, "accepted")

    def test_scan4_runs_three_fresh_sessions_serially(self):
        ranges = axis_ranges(turntable=(-180, 180), height=(0, 399), pan=(-10, 10), tilt=(0, 90))
        cfg = config("scan4", execute=True, axes=AXES, ranges=ranges)
        statuses = [healthy_status(heartbeat=1), healthy_status(heartbeat=2)]
        heartbeat = 3
        for round_index in range(1, 4):
            session = f"session-{round_index}"
            statuses.extend(
                [
                    healthy_status(
                        heartbeat=heartbeat,
                        session_dir=session,
                        capture_state="running",
                        capture_busy=True,
                        background_busy=True,
                        linkage={
                            "busy": True,
                            "task_type": 1,
                            "task_state": 5,
                            "capture_index": 0,
                            "capture_ready_seq": 1,
                            "capture_done_seq": 0,
                        },
                    ),
                    healthy_status(
                        heartbeat=heartbeat + 1,
                        session_dir=session,
                        capture_state="complete",
                        linkage={
                            "task_type": 1,
                            "task_state": 8,
                            "capture_index": 4,
                            "capture_ready_seq": 4,
                            "capture_done_seq": 4,
                        },
                        rgb_frames=100 + round_index,
                        depth_frames=200 + round_index,
                    ),
                    healthy_status(
                        heartbeat=heartbeat + 2,
                        session_dir=session,
                        capture_state="complete",
                        linkage={
                            "task_type": 1,
                            "task_state": 8,
                            "capture_index": 4,
                            "capture_ready_seq": 4,
                            "capture_done_seq": 4,
                        },
                        rgb_frames=101 + round_index,
                        depth_frames=201 + round_index,
                    ),
                ]
            )
            heartbeat += 3
        transport = ScriptedTransport(
            statuses,
            [{"ok": True, "state": "running", "background": True}] * 3,
        )
        reporter, stream = make_reporter()
        summary = bma.AcceptanceRunner(
            transport, reporter, sleep=lambda _: None, monotonic=AdvancingClock()
        ).run(cfg)

        self.assertTrue(summary["ok"], summary)
        self.assertEqual(summary["scan_sessions"], ["session-1", "session-2", "session-3"])
        posts = [req for req in transport.requests if req[0] == "POST"]
        self.assertEqual([req[2] for req in posts], [{"action": "scan-4"}] * 3)
        rows = [json.loads(line) for line in stream.getvalue().splitlines()]
        tokens = [row["evidence"]["linkage_token"] for row in rows if row.get("event") == "status"]
        self.assertTrue(any(token.get("capture_ready_seq") == 4 for token in tokens))

    def test_source_contains_no_flash_or_restart_api(self):
        source = MODULE_PATH.read_text(encoding="utf-8")
        for forbidden in ("/api/restart", "/api/reboot", "/api/flash", "amp.img"):
            self.assertNotIn(forbidden, source)

    def test_default_evidence_output_is_outside_current_repository(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            configured = Path(temp_dir) / "motion-evidence"
            with mock.patch.dict(os.environ, {"RTPA_ACCEPTANCE_LOG_DIR": str(configured)}):
                output = bma._default_output()

            self.assertEqual(output.parent, configured)
            self.assertRegex(output.name, r"^board_motion_acceptance_\d{8}_\d{6}\.jsonl$")
            self.assertTrue(configured.is_dir())


if __name__ == "__main__":
    unittest.main()
