from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest import mock

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from npu.formal_collector import (
    CaptureStep,
    DashboardMotionClient,
    FormalCaptureConfig,
    FormalNpuCollector,
    validate_formal_angle_evidence,
)


def _roi_payload() -> dict[str, object]:
    return {
        "schema": "turntable_roi",
        "version": 1,
        "units": "mm",
        "axis": {"point_mm": [0.0, 0.0, 0.0], "direction": [0.0, 1.0, 0.0]},
        "pose": {"height_mm": 375.0, "pan_deg": 0.0, "tilt_deg": 70.0},
        "roi": {
            "diameter_mm": 250.0,
            "radius_mm": 125.0,
            "edge_margin_mm": 3.0,
            "min_height_mm": 5.0,
            "max_height_mm": 400.0,
        },
        "pose_tolerance": {"height_mm": 0.5, "pan_deg": 0.5, "tilt_deg": 0.5},
    }


class FormalCollectorAngleEvidenceTests(unittest.TestCase):
    requested_angle_deg = 10.0
    command_seq = 41

    def _snapshot(
        self,
        *,
        actual: object = 10.0,
        include_actual: bool = True,
        moving: bool = False,
        fault: bool = False,
        feedback_stale: bool = False,
        command_seq: int | None = None,
        include_command_seq: bool = True,
        include_command_ack: bool = True,
        command_ack: int | None = None,
        rtthread_amp: str = "rtpa-live",
        stepper_abi: str = "live",
    ) -> dict[str, object]:
        turntable: dict[str, object] = {
            "moving": moving,
            "fault": fault,
            "feedback_stale": feedback_stale,
        }
        resolved_seq = self.command_seq if command_seq is None else command_seq
        if include_command_seq:
            turntable["command_seq"] = resolved_seq
        if include_command_ack:
            turntable["command_ack"] = resolved_seq if command_ack is None else command_ack
        if include_actual:
            turntable["actual"] = actual
        return {
            "rtthread": {
                "amp": rtthread_amp,
                "stepper_abi": stepper_abi,
            },
            "motion": {
                "turntable": turntable,
                "height": {"actual": 375.0, "moving": False, "fault": False},
                "pan": {"actual": 0.0, "moving": False, "fault": False},
                "tilt": {"actual": 70.0, "moving": False, "fault": False},
            }
        }

    @staticmethod
    def _capture(step: CaptureStep, paths) -> dict[str, object]:
        paths.rgb.write_bytes(b"rgb")
        paths.depth_raw.write_bytes(b"depth")
        paths.depth_preview.write_bytes(b"preview")
        paths.ply.write_text("ply\n", encoding="ascii")
        depth = np.full((1, 1), 1000.0, dtype=np.float32)
        points = np.array([[[0.0, 20.0, 0.0]]], dtype=np.float32)
        np.savez_compressed(paths.dense_npz, depth_mm=depth, world_points_mm=points)
        return {
            "points": 1,
            "source": "formal_synchronized",
            "synchronized": True,
            "registration": "depth_to_color_openni",
            "roi_depth_valid_pixels": 1,
            "roi_depth_total_pixels": 1,
            "roi_depth_valid_ratio": 1.0,
            "rgb_hardware_timestamp_us": 1_000_000,
            "depth_hardware_timestamp_us": 1_005_000,
            "rgb_frame_index": step.sequence_index,
            "depth_frame_index": step.sequence_index,
            "sync_delta_ms": 5.0,
            "max_sync_delta_ms": 40.0,
        }

    def _collect(
        self,
        snapshot: dict[str, object],
        *,
        capture_func=None,
        move_result: dict[str, object] | None = None,
        after_snapshot: dict[str, object] | None = None,
        mismatched_capture_calibration: bool = False,
        mutate_calibration_during_capture: bool = False,
    ) -> tuple[dict[str, object], Path]:
        temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(temp_dir.cleanup)
        output_dir = Path(temp_dir.name)
        self.session_dir = output_dir / "angle-evidence"
        calibration_path = (output_dir / "turntable_roi.json").resolve()
        calibration_path.write_text(
            json.dumps(_roi_payload(), ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        if move_result is None:
            move_result = {
                "ok": True,
                "backend": "rtpa",
                "angle_feedback_observed_unix_ns": 1,
                "angle_feedback_observed_monotonic_ns": 1,
                "angle_feedback_monotonic_clock": "perf_counter",
                "previous_command_seq": self.command_seq - 1,
                "motion": {
                    "turntable": {
                        "command_seq": self.command_seq,
                        "command_ack": self.command_seq,
                    }
                },
            }
        snapshot_func = mock.Mock(side_effect=[snapshot, after_snapshot or snapshot])
        selected_capture = capture_func or self._capture
        capture_calibration_path = calibration_path
        if mismatched_capture_calibration:
            capture_calibration_path = (output_dir / "different_turntable_roi.json").resolve()
            capture_calibration_path.write_text(
                json.dumps(_roi_payload(), ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )

        def capture_with_calibration(step: CaptureStep, paths) -> dict[str, object]:
            stats = dict(selected_capture(step, paths))
            if mutate_calibration_during_capture:
                calibration_path.write_text("{}\n", encoding="utf-8")
            stats["roi_depth_available"] = True
            stats["roi_depth_source"] = "turntable_roi_calibration"
            stats["roi_depth_evidence"] = {"calibration_path": str(capture_calibration_path)}
            return stats

        collector = FormalNpuCollector(
            output_dir=output_dir,
            calibration=calibration_path,
            config=FormalCaptureConfig((100, 200, 300), empty_turntable_frames=0),
            capture_func=capture_with_calibration,
            move_func=lambda _angle: move_result,
            snapshot_func=snapshot_func,
        )
        schedule = [CaptureStep(0, "object", 0, 100, 0, 2, self.requested_angle_deg)]
        with mock.patch(
            "npu.formal_collector.validate_formal_schedule",
            return_value={"object_records": 1, "test_fixture": True},
        ):
            result = collector.collect(
                session_id="angle-evidence",
                schedule=schedule,
                formal_record_count_range=(1, 1),
                empty_record_count_range=(0, 0),
            )
        return result, self.session_dir

    def _assert_rejected_before_capture(self, snapshot: dict[str, object], reason: str) -> None:
        capture = mock.Mock(side_effect=AssertionError("invalid angle evidence reached capture"))
        with self.assertRaisesRegex(RuntimeError, reason):
            self._collect(snapshot, capture_func=capture)
        capture.assert_not_called()
        session = json.loads((self.session_dir / "session.json").read_text(encoding="utf-8"))
        self.assertEqual(session["state"], "failed")
        self.assertFalse(session["formal_training_eligible"])
        self.assertRegex(session["failure_reason"], reason)
        self.assertEqual((self.session_dir / "manifest.jsonl").read_text(encoding="utf-8"), "")

    def test_missing_actual_feedback_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(include_actual=False),
            "missing turntable actual feedback",
        )

    def test_dashboard_client_never_substitutes_requested_angle_for_missing_actual(self) -> None:
        client = DashboardMotionClient(timeout_s=0.01)
        responses = [
            {
                "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
                "motion": {
                    "turntable": {
                        "actual": 5.0,
                        "moving": False,
                        "fault": False,
                        "command_seq": self.command_seq - 1,
                        "command_ack": self.command_seq - 1,
                    }
                },
            },
            {
                "ok": True,
                "backend": "rtpa",
                "resultCode": "OK",
                "motion": {
                    "turntable": {
                        "command_seq": self.command_seq,
                        "command_ack": self.command_seq,
                    }
                },
            },
            {
                "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
                "motion": {
                    "turntable": {
                        "moving": False,
                        "fault": False,
                        "command_seq": self.command_seq,
                        "command_ack": self.command_seq,
                    }
                },
            },
        ]
        with mock.patch.object(client, "_request_json", side_effect=responses):
            with self.assertRaisesRegex(RuntimeError, "missing turntable actual feedback"):
                client.move_to_angle(self.requested_angle_deg)

    def test_stale_actual_feedback_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(command_seq=self.command_seq - 1),
            "turntable actual feedback is stale",
        )

    def test_explicit_stale_feedback_flag_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(feedback_stale=True),
            "turntable actual feedback is stale",
        )

    def test_faulted_turntable_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(fault=True),
            "turntable is faulted",
        )

    def test_move_confirmation_missing_command_seq_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": 1,
            "angle_feedback_observed_monotonic_ns": 1,
            "angle_feedback_monotonic_clock": "perf_counter",
            "previous_command_seq": self.command_seq - 1,
            "motion": {"turntable": {"command_ack": self.command_seq}},
        }

        self._assert_move_rejected_before_capture(move_result, "missing command_seq")

    def test_move_confirmation_missing_previous_command_seq_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": 1,
            "angle_feedback_observed_monotonic_ns": 1,
            "angle_feedback_monotonic_clock": "perf_counter",
            "motion": {
                "turntable": {
                    "command_seq": self.command_seq,
                    "command_ack": self.command_seq,
                }
            },
        }

        self._assert_move_rejected_before_capture(move_result, "missing previous_command_seq")

    def test_move_confirmation_missing_monotonic_time_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": 1,
            "previous_command_seq": self.command_seq - 1,
            "motion": {
                "turntable": {
                    "command_seq": self.command_seq,
                    "command_ack": self.command_seq,
                }
            },
        }

        self._assert_move_rejected_before_capture(move_result, "missing monotonic confirmation time")

    def test_move_confirmation_missing_monotonic_clock_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": 1,
            "angle_feedback_observed_monotonic_ns": 1,
            "previous_command_seq": self.command_seq - 1,
            "motion": {
                "turntable": {
                    "command_seq": self.command_seq,
                    "command_ack": self.command_seq,
                }
            },
        }

        self._assert_move_rejected_before_capture(move_result, "monotonic clock")

    def test_move_confirmation_missing_command_ack_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": 1,
            "angle_feedback_observed_monotonic_ns": 1,
            "angle_feedback_monotonic_clock": "perf_counter",
            "previous_command_seq": self.command_seq - 1,
            "motion": {"turntable": {"command_seq": self.command_seq}},
        }

        self._assert_move_rejected_before_capture(move_result, "missing command_ack")

    def test_move_confirmation_ack_mismatch_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": 1,
            "angle_feedback_observed_monotonic_ns": 1,
            "angle_feedback_monotonic_clock": "perf_counter",
            "previous_command_seq": self.command_seq - 1,
            "motion": {
                "turntable": {
                    "command_seq": self.command_seq,
                    "command_ack": self.command_seq - 1,
                }
            },
        }

        self._assert_move_rejected_before_capture(move_result, "command_ack.*command_seq")

    def test_before_snapshot_missing_command_ack_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(include_command_ack=False),
            "missing command_ack",
        )

    def test_move_confirmation_reusing_previous_command_seq_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": 1,
            "angle_feedback_observed_monotonic_ns": 1,
            "angle_feedback_monotonic_clock": "perf_counter",
            "previous_command_seq": self.command_seq,
            "motion": {
                "turntable": {
                    "command_seq": self.command_seq,
                    "command_ack": self.command_seq,
                }
            },
        }

        self._assert_move_rejected_before_capture(move_result, "current command")

    def test_before_snapshot_ack_mismatch_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(command_ack=self.command_seq - 1),
            "command_ack.*command_seq",
        )

    def test_after_snapshot_missing_command_ack_fails_closed(self) -> None:
        capture = mock.Mock(wraps=self._capture)
        with self.assertRaisesRegex(RuntimeError, "missing command_ack"):
            self._collect(
                self._snapshot(),
                capture_func=capture,
                after_snapshot=self._snapshot(include_command_ack=False),
            )
        capture.assert_called_once()

    def test_mock_rtthread_runtime_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(rtthread_amp="mock-fallback"),
            "RT.*live",
        )

    def test_unavailable_stepper_abi_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(stepper_abi="unavailable"),
            "stepper ABI.*live",
        )

    def test_mock_move_backend_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "mock",
            "angle_feedback_observed_unix_ns": 1,
            "angle_feedback_observed_monotonic_ns": 1,
            "angle_feedback_monotonic_clock": "perf_counter",
            "previous_command_seq": self.command_seq - 1,
            "motion": {
                "turntable": {
                    "command_seq": self.command_seq,
                    "command_ack": self.command_seq,
                }
            },
        }

        self._assert_move_rejected_before_capture(move_result, "backend.*rtpa")

    def test_future_move_confirmation_time_fails_closed(self) -> None:
        move_result = {
            "ok": True,
            "backend": "rtpa",
            "angle_feedback_observed_unix_ns": time.time_ns(),
            "angle_feedback_observed_monotonic_ns": time.perf_counter_ns() + 10_000_000_000,
            "angle_feedback_monotonic_clock": "perf_counter",
            "previous_command_seq": self.command_seq - 1,
            "motion": {
                "turntable": {
                    "command_seq": self.command_seq,
                    "command_ack": self.command_seq,
                }
            },
        }

        self._assert_move_rejected_before_capture(move_result, "confirmation time")

    def test_moving_turntable_feedback_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(moving=True),
            "turntable is moving",
        )

    def test_actual_angle_outside_tolerance_fails_closed(self) -> None:
        self._assert_rejected_before_capture(
            self._snapshot(actual=10.31),
            "turntable angle error .* exceeds .* tolerance",
        )

    def test_roi_depth_calibration_path_mismatch_fails_closed(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "does not match"):
            self._collect(
                self._snapshot(),
                mismatched_capture_calibration=True,
            )
        session = json.loads((self.session_dir / "session.json").read_text(encoding="utf-8"))
        self.assertEqual(session["state"], "failed")

    def test_calibration_source_mutation_during_capture_fails_closed(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "changed during collection"):
            self._collect(
                self._snapshot(),
                mutate_calibration_during_capture=True,
            )
        session = json.loads((self.session_dir / "session.json").read_text(encoding="utf-8"))
        self.assertEqual(session["state"], "failed")

    def _assert_move_rejected_before_capture(
        self,
        move_result: dict[str, object],
        reason: str,
    ) -> None:
        capture = mock.Mock(side_effect=AssertionError("invalid move evidence reached capture"))
        with self.assertRaisesRegex(RuntimeError, reason):
            self._collect(
                self._snapshot(),
                capture_func=capture,
                move_result=move_result,
            )
        capture.assert_not_called()

    def test_reached_angle_persists_fresh_actual_evidence_and_passes_quality(self) -> None:
        result, session_dir = self._collect(self._snapshot(actual=10.2))

        session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
        rows = [
            json.loads(line)
            for line in (session_dir / "manifest.jsonl").read_text(encoding="utf-8").splitlines()
        ]

        self.assertTrue(result["ok"])
        self.assertFalse(session["formal_training_eligible"])
        self.assertEqual(session["evidence_trust"], "untrusted")
        self.assertEqual(session["evidence_source"], "callback_injection")
        self.assertRegex(session["formal_training_eligibility_reason"], "injected callbacks")
        self.assertEqual(len(rows), 1)
        self.assertFalse(rows[0]["formal_training_eligible"])
        self.assertEqual(rows[0]["evidence_trust"], "untrusted")
        self.assertEqual(rows[0]["evidence_source"], "callback_injection")
        self.assertEqual(rows[0]["requested_angle_deg"], 10.0)
        self.assertEqual(rows[0]["actual_angle_deg"], 10.2)
        self.assertAlmostEqual(rows[0]["error_deg"], 0.2)
        self.assertEqual(rows[0]["turntable_command_seq"], self.command_seq)
        self.assertEqual(rows[0]["turntable_command_ack"], self.command_seq)
        self.assertEqual(rows[0]["turntable_previous_command_seq"], self.command_seq - 1)
        self.assertEqual(rows[0]["motion_backend"], "rtpa")
        self.assertEqual(rows[0]["rtthread_amp"], "rtpa-live")
        self.assertEqual(rows[0]["stepper_abi"], "live")
        self.assertEqual(rows[0]["actual_angle_source"], "rtpa_stepper_abi_live")
        self.assertGreater(rows[0]["turntable_command_confirmed_unix_ns"], 0)
        self.assertGreater(rows[0]["turntable_command_confirmed_monotonic_ns"], 0)
        self.assertGreater(rows[0]["angle_feedback_before_unix_ns"], 0)
        self.assertGreaterEqual(
            rows[0]["angle_feedback_after_unix_ns"],
            rows[0]["angle_feedback_before_unix_ns"],
        )
        self.assertGreater(
            rows[0]["angle_feedback_before_monotonic_ns"],
            rows[0]["turntable_command_confirmed_monotonic_ns"],
        )
        self.assertGreater(
            rows[0]["angle_feedback_after_monotonic_ns"],
            rows[0]["angle_feedback_before_monotonic_ns"],
        )
        self.assertEqual(result["angle_evidence_quality"]["records"], 1)
        self.assertAlmostEqual(result["angle_evidence_quality"]["maximum_abs_error_deg"], 0.2)

    def test_equal_adjacent_monotonic_ticks_wait_for_strictly_new_observation(self) -> None:
        with mock.patch(
            "npu.formal_collector.time.perf_counter_ns",
            side_effect=[100, 100, 101],
        ):
            result, _session_dir = self._collect(self._snapshot())

        self.assertTrue(result["ok"])

    def test_persisted_record_missing_command_ack_fails_closed(self) -> None:
        _result, session_dir = self._collect(self._snapshot())
        record = json.loads((session_dir / "manifest.jsonl").read_text(encoding="utf-8"))
        record.pop("turntable_command_ack")

        with self.assertRaisesRegex(RuntimeError, "missing turntable_command_ack"):
            validate_formal_angle_evidence([record])

    def test_persisted_record_equal_before_after_monotonic_times_fails_closed(self) -> None:
        _result, session_dir = self._collect(self._snapshot())
        record = json.loads((session_dir / "manifest.jsonl").read_text(encoding="utf-8"))
        record["angle_feedback_after_monotonic_ns"] = record["angle_feedback_before_monotonic_ns"]

        with self.assertRaisesRegex(RuntimeError, "monotonic observation time"):
            validate_formal_angle_evidence([record])


if __name__ == "__main__":
    unittest.main()
