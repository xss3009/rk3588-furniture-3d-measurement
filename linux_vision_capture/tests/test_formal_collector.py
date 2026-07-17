from __future__ import annotations

import hashlib
import inspect
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest import mock

import numpy as np
from PIL import Image


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from npu.formal_collector import (
    CapturePaths,
    CaptureStep,
    DashboardMotionClient,
    FormalCaptureConfig,
    FormalNpuCollector,
    build_capture_schedule,
    main,
    npu_calibration_from_turntable_roi,
    validate_formal_schedule,
    validate_formal_training_source,
    xtion_capture_callback,
)
import npu.formal_collector as formal_collector_module
from turntable_calibration import load_turntable_roi
from xtion_pointcloud_capture import depth_to_world_grid


def _roi_payload() -> dict[str, object]:
    return {
        "schema": "turntable_roi",
        "version": 1,
        "units": "mm",
        "axis": {"point_mm": [0.0, 0.0, 0.0], "direction": [0.0, 2.0, 0.0]},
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


class FormalCollectorTests(unittest.TestCase):
    @staticmethod
    def _dashboard_snapshot(command_seq: int) -> dict[str, object]:
        return {
            "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
            "motion": {
                "turntable": {
                    "actual": 0.0,
                    "moving": False,
                    "fault": False,
                    "command_seq": command_seq,
                    "command_ack": command_seq,
                },
                "height": {"actual": 375.0, "moving": False, "fault": False},
                "pan": {"actual": 0.0, "moving": False, "fault": False},
                "tilt": {"actual": 70.0, "moving": False, "fault": False},
            },
        }

    def _run_internal_cli_with_fake_dashboard(
        self,
        *,
        dashboard_url: str,
        unsafe_dashboard_host: bool,
        session_id: str,
    ) -> tuple[dict[str, object], list[dict[str, object]], FormalNpuCollector]:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            calibration_path = root / "turntable_roi.json"
            calibration_path.write_text(json.dumps(_roi_payload()), encoding="utf-8")
            output_dir = root / "output"
            command_seq = 41
            responses = [
                self._dashboard_snapshot(command_seq - 1),
                {
                    "ok": True,
                    "backend": "rtpa",
                    "resultCode": "OK",
                    "motion": {
                        "turntable": {
                            "command_seq": command_seq,
                            "command_ack": command_seq,
                        }
                    },
                },
                self._dashboard_snapshot(command_seq),
                self._dashboard_snapshot(command_seq),
                self._dashboard_snapshot(command_seq),
            ]
            collectors: list[FormalNpuCollector] = []
            original_collect = FormalNpuCollector.collect

            def remember_and_collect(collector: FormalNpuCollector, **kwargs):
                collectors.append(collector)
                return original_collect(collector, **kwargs)

            def fake_capture(step: CaptureStep, paths: CapturePaths, *, turntable_roi_path: Path):
                Image.new("RGB", (1, 1), (20, 30, 40)).save(paths.rgb)
                Image.fromarray(np.full((1, 1), 1000, dtype=np.uint16)).save(paths.depth_raw)
                Image.fromarray(np.full((1, 1), 200, dtype=np.uint8)).save(paths.depth_preview)
                paths.ply.write_text("ply\n", encoding="ascii")
                np.savez_compressed(
                    paths.dense_npz,
                    depth_mm=np.full((1, 1), 1000.0, dtype=np.float32),
                    world_points_mm=np.array([[[0.0, 20.0, 0.0]]], dtype=np.float32),
                )
                return {
                    "points": 1,
                    "source": "formal_synchronized",
                    "synchronized": True,
                    "registration": "depth_to_color_openni",
                    "roi_depth_valid_pixels": 1,
                    "roi_depth_total_pixels": 1,
                    "roi_depth_valid_ratio": 1.0,
                    "rgb_hardware_timestamp_us": step.sequence_index * 10000,
                    "depth_hardware_timestamp_us": step.sequence_index * 10000 + 5000,
                    "rgb_frame_index": step.sequence_index,
                    "depth_frame_index": step.sequence_index,
                    "sync_delta_ms": 5.0,
                    "max_sync_delta_ms": 40.0,
                    "roi_depth_available": True,
                    "roi_depth_source": "turntable_roi_calibration",
                    "roi_depth_evidence": {"calibration_path": str(turntable_roi_path)},
                    "evidence_trust": "trusted_production",
                    "evidence_source": "production_cli",
                }

            argv = [
                "--output-dir",
                str(output_dir),
                "--calibration",
                str(calibration_path),
                "--exposure",
                "100",
                "200",
                "300",
                "--empty-frames",
                "0",
                "--session-id",
                session_id,
                "--dashboard-url",
                dashboard_url,
            ]
            if unsafe_dashboard_host:
                argv.append("--unsafe-dashboard-host")

            with mock.patch(
                "npu.formal_collector.build_capture_schedule",
                return_value=[CaptureStep(0, "object", 0, 100, 0, 0, 0.0)],
            ), mock.patch(
                "npu.formal_collector.validate_formal_schedule",
                return_value={"object_records": 1, "test_fixture": True},
            ), mock.patch.object(
                DashboardMotionClient,
                "_request_json",
                side_effect=responses,
            ), mock.patch(
                "npu.formal_collector.xtion_capture_callback",
                side_effect=fake_capture,
            ), mock.patch.object(
                FormalNpuCollector,
                "collect",
                new=remember_and_collect,
            ), mock.patch("builtins.print"):
                self.assertEqual(main(argv), 0)

            session_dir = output_dir / session_id
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            rows = [
                json.loads(line)
                for line in (session_dir / "manifest.jsonl").read_text(encoding="utf-8").splitlines()
            ]
            return session, rows, collectors[0]

    def test_formal_schedule_has_three_exposures_two_full_revolutions_and_5_degree_steps(self) -> None:
        config = FormalCaptureConfig(
            exposure_groups=(100, 200, 300),
            revolutions_per_exposure=2,
            empty_turntable_frames=100,
        )

        steps = build_capture_schedule(config)
        empty = [step for step in steps if step.sample_type == "empty_turntable"]
        object_steps = [step for step in steps if step.sample_type == "object"]

        self.assertEqual(len(empty), 100)
        self.assertEqual(len(object_steps), 3 * 2 * 72)
        self.assertEqual(len(steps), 532)
        self.assertEqual([step.angle_deg for step in object_steps[:4]], [0.0, 5.0, 10.0, 15.0])
        self.assertEqual(object_steps[71].angle_deg, 355.0)
        self.assertEqual(object_steps[72].angle_deg, 0.0)
        self.assertEqual({step.exposure_index for step in object_steps}, {0, 1, 2})

    def test_turntable_calibration_conversion_uses_effective_platform_radius(self) -> None:
        payload = npu_calibration_from_turntable_roi(load_turntable_roi(_roi_payload()))

        self.assertEqual(payload["center_world_mm"], [0.0, 0.0, 0.0])
        self.assertEqual(payload["plane_normal_world"], [0.0, 1.0, 0.0])
        self.assertEqual(payload["radius_mm"], 122.0)
        self.assertEqual(payload["angle_sign"], 1)
        self.assertEqual(payload["axis_convention"], "axis_direction_is_turntable_plane_normal")

    def test_three_revolution_schedule_passes_strict_distribution_gate(self) -> None:
        steps = build_capture_schedule(
            FormalCaptureConfig(
                exposure_groups=(100, 200, 300),
                revolutions_per_exposure=3,
                empty_turntable_frames=100,
            )
        )
        records = [
            {
                "sample_type": step.sample_type,
                "exposure_index": step.exposure_index,
                "revolution_index": step.revolution_index,
                "angle_index": step.angle_index,
                "angle_deg": step.angle_deg,
            }
            for step in steps
        ]

        summary = validate_formal_schedule(records)

        self.assertEqual(summary["object_records"], 648)
        self.assertEqual(summary["exposure_groups"], 3)
        self.assertEqual(summary["revolutions_per_exposure"], 3)

    def test_strict_schedule_gate_rejects_missing_5_degree_frame(self) -> None:
        steps = build_capture_schedule(FormalCaptureConfig((100, 200, 300)))
        records = [
            {
                "sample_type": step.sample_type,
                "exposure_index": step.exposure_index,
                "revolution_index": step.revolution_index,
                "angle_index": step.angle_index,
                "angle_deg": step.angle_deg,
            }
            for step in steps
        ]
        records.pop(100 + 17)

        with self.assertRaisesRegex(ValueError, "72 unique 5-degree frames"):
            validate_formal_schedule(records)

    def test_collector_rejects_custom_schedule_that_bypasses_formal_distribution(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            calibration_path = Path(temp_dir) / "turntable_roi.json"
            calibration_path.write_text(json.dumps(_roi_payload()), encoding="utf-8")
            collector = FormalNpuCollector(
                output_dir=Path(temp_dir),
                calibration=calibration_path,
                config=FormalCaptureConfig((100, 200, 300), empty_turntable_frames=0),
                capture_func=lambda *_args: self.fail("invalid schedule must fail before capture"),
                move_func=lambda _angle: {"ok": True},
                snapshot_func=lambda: {},
            )
            schedule = [CaptureStep(0, "object", 0, 100, 0, 0, 0.0)]

            with self.assertRaisesRegex(ValueError, "formal schedule"):
                collector.collect(session_id="invalid-schedule", schedule=schedule)

    def test_dashboard_motion_client_rejects_explicit_non_success_result_code(self) -> None:
        client = DashboardMotionClient(timeout_s=1.0)
        preflight = {
            "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
            "motion": {
                "turntable": {
                    "actual": 0.0,
                    "moving": False,
                    "fault": False,
                    "command_seq": 16,
                    "command_ack": 16,
                }
            },
        }
        with mock.patch.object(
            client,
            "_request_json",
            side_effect=[
                preflight,
                {"ok": True, "resultCode": "ERR_BUSY", "error": "axis busy"},
            ],
        ):
            with self.assertRaisesRegex(RuntimeError, "ERR_BUSY"):
                client.move_to_angle(45.0)

    def test_dashboard_motion_client_accepts_success_result_code_after_position_confirmation(self) -> None:
        client = DashboardMotionClient(timeout_s=1.0)
        responses = [
            {
                "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
                "motion": {
                    "turntable": {
                        "actual": 40.0,
                        "moving": False,
                        "fault": False,
                        "command_seq": 16,
                        "command_ack": 16,
                    }
                },
            },
            {
                "ok": True,
                "backend": "rtpa",
                "resultCode": "OK",
                "motion": {
                    "turntable": {
                        "command_seq": 17,
                        "command_ack": 17,
                    }
                },
            },
            {
                "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
                "motion": {
                    "turntable": {
                        "actual": 45.2,
                        "moving": False,
                        "fault": False,
                        "command_seq": 17,
                        "command_ack": 17,
                    },
                }
            },
        ]
        with mock.patch.object(client, "_request_json", side_effect=responses):
            result = client.move_to_angle(45.0)

        self.assertEqual(result["resultCode"], "OK")
        self.assertEqual(result["angle_evidence"]["command_seq"], 17)
        self.assertEqual(result["angle_evidence"]["command_ack"], 17)
        self.assertEqual(result["rtthread"]["stepper_abi"], "live")
        self.assertGreater(result["angle_feedback_observed_monotonic_ns"], 0)
        self.assertEqual(result["angle_feedback_monotonic_clock"], "perf_counter")

    def test_dashboard_motion_client_rejects_mock_backend(self) -> None:
        client = DashboardMotionClient(timeout_s=1.0)
        response = {
            "ok": True,
            "backend": "mock",
            "motion": {"turntable": {"command_seq": 17, "command_ack": 17}},
        }
        preflight = {
            "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
            "motion": {
                "turntable": {
                    "actual": 40.0,
                    "moving": False,
                    "fault": False,
                    "command_seq": 16,
                    "command_ack": 16,
                }
            },
        }

        with mock.patch.object(client, "_request_json", side_effect=[preflight, response]):
            with self.assertRaisesRegex(RuntimeError, "backend.*rtpa"):
                client.move_to_angle(45.0)

    def test_dashboard_motion_client_rejects_move_response_without_command_ack(self) -> None:
        client = DashboardMotionClient(timeout_s=1.0)
        response = {
            "ok": True,
            "backend": "rtpa",
            "motion": {"turntable": {"command_seq": 17}},
        }
        preflight = {
            "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
            "motion": {
                "turntable": {
                    "actual": 40.0,
                    "moving": False,
                    "fault": False,
                    "command_seq": 16,
                    "command_ack": 16,
                }
            },
        }

        with mock.patch.object(client, "_request_json", side_effect=[preflight, response]):
            with self.assertRaisesRegex(RuntimeError, "missing command_ack"):
                client.move_to_angle(45.0)

    def test_dashboard_http_redirects_are_rejected_before_following_new_host(self) -> None:
        client = DashboardMotionClient()
        handler = next(
            candidate
            for candidate in client._opener.handlers
            if isinstance(candidate, formal_collector_module._RejectDashboardRedirects)
        )

        with self.assertRaisesRegex(RuntimeError, "redirects are not allowed"):
            handler.redirect_request(
                mock.Mock(),
                None,
                302,
                "Found",
                {},
                "http://fake-dashboard.example:8088/api/status",
            )

    def test_xtion_capture_callback_forwards_explicit_turntable_roi_path(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            calibration_path = root / "turntable_roi.json"
            calibration_path.write_text(json.dumps(_roi_payload()), encoding="utf-8")
            expected_calibration_sha256 = hashlib.sha256(calibration_path.read_bytes()).hexdigest()
            paths = CapturePaths(
                rgb=root / "frame.png",
                depth_preview=root / "frame_depth.png",
                depth_raw=root / "frame_depth_raw.tiff",
                ply=root / "frame.ply",
                dense_npz=root / "frame.npz",
                label_npz=root / "frame_label.npz",
            )
            step = CaptureStep(0, "object", 0, 100, 0, 0, 0.0)
            with mock.patch(
                "xtion_pointcloud_capture.capture_rgb_depth_ply",
                return_value={
                    "roi_depth_evidence": {"calibration_path": str(calibration_path.resolve())},
                },
            ) as capture:
                stats = xtion_capture_callback(
                    step,
                    paths,
                    turntable_roi_path=calibration_path.resolve(),
                )

        self.assertEqual(capture.call_args.kwargs["turntable_roi_path"], calibration_path.resolve())
        self.assertEqual(stats["roi_depth_calibration_source_path"], str(calibration_path.resolve()))
        self.assertEqual(
            stats["roi_depth_calibration_sha256"],
            expected_calibration_sha256,
        )

    def test_main_resolves_cli_calibration_for_collector_and_capture_callback(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            calibration_path = root / "turntable_roi.json"
            calibration_path.write_text(json.dumps(_roi_payload()), encoding="utf-8")
            output_dir = root / "output"
            callback = mock.Mock(return_value={})
            collector = mock.Mock()
            collector.collect.return_value = {"ok": True}
            with mock.patch("npu.formal_collector.DashboardMotionClient"), mock.patch(
                "npu.formal_collector.FormalNpuCollector",
                return_value=collector,
            ) as collector_type, mock.patch(
                "npu.formal_collector.xtion_capture_callback",
                callback,
            ), mock.patch("builtins.print"):
                result = main(
                    [
                        "--output-dir",
                        str(output_dir),
                        "--calibration",
                        str(root / "." / calibration_path.name),
                        "--exposure",
                        "100",
                        "200",
                        "300",
                        "--empty-frames",
                        "0",
                    ]
                )

            kwargs = collector_type.call_args.kwargs
            paths = CapturePaths(
                rgb=root / "frame.png",
                depth_preview=root / "frame_depth.png",
                depth_raw=root / "frame_depth_raw.tiff",
                ply=root / "frame.ply",
                dense_npz=root / "frame.npz",
                label_npz=root / "frame_label.npz",
            )
            step = CaptureStep(0, "object", 0, 100, 0, 0, 0.0)
            with mock.patch(
                "npu.formal_collector.xtion_capture_callback",
                callback,
            ):
                kwargs["capture_func"](step, paths)

        self.assertEqual(result, 0)
        self.assertEqual(kwargs["calibration"], calibration_path.resolve())
        callback.assert_called_once_with(
            step,
            paths,
            turntable_roi_path=calibration_path.resolve(),
        )

    def test_custom_dashboard_host_requires_explicit_unsafe_switch(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            calibration_path = root / "turntable_roi.json"
            calibration_path.write_text(json.dumps(_roi_payload()), encoding="utf-8")

            with mock.patch(
                "npu.formal_collector.DashboardMotionClient",
                side_effect=AssertionError("untrusted URL reached the HTTP client"),
            ):
                with self.assertRaisesRegex(ValueError, "unsafe-dashboard-host"):
                    main(
                        [
                            "--output-dir",
                            str(root / "output"),
                            "--calibration",
                            str(calibration_path),
                            "--exposure",
                            "100",
                            "200",
                            "300",
                            "--empty-frames",
                            "0",
                            "--dashboard-url",
                            "http://fake-dashboard.example:8088",
                        ]
                    )

    def test_project_dashboard_host_is_a_trusted_cli_source(self) -> None:
        endpoint = formal_collector_module._resolve_dashboard_endpoint(
            "http://192.168.3.156:8088",
            allow_unsafe=False,
        )

        self.assertEqual(endpoint.resolved_host, "192.168.3.156")
        self.assertEqual(endpoint.source_mode, "trusted_project_host")
        self.assertFalse(hasattr(endpoint, "training_trusted"))
        with self.assertRaises(TypeError):
            json.dumps(endpoint._trust_capability)

    def test_mismatched_internal_capability_downgrades_source_to_untrusted(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            calibration_path = Path(temp_dir) / "turntable_roi.json"
            calibration_path.write_text(json.dumps(_roi_payload()), encoding="utf-8")
            endpoint = formal_collector_module._resolve_dashboard_endpoint(
                "http://127.0.0.1:8088",
                allow_unsafe=False,
            )
            motion, capture = formal_collector_module._create_cli_adapters(
                endpoint,
                calibration_path,
                issuer=formal_collector_module._CAPABILITY_ISSUER,
            )
            capture._evidence_capability = object()

            provenance, capability = formal_collector_module._collector_evidence_source(
                capture,
                motion.move_to_angle,
                motion.snapshot,
            )

        self.assertEqual(provenance.trust, "untrusted")
        self.assertEqual(provenance.source, "callback_injection")
        self.assertIsNone(capability)

    def test_unsafe_fake_http_live_claims_never_become_training_eligible(self) -> None:
        session, rows, collector = self._run_internal_cli_with_fake_dashboard(
            dashboard_url="http://fake-dashboard.example:8088",
            unsafe_dashboard_host=True,
            session_id="unsafe-fake-http",
        )

        self.assertEqual(session["state"], "complete")
        self.assertFalse(session["formal_training_eligible"])
        self.assertEqual(session["evidence_trust"], "untrusted")
        self.assertEqual(session["evidence_source"], "production_cli_unsafe_dashboard")
        self.assertEqual(session["dashboard_resolved_host"], "fake-dashboard.example")
        self.assertEqual(session["dashboard_source_mode"], "unsafe_custom_host")
        self.assertRegex(session["formal_training_eligibility_reason"], "unsafe custom dashboard")
        self.assertTrue(all(row["evidence_trust"] == "untrusted" for row in rows))
        self.assertIsNone(collector._evidence_capability)
        with self.assertRaisesRegex(RuntimeError, "not formal-training eligible"):
            validate_formal_training_source(session, rows)

    def test_trusted_internal_cli_adapters_are_training_eligible_with_opaque_capability(self) -> None:
        session, rows, collector = self._run_internal_cli_with_fake_dashboard(
            dashboard_url="http://127.0.0.1:8088",
            unsafe_dashboard_host=False,
            session_id="trusted-internal-adapters",
        )

        self.assertTrue(session["formal_training_eligible"])
        self.assertEqual(session["evidence_trust"], "trusted_production")
        self.assertEqual(session["evidence_source"], "production_cli")
        self.assertEqual(session["dashboard_resolved_host"], "127.0.0.1")
        self.assertEqual(session["dashboard_source_mode"], "trusted_loopback")
        self.assertTrue(all(row["formal_training_eligible"] is True for row in rows))
        self.assertTrue(all(row["evidence_trust"] == "trusted_production" for row in rows))
        self.assertEqual(validate_formal_training_source(session, rows)["records"], 1)
        missing_live_evidence = [dict(row) for row in rows]
        missing_live_evidence[0].pop("turntable_command_ack")
        with self.assertRaisesRegex(RuntimeError, "missing turntable_command_ack"):
            validate_formal_training_source(session, missing_live_evidence)
        inconsistent_calibration = [dict(row) for row in rows]
        inconsistent_calibration[0]["calibration_sha256"] = "0" * 64
        with self.assertRaisesRegex(RuntimeError, "calibration_sha256"):
            validate_formal_training_source(session, inconsistent_calibration)
        with self.assertRaises(TypeError):
            json.dumps(collector._evidence_capability)

        parameters = inspect.signature(FormalNpuCollector).parameters
        self.assertNotIn("evidence_trust", parameters)
        self.assertNotIn("formal_training_eligible", parameters)

    def test_dense_world_grid_rejects_nonfinite_converter_output(self) -> None:
        depth = np.array([[1000]], dtype=np.uint16)

        with self.assertRaisesRegex(ValueError, "non-finite"):
            depth_to_world_grid(
                depth,
                lambda _stream, _x, _y, _z: (float("nan"), 0.0, 0.0),
                depth_stream=object(),
            )

    def test_collector_persists_dense_npz_labels_and_training_manifest(self) -> None:
        state = {"angle": 0.0, "command_seq": 0}
        moves: list[float] = []
        transitions: list[str] = []
        calibration_source: dict[str, Path] = {}

        def snapshot() -> dict[str, object]:
            return {
                "rtthread": {"amp": "rtpa-live", "stepper_abi": "live"},
                "motion": {
                    "turntable": {
                        "actual": state["angle"],
                        "moving": False,
                        "fault": False,
                        "command_seq": state["command_seq"],
                        "command_ack": state["command_seq"],
                    },
                    "height": {"actual": 375.0, "moving": False, "fault": False},
                    "pan": {"actual": 0.0, "moving": False, "fault": False},
                    "tilt": {"actual": 70.0, "moving": False, "fault": False},
                }
            }

        def move(angle: float) -> dict[str, object]:
            moves.append(angle)
            state["angle"] = angle
            state["command_seq"] += 1
            return {
                "ok": True,
                "backend": "rtpa",
                "angle_feedback_observed_unix_ns": time.time_ns(),
                "angle_feedback_observed_monotonic_ns": time.perf_counter_ns(),
                "angle_feedback_monotonic_clock": "perf_counter",
                "previous_command_seq": state["command_seq"] - 1,
                "motion": {
                    "turntable": {
                        "command_seq": state["command_seq"],
                        "command_ack": state["command_seq"],
                    }
                },
            }

        def capture(step: CaptureStep, paths) -> dict[str, object]:
            Image.new("RGB", (2, 2), (20 + step.sequence_index, 30, 40)).save(paths.rgb)
            Image.fromarray(
                np.full((2, 2), 1000 + step.sequence_index, dtype=np.uint16)
            ).save(paths.depth_raw)
            Image.fromarray(
                np.full((2, 2), 200 + step.sequence_index, dtype=np.uint8)
            ).save(paths.depth_preview)
            paths.ply.write_text("ply\nformat ascii 1.0\nelement vertex 0\nend_header\n", encoding="ascii")
            depth = np.full((2, 2), 1000.0 + step.sequence_index, dtype=np.float32)
            points = np.array(
                [[[0.0, 20.0, 0.0], [20.0, 20.0, 0.0]], [[0.0, 30.0, 20.0], [20.0, 30.0, 20.0]]],
                dtype=np.float32,
            )
            points[..., 0] += step.sequence_index
            np.savez_compressed(paths.dense_npz, depth_mm=depth, world_points_mm=points)
            base = step.sequence_index * 10000
            return {
                "points": 4,
                "source": "formal_synchronized",
                "synchronized": True,
                "registration": "depth_to_color_openni",
                "roi_depth_valid_pixels": 4,
                "roi_depth_total_pixels": 4,
                "roi_depth_valid_ratio": 1.0,
                "rgb_hardware_timestamp_us": base,
                "depth_hardware_timestamp_us": base + 5000,
                "rgb_frame_index": step.sequence_index,
                "depth_frame_index": step.sequence_index,
                "sync_delta_ms": 5.0,
                "max_sync_delta_ms": 40.0,
                "roi_depth_available": True,
                "roi_depth_source": "turntable_roi_calibration",
                "roi_depth_evidence": {
                    "calibration_path": str(calibration_source["path"]),
                },
                "evidence_trust": "trusted_production",
                "evidence_source": "production_cli",
                "formal_training_eligible": True,
            }

        schedule = [
            CaptureStep(0, "empty_turntable", 0, 100, 0, 0, 0.0),
            CaptureStep(1, "object", 0, 100, 0, 0, 0.0),
            CaptureStep(2, "object", 0, 100, 0, 1, 5.0),
            CaptureStep(3, "object", 0, 100, 0, 2, 10.0),
        ]
        with tempfile.TemporaryDirectory() as temp_dir:
            calibration_path = Path(temp_dir) / "turntable_roi.json"
            calibration_path.write_text(
                json.dumps(_roi_payload(), ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            calibration_path = calibration_path.resolve()
            calibration_source["path"] = calibration_path
            calibration_bytes = calibration_path.read_bytes()
            calibration_sha256 = hashlib.sha256(calibration_bytes).hexdigest()
            collector = FormalNpuCollector(
                output_dir=Path(temp_dir),
                calibration=calibration_path,
                config=FormalCaptureConfig((100, 200, 300), empty_turntable_frames=1),
                capture_func=capture,
                move_func=move,
                snapshot_func=snapshot,
                phase_transition_func=transitions.append,
            )
            with mock.patch(
                "npu.formal_collector.validate_formal_schedule",
                return_value={"object_records": 3, "test_fixture": True},
            ) as schedule_gate:
                result = collector.collect(
                    session_id="formal-test",
                    schedule=schedule,
                    formal_record_count_range=(4, 4),
                    empty_record_count_range=(1, 1),
                )
            session_dir = Path(result["session_dir"])
            rows = [json.loads(line) for line in (session_dir / "manifest.jsonl").read_text(encoding="utf-8").splitlines()]
            session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            calibration_snapshot_bytes = (session_dir / rows[0]["calibration_path"]).read_bytes()

        self.assertTrue(result["ok"])
        self.assertEqual(result["quality"], {"records": 4, "sessions": 1, "empty_turntable_records": 1})
        self.assertEqual(len(rows), 4)
        self.assertEqual(rows[1]["label_path"], "frame_0001_label.npz")
        self.assertEqual(rows[1]["dense_npz_path"], "frame_0001.npz")
        self.assertEqual(rows[1]["angle_deg"], 0.0)
        self.assertEqual(rows[3]["angle_deg"], 10.0)
        self.assertEqual(rows[3]["requested_angle_deg"], 10.0)
        self.assertEqual(rows[3]["actual_angle_deg"], 10.0)
        self.assertEqual(rows[3]["error_deg"], 0.0)
        self.assertEqual(rows[3]["turntable_command_seq"], 4)
        self.assertEqual(rows[3]["turntable_command_ack"], 4)
        self.assertEqual(rows[3]["motion_backend"], "rtpa")
        self.assertEqual(rows[3]["rtthread_amp"], "rtpa-live")
        self.assertEqual(rows[3]["stepper_abi"], "live")
        self.assertEqual(rows[3]["calibration_source_path"], str(calibration_path))
        self.assertEqual(rows[3]["calibration_sha256"], calibration_sha256)
        self.assertEqual(rows[3]["calibration_snapshot_path"], rows[3]["calibration_path"])
        self.assertEqual(rows[3]["roi_depth_calibration_sha256"], calibration_sha256)
        self.assertEqual(rows[3]["pseudo_label_calibration_sha256"], calibration_sha256)
        self.assertEqual(calibration_snapshot_bytes, calibration_bytes)
        self.assertEqual(session["state"], "complete")
        self.assertFalse(session["formal_training_eligible"])
        self.assertEqual(session["evidence_trust"], "untrusted")
        self.assertEqual(session["evidence_source"], "callback_injection")
        self.assertRegex(session["formal_training_eligibility_reason"], "injected callbacks")
        self.assertTrue(all(row["formal_training_eligible"] is False for row in rows))
        self.assertTrue(all(row["evidence_trust"] == "untrusted" for row in rows))
        self.assertTrue(all(row["evidence_source"] == "callback_injection" for row in rows))
        with self.assertRaisesRegex(RuntimeError, "not formal-training eligible"):
            validate_formal_training_source(session, rows)
        self.assertEqual(session["calibration"]["radius_mm"], 122.0)
        self.assertEqual(session["calibration_source_path"], str(calibration_path))
        self.assertEqual(session["calibration_sha256"], calibration_sha256)
        self.assertEqual(session["calibration_snapshot_path"], session["calibration_path"])
        self.assertEqual(moves, [0.0, 0.0, 5.0, 10.0])
        self.assertEqual(transitions, ["place_object"])
        self.assertEqual(schedule_gate.call_count, 2)


if __name__ == "__main__":
    unittest.main()
