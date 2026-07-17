from __future__ import annotations

import importlib
import importlib.util
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import unittest

from PIL import Image


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def _pipeline_module():
    spec = importlib.util.find_spec("npu.npu_pipeline")
    if spec is None:
        raise AssertionError("npu.npu_pipeline must be implemented")
    return importlib.import_module("npu.npu_pipeline")


def _write_frames(root: Path) -> list[Path]:
    frames: list[Path] = []
    for index, color in enumerate(((255, 0, 0), (0, 255, 0), (0, 0, 255), (20, 40, 60))):
        path = root / f"frame_{index}.png"
        Image.new("RGB", (640, 480), color).save(path)
        frames.append(path)
    return frames


def _argument_path(command: list[str], option: str) -> Path:
    return Path(command[command.index(option) + 1])


class FakeRuntime:
    def __init__(self, *, invalid_frame: int | None = None, invalid_kind: str = "size") -> None:
        self.invalid_frame = invalid_frame
        self.invalid_kind = invalid_kind
        self.commands: list[list[str]] = []

    def __call__(self, command: list[str], **_kwargs: object) -> SimpleNamespace:
        command = [str(item) for item in command]
        frame_index = len(self.commands)
        self.commands.append(command)
        rgb_path = _argument_path(command, "--rgb")
        mask_path = _argument_path(command, "--mask-out")
        probability_path = _argument_path(command, "--prob-out")

        if self.invalid_frame == frame_index and self.invalid_kind == "runtime":
            return SimpleNamespace(
                returncode=2,
                stdout=json.dumps(
                    {
                        "status": "error",
                        "error": "rknn_run failed",
                        "fallback_used": False,
                    }
                ),
                stderr="",
            )

        payload = bytes([0, 255]) * (320 * 320 // 2)
        if self.invalid_frame == frame_index and self.invalid_kind == "size":
            payload = payload[:-1]
        if self.invalid_frame == frame_index and self.invalid_kind == "values":
            payload = bytes([0, 1]) * (320 * 320 // 2)
        mask_path.write_bytes(payload)
        probability_path.write_bytes(bytes(320 * 320 * 4))
        model_path = _argument_path(command, "--model")
        model_sha256 = hashlib.sha256(model_path.read_bytes()).hexdigest()
        if self.invalid_frame == frame_index and self.invalid_kind == "model_hash":
            model_sha256 = "0" * 64
        status = {
            "status": "ok",
            "model_sha256": model_sha256,
            "inference_ms": 3.25,
            "mask_output": str(mask_path),
            "probability_output": str(probability_path),
            "fallback_used": False,
            "fallback_reason": None,
        }
        return SimpleNamespace(returncode=0, stdout=json.dumps(status), stderr="")


class NpuPipelineTests(unittest.TestCase):
    def test_off_keeps_pointcloud_geometry_but_marks_segmentation_and_measurement_unavailable(self) -> None:
        api = _pipeline_module()

        def forbidden_runner(_command: list[str], **_kwargs: object) -> SimpleNamespace:
            raise AssertionError("off mode must not invoke the runtime")

        result = api.run_npu_pipeline(
            [Path("missing") / f"frame_{index}.png" for index in range(4)],
            Path("unused-output"),
            mode="off",
            model_path=Path("missing-model.rknn"),
            runtime_path=Path("missing-runtime"),
            command_runner=forbidden_runner,
        )

        self.assertIsNone(result["roi_source"])
        self.assertEqual(result["pointcloud_source"], "geometry_roi")
        self.assertFalse(result["foreground_available"])
        self.assertEqual(result["mask_paths"], [])
        self.assertFalse(result["processing"]["segmentation"]["available"])
        self.assertEqual(result["processing"]["segmentation"]["reason"], "disabled")
        self.assertFalse(result["processing"]["measurement"]["available"])
        self.assertEqual(
            result["processing"]["measurement"]["reason"],
            "foreground_segmentation_unavailable",
        )
        npu = result["processing"]["npu"]
        self.assertFalse(npu["attempted"])
        self.assertFalse(npu["success"])
        self.assertFalse(npu["fallback_used"])
        self.assertIsNone(npu["fallback_reason"])

    def test_auto_missing_artifact_marks_segmentation_and_measurement_unavailable(self) -> None:
        api = _pipeline_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            frames = _write_frames(root)
            runtime = root / "rknn_fast_scnn"
            runtime.write_bytes(b"runtime")
            result = api.run_npu_pipeline(
                frames,
                root / "outputs",
                mode="auto",
                model_path=root / "missing.rknn",
                runtime_path=runtime,
            )

        self.assertIsNone(result["roi_source"])
        self.assertEqual(result["pointcloud_source"], "geometry_roi")
        self.assertFalse(result["foreground_available"])
        self.assertFalse(result["processing"]["segmentation"]["available"])
        self.assertIn("model", result["processing"]["segmentation"]["reason"])
        self.assertFalse(result["processing"]["measurement"]["available"])
        self.assertEqual(
            result["processing"]["measurement"]["reason"],
            "foreground_segmentation_unavailable",
        )
        npu = result["processing"]["npu"]
        self.assertFalse(npu["attempted"])
        self.assertFalse(npu["success"])
        self.assertTrue(npu["fallback_used"])
        self.assertIn("model", npu["fallback_reason"])

    def test_required_missing_runtime_raises_with_failure_metadata(self) -> None:
        api = _pipeline_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            model = root / "model.rknn"
            model.write_bytes(b"model")
            with self.assertRaises(api.NpuPipelineError) as caught:
                api.run_npu_pipeline(
                    _write_frames(root),
                    root / "outputs",
                    mode="required",
                    model_path=model,
                    runtime_path=root / "missing-runtime",
                )

        self.assertIn("runtime", str(caught.exception))
        processing = caught.exception.processing
        self.assertIsNone(processing["roi_source"])
        self.assertFalse(processing["npu"]["success"])
        self.assertFalse(processing["npu"]["fallback_used"])
        error = processing["npu"].get("error")
        self.assertIsInstance(error, str)
        self.assertIn("runtime", error)

    def test_four_valid_frames_adopt_npu_masks_and_record_processing(self) -> None:
        api = _pipeline_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            frames = _write_frames(root)
            model = root / "model.rknn"
            runtime = root / "rknn_fast_scnn"
            model.write_bytes(b"model")
            runtime.write_bytes(b"runtime")
            runner = FakeRuntime()

            result = api.run_npu_pipeline(
                frames,
                root / "outputs",
                mode="required",
                model_path=model,
                runtime_path=runtime,
                command_runner=runner,
            )

            self.assertEqual(len(runner.commands), 4)
            for command in runner.commands:
                rgb_payload = _argument_path(command, "--rgb").read_bytes()
                self.assertEqual(len(rgb_payload), 320 * 320 * 3)
            self.assertEqual(_argument_path(runner.commands[0], "--rgb").read_bytes()[:3], b"\xff\x00\x00")
            for mask_path in result["mask_paths"]:
                payload = Path(mask_path).read_bytes()
                self.assertEqual(len(payload), 320 * 320)
                self.assertEqual(set(payload), {0, 255})

        self.assertEqual(result["roi_source"], "npu_mask")
        self.assertTrue(result["foreground_available"])
        self.assertEqual(len(result["mask_paths"]), 4)
        npu = result["processing"]["npu"]
        self.assertTrue(npu["attempted"])
        self.assertTrue(npu["success"])
        self.assertEqual(npu["frames_succeeded"], 4)
        self.assertFalse(npu["fallback_used"])
        self.assertIsNone(npu["fallback_reason"])

    def test_auto_rejects_invalid_mask_and_does_not_adopt_partial_success(self) -> None:
        api = _pipeline_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            model = root / "model.rknn"
            runtime = root / "rknn_fast_scnn"
            model.write_bytes(b"model")
            runtime.write_bytes(b"runtime")
            runner = FakeRuntime(invalid_frame=2, invalid_kind="size")
            result = api.run_npu_pipeline(
                _write_frames(root),
                root / "outputs",
                mode="auto",
                model_path=model,
                runtime_path=runtime,
                command_runner=runner,
            )
            self.assertEqual(list((root / "outputs").glob("npu_mask_*.u8")), [])

        self.assertEqual(len(runner.commands), 3)
        self.assertIsNone(result["roi_source"])
        self.assertEqual(result["mask_paths"], [])
        npu = result["processing"]["npu"]
        self.assertTrue(npu["attempted"])
        self.assertFalse(npu["success"])
        self.assertEqual(npu["frames_succeeded"], 2)
        self.assertTrue(npu["fallback_used"])
        self.assertIn("102400", npu["fallback_reason"])

    def test_required_rejects_mask_values_outside_zero_and_255(self) -> None:
        api = _pipeline_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            model = root / "model.rknn"
            runtime = root / "rknn_fast_scnn"
            model.write_bytes(b"model")
            runtime.write_bytes(b"runtime")
            runner = FakeRuntime(invalid_frame=0, invalid_kind="values")
            with self.assertRaises(api.NpuPipelineError) as caught:
                api.run_npu_pipeline(
                    _write_frames(root),
                    root / "outputs",
                    mode="required",
                    model_path=model,
                    runtime_path=runtime,
                    command_runner=runner,
                )

        self.assertIn("0/255", str(caught.exception))
        self.assertFalse(caught.exception.processing["npu"]["success"])
        self.assertEqual(caught.exception.processing["npu"]["frames_succeeded"], 0)

    def test_auto_falls_back_when_runtime_reports_failure(self) -> None:
        api = _pipeline_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            model = root / "model.rknn"
            runtime = root / "rknn_fast_scnn"
            model.write_bytes(b"model")
            runtime.write_bytes(b"runtime")
            result = api.run_npu_pipeline(
                _write_frames(root),
                root / "outputs",
                mode="auto",
                model_path=model,
                runtime_path=runtime,
                command_runner=FakeRuntime(invalid_frame=0, invalid_kind="runtime"),
            )

        self.assertIsNone(result["roi_source"])
        self.assertFalse(result["processing"]["npu"]["success"])
        self.assertIn("rknn_run failed", result["processing"]["npu"]["fallback_reason"])

    def test_auto_rejects_success_status_for_a_different_model(self) -> None:
        api = _pipeline_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            model = root / "model.rknn"
            runtime = root / "rknn_fast_scnn"
            model.write_bytes(b"real model")
            runtime.write_bytes(b"runtime")
            result = api.run_npu_pipeline(
                _write_frames(root),
                root / "outputs",
                mode="auto",
                model_path=model,
                runtime_path=runtime,
                command_runner=FakeRuntime(invalid_frame=0, invalid_kind="model_hash"),
            )

        self.assertIsNone(result["roi_source"])
        self.assertFalse(result["processing"]["npu"]["success"])
        self.assertIn("model_sha256", result["processing"]["npu"]["fallback_reason"])


if __name__ == "__main__":
    unittest.main()
