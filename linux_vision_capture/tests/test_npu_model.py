from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from npu.fast_scnn import FastSCNN
from npu.model_toolchain import (
    DEFAULT_CONFIG_PATH,
    DependencyError,
    check_stage_dependencies,
    load_config,
    require_artifact,
    require_stage_dependencies,
)
from npu.model_metrics import foreground_iou, prediction_agreement
from npu.train_fast_scnn import main as train_main
from npu.verify_model_outputs import main as verify_outputs_main


class ModelConfigTests(unittest.TestCase):
    def test_default_config_defines_fast_scnn_binary_320_rk3588_pipeline(self) -> None:
        config = load_config(DEFAULT_CONFIG_PATH)

        self.assertEqual(config["model"]["architecture"], "fast_scnn")
        self.assertEqual(config["model"]["input_size"], [320, 320])
        self.assertEqual(config["model"]["num_classes"], 2)
        self.assertEqual(config["dataset"]["ignore_index"], 255)
        self.assertEqual(config["onnx"]["input_shape"], [1, 3, 320, 320])
        self.assertEqual(config["rknn"]["target_platform"], "rk3588")
        self.assertTrue(config["rknn"]["do_quantization"])

        collection = config["formal_data_collection"]
        self.assertEqual(collection["empty_turntable_frames"], 100)
        self.assertEqual(collection["object_capture"]["angle_step_deg"], 5)
        self.assertEqual(collection["object_capture"]["frames_per_revolution"], 72)
        self.assertEqual(collection["object_capture"]["exposure_groups"], 3)
        self.assertEqual(collection["object_capture"]["revolutions_per_exposure"], [2, 3])
        self.assertEqual(collection["target_total_frames"], [500, 800])
        self.assertEqual(collection["split_by_session"], {"train": 0.70, "val": 0.15, "test": 0.15})

        legacy = config["legacy_data"]
        self.assertEqual(legacy["readable_rgb_depth_pairs"], 7)
        self.assertFalse(legacy["synchronized"])
        self.assertFalse(legacy["allowed_for_formal_training"])
        self.assertEqual(legacy["allowed_usage"], "pipeline_smoke_test_only")

        gates = config["quality_gates"]
        self.assertEqual(gates["roi_depth_valid_ratio_min"], 0.70)
        self.assertTrue(gates["pose_match_required"])
        self.assertTrue(gates["stationary_required"])
        self.assertEqual(gates["test_foreground_iou_min"], 0.90)
        self.assertEqual(gates["onnx_rknn_prediction_agreement_min"], 0.98)

    def test_dependency_error_names_stage_modules_and_install_hint(self) -> None:
        def fake_find_spec(module_name: str):
            return None if module_name in {"onnx", "rknn.api"} else object()

        self.assertEqual(check_stage_dependencies("onnx", find_spec=fake_find_spec), ["onnx"])
        with self.assertRaises(DependencyError) as caught:
            require_stage_dependencies("rknn", find_spec=fake_find_spec)
        message = str(caught.exception)
        self.assertIn("rknn", message)
        self.assertIn("rknn.api", message)
        self.assertIn("requirements-rknn.txt", message)

    def test_missing_artifact_is_rejected_without_creating_a_placeholder(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "fast_scnn.onnx"
            with self.assertRaisesRegex(FileNotFoundError, "ONNX model"):
                require_artifact(missing, "ONNX model")
            self.assertFalse(missing.exists())


class FastScnnTests(unittest.TestCase):
    def test_forward_returns_two_logits_at_320_by_320(self) -> None:
        import torch

        model = FastSCNN(num_classes=2).eval()
        with torch.no_grad():
            output = model(torch.zeros(1, 3, 320, 320))

        self.assertEqual(tuple(output.shape), (1, 2, 320, 320))

    def test_training_forward_accepts_a_single_frame_batch(self) -> None:
        import torch

        model = FastSCNN(num_classes=2).train()
        output = model(torch.zeros(1, 3, 320, 320))

        self.assertEqual(tuple(output.shape), (1, 2, 320, 320))

    def test_training_check_only_validates_environment_and_creates_no_checkpoint(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            output_dir = Path(tmp) / "weights"
            result = train_main(
                [
                    "--config",
                    str(DEFAULT_CONFIG_PATH),
                    "--output-dir",
                    str(output_dir),
                    "--check",
                ]
            )

            self.assertEqual(result, 0)
            self.assertFalse(output_dir.exists())


class ModelMetricTests(unittest.TestCase):
    def test_foreground_iou_ignores_255_pixels(self) -> None:
        import numpy as np

        prediction = np.array([[1, 1, 0], [0, 1, 1]], dtype=np.uint8)
        target = np.array([[1, 0, 0], [255, 1, 1]], dtype=np.uint8)
        self.assertAlmostEqual(foreground_iou(prediction, target, ignore_index=255), 0.75)

    def test_prediction_agreement_compares_argmax_masks(self) -> None:
        import numpy as np

        onnx_logits = np.array([[[[2, 0], [2, 0]], [[0, 2], [0, 2]]]], dtype=np.float32)
        rknn_logits = np.array([[[[3, 0], [0, 0]], [[0, 3], [3, 3]]]], dtype=np.float32)
        self.assertEqual(prediction_agreement(onnx_logits, rknn_logits), 0.75)

    def test_output_verifier_enforces_iou_and_consistency_thresholds(self) -> None:
        import numpy as np

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            labels = np.array([[[0, 1], [1, 0]]], dtype=np.uint8)
            matching_logits = np.array([[[[3, 0], [0, 3]], [[0, 3], [3, 0]]]], dtype=np.float32)
            mismatching_logits = matching_logits.copy()
            mismatching_logits[:, :, 0, 0] = mismatching_logits[:, ::-1, 0, 0]
            np.save(root / "labels.npy", labels)
            np.save(root / "onnx.npy", matching_logits)
            np.save(root / "rknn.npy", matching_logits)

            passed = verify_outputs_main(
                [
                    "--labels",
                    str(root / "labels.npy"),
                    "--onnx-logits",
                    str(root / "onnx.npy"),
                    "--rknn-logits",
                    str(root / "rknn.npy"),
                ]
            )
            np.save(root / "rknn.npy", mismatching_logits)
            failed = verify_outputs_main(
                [
                    "--labels",
                    str(root / "labels.npy"),
                    "--onnx-logits",
                    str(root / "onnx.npy"),
                    "--rknn-logits",
                    str(root / "rknn.npy"),
                ]
            )

            self.assertEqual(passed, 0)
            self.assertEqual(failed, 3)


if __name__ == "__main__":
    unittest.main()
