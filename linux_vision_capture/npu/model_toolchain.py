"""Shared configuration and preflight checks for the model toolchain."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from typing import Any, Callable


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "configs" / "fast_scnn_320.json"

_STAGE_MODULES = {
    "train": ("numpy", "PIL", "torch"),
    "onnx": ("numpy", "torch", "onnx"),
    "rknn": ("numpy", "rknn.api"),
}

_STAGE_HINTS = {
    "train": "Install packages from npu/requirements-host.txt.",
    "onnx": "Install packages from npu/requirements-host.txt.",
    "rknn": "Install the matching RKNN-Toolkit2 wheel described in npu/requirements-rknn.txt.",
}


class DependencyError(RuntimeError):
    pass


def load_config(path: Path | str = DEFAULT_CONFIG_PATH) -> dict[str, Any]:
    config_path = Path(path)
    config = json.loads(config_path.read_text(encoding="utf-8"))
    if config.get("schema_version") != 1:
        raise ValueError("unsupported model config schema_version")
    model = config.get("model", {})
    dataset = config.get("dataset", {})
    onnx = config.get("onnx", {})
    rknn = config.get("rknn", {})
    legacy = config.get("legacy_data", {})
    collection = config.get("formal_data_collection", {})
    gates = config.get("quality_gates", {})
    if model.get("architecture") != "fast_scnn":
        raise ValueError("model.architecture must be fast_scnn")
    if model.get("input_size") != [320, 320] or model.get("num_classes") != 2:
        raise ValueError("this toolchain requires Fast-SCNN 320x320 with two classes")
    if dataset.get("ignore_index") != 255:
        raise ValueError("dataset.ignore_index must be 255")
    if onnx.get("input_shape") != [1, 3, 320, 320]:
        raise ValueError("onnx.input_shape must be [1, 3, 320, 320]")
    if str(rknn.get("target_platform", "")).lower() != "rk3588":
        raise ValueError("rknn.target_platform must be rk3588")
    if legacy.get("allowed_for_formal_training") is not False or legacy.get("synchronized") is not False:
        raise ValueError("legacy unsynchronized data must be excluded from formal training")
    if collection.get("empty_turntable_frames") != 100 or collection.get("target_total_frames") != [500, 800]:
        raise ValueError("formal data collection must define 100 empty frames and a 500..800 frame target")
    object_capture = collection.get("object_capture", {})
    if (
        object_capture.get("angle_step_deg") != 5
        or object_capture.get("frames_per_revolution") != 72
        or object_capture.get("exposure_groups") != 3
        or object_capture.get("revolutions_per_exposure") != [2, 3]
    ):
        raise ValueError("formal object capture must use 5 degree steps, 3 exposures, and 2..3 revolutions per exposure")
    if collection.get("split_by_session") != {"train": 0.70, "val": 0.15, "test": 0.15}:
        raise ValueError("formal split must be session-grouped 70/15/15")
    expected_gates = {
        "roi_depth_valid_ratio_min": 0.70,
        "pose_match_required": True,
        "stationary_required": True,
        "test_foreground_iou_min": 0.90,
        "onnx_rknn_prediction_agreement_min": 0.98,
    }
    if any(gates.get(name) != value for name, value in expected_gates.items()):
        raise ValueError("quality_gates do not match the required capture and model acceptance thresholds")
    return config


def check_stage_dependencies(
    stage: str,
    *,
    find_spec: Callable[[str], object | None] = importlib.util.find_spec,
) -> list[str]:
    if stage not in _STAGE_MODULES:
        raise ValueError(f"unknown toolchain stage: {stage}")
    missing = []
    for module_name in _STAGE_MODULES[stage]:
        try:
            available = find_spec(module_name) is not None
        except (ImportError, ModuleNotFoundError, ValueError):
            available = False
        if not available:
            missing.append(module_name)
    return missing


def require_stage_dependencies(
    stage: str,
    *,
    find_spec: Callable[[str], object | None] = importlib.util.find_spec,
) -> None:
    missing = check_stage_dependencies(stage, find_spec=find_spec)
    if missing:
        modules = ", ".join(missing)
        raise DependencyError(f"Missing dependencies for {stage}: {modules}. {_STAGE_HINTS[stage]}")


def require_artifact(path: Path | str, description: str) -> Path:
    artifact = Path(path)
    if not artifact.is_file():
        raise FileNotFoundError(f"{description} does not exist: {artifact}")
    if artifact.stat().st_size == 0:
        raise ValueError(f"{description} is empty: {artifact}")
    return artifact
