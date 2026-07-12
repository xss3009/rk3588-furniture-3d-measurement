#!/usr/bin/env python3
"""Enforce held-out IoU and ONNX/RKNN output consistency thresholds."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Sequence

import numpy as np

from npu.model_metrics import foreground_iou, prediction_agreement
from npu.model_toolchain import DEFAULT_CONFIG_PATH, load_config, require_artifact


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Verify real ONNX and RKNN outputs against held-out labels.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    parser.add_argument("--labels", type=Path, required=True, help="N,H,W class IDs with ignore=255.")
    parser.add_argument("--onnx-logits", type=Path, required=True, help="N,2,H,W ONNX logits.")
    parser.add_argument("--rknn-logits", type=Path, required=True, help="N,2,H,W RKNN logits.")
    return parser


def _load_array(path: Path, description: str) -> np.ndarray:
    artifact = require_artifact(path, description)
    value = np.load(artifact)
    if isinstance(value, np.lib.npyio.NpzFile):
        try:
            if len(value.files) != 1:
                raise ValueError(f"{description} NPZ must contain exactly one array: {artifact}")
            return value[value.files[0]]
        finally:
            value.close()
    return value


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        config = load_config(args.config)
        labels = _load_array(args.labels, "test labels")
        onnx_logits = _load_array(args.onnx_logits, "ONNX logits")
        rknn_logits = _load_array(args.rknn_logits, "RKNN logits")
        if labels.ndim != 3:
            raise ValueError("test labels must have N,H,W shape")
        if onnx_logits.shape[0] != labels.shape[0] or onnx_logits.shape[2:] != labels.shape[1:]:
            raise ValueError("ONNX logits batch/spatial dimensions must match labels")
        if rknn_logits.shape[0] != labels.shape[0] or rknn_logits.shape[2:] != labels.shape[1:]:
            raise ValueError("RKNN logits batch/spatial dimensions must match labels")

        onnx_iou = foreground_iou(onnx_logits.argmax(axis=1), labels)
        rknn_iou = foreground_iou(rknn_logits.argmax(axis=1), labels)
        agreement = prediction_agreement(onnx_logits, rknn_logits)
        gates = config["quality_gates"]
        iou_min = float(gates["test_foreground_iou_min"])
        agreement_min = float(gates["onnx_rknn_prediction_agreement_min"])
        result = {
            "onnx_foreground_iou": onnx_iou,
            "rknn_foreground_iou": rknn_iou,
            "onnx_rknn_prediction_agreement": agreement,
            "required_foreground_iou": iou_min,
            "required_prediction_agreement": agreement_min,
        }
        print(json.dumps(result, sort_keys=True))
        if onnx_iou < iou_min or rknn_iou < iou_min or agreement < agreement_min:
            print("ERROR: model output acceptance gate failed", file=sys.stderr)
            return 3
        return 0
    except (FileNotFoundError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
