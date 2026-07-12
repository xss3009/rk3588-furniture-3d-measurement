#!/usr/bin/env python3
"""Convert a validated ONNX model to RKNN without accessing a board."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Sequence

from npu.model_toolchain import DEFAULT_CONFIG_PATH, DependencyError, load_config, require_artifact, require_stage_dependencies


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Convert Fast-SCNN ONNX to an RK3588 RKNN model.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    parser.add_argument("--onnx", type=Path)
    parser.add_argument("--dataset", type=Path, help="RKNN quantization dataset text file containing representative image paths.")
    parser.add_argument("--output", type=Path, default=Path("artifacts/fast_scnn_320/fast_scnn_320.rknn"))
    parser.add_argument("--check", action="store_true", help="Validate dependencies/config only; do not convert.")
    return parser


def _require_rknn_success(code: int, operation: str) -> None:
    if code != 0:
        raise RuntimeError(f"RKNN {operation} failed with code {code}")


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        require_stage_dependencies("rknn")
        config = load_config(args.config)
        if args.check:
            print("RKNN preflight OK: RKNN-Toolkit2 and config are available; no board was accessed")
            return 0
        if args.onnx is None:
            raise ValueError("--onnx is required unless --check is used")
        onnx_path = require_artifact(args.onnx, "ONNX model")
        rknn_config = config["rknn"]
        quantization_dataset = None
        if bool(rknn_config["do_quantization"]):
            if args.dataset is None:
                raise ValueError("--dataset is required for int8 quantization; no synthetic calibration data will be generated")
            quantization_dataset = require_artifact(args.dataset, "RKNN quantization dataset")

        from rknn.api import RKNN

        dataset_config = config["dataset"]
        mean_values = [[float(value) * 255.0 for value in dataset_config["mean"]]]
        std_values = [[float(value) * 255.0 for value in dataset_config["std"]]]
        converter = RKNN(verbose=True)
        try:
            _require_rknn_success(
                converter.config(
                    target_platform=rknn_config["target_platform"],
                    mean_values=mean_values,
                    std_values=std_values,
                    quantized_dtype=rknn_config["quantized_dtype"],
                ),
                "config",
            )
            _require_rknn_success(converter.load_onnx(model=str(onnx_path)), "load_onnx")
            _require_rknn_success(
                converter.build(
                    do_quantization=bool(rknn_config["do_quantization"]),
                    dataset=str(quantization_dataset) if quantization_dataset is not None else None,
                ),
                "build",
            )
            args.output.parent.mkdir(parents=True, exist_ok=True)
            _require_rknn_success(converter.export_rknn(str(args.output)), "export_rknn")
        finally:
            converter.release()
        print(f"output={args.output} target={rknn_config['target_platform']} board_access=false")
        return 0
    except (DependencyError, FileNotFoundError, ValueError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
