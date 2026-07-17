#!/usr/bin/env python3
"""Export a real Fast-SCNN checkpoint to ONNX."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Any, Sequence

from npu.model_toolchain import DEFAULT_CONFIG_PATH, DependencyError, load_config, require_artifact, require_stage_dependencies


def _load_checkpoint(torch_module: Any, checkpoint_path: Path) -> Any:
    try:
        return torch_module.load(
            checkpoint_path,
            map_location="cpu",
            weights_only=False,
        )
    except TypeError as exc:
        message = str(exc).lower()
        unsupported_weights_only = "weights_only" in message and (
            "unexpected keyword argument" in message
            or "invalid keyword argument" in message
        )
        if not unsupported_weights_only:
            raise
    return torch_module.load(checkpoint_path, map_location="cpu")


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Export a trained Fast-SCNN checkpoint to ONNX.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--output", type=Path, default=Path("artifacts/fast_scnn_320/fast_scnn_320.onnx"))
    parser.add_argument("--check", action="store_true", help="Validate dependencies/config only; do not export.")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        require_stage_dependencies("onnx")
        config = load_config(args.config)
        if args.check:
            print("ONNX preflight OK: torch, onnx, and config are available")
            return 0
        if args.checkpoint is None:
            raise ValueError("--checkpoint is required unless --check is used")
        checkpoint_path = require_artifact(args.checkpoint, "training checkpoint")

        import onnx
        import torch
        from npu.fast_scnn import FastSCNN

        checkpoint = _load_checkpoint(torch, checkpoint_path)
        if not isinstance(checkpoint, dict) or "model_state_dict" not in checkpoint:
            raise ValueError(f"checkpoint has no model_state_dict: {checkpoint_path}")
        if checkpoint.get("architecture") != "fast_scnn":
            raise ValueError(f"checkpoint architecture is not fast_scnn: {checkpoint_path}")
        model = FastSCNN(num_classes=int(config["model"]["num_classes"]))
        model.load_state_dict(checkpoint["model_state_dict"], strict=True)
        model.eval()
        onnx_config = config["onnx"]
        dummy_input = torch.zeros(*onnx_config["input_shape"], dtype=torch.float32)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        torch.onnx.export(
            model,
            dummy_input,
            args.output,
            opset_version=int(onnx_config["opset_version"]),
            input_names=[onnx_config["input_name"]],
            output_names=[onnx_config["output_name"]],
            do_constant_folding=True,
        )
        exported = onnx.load(str(args.output))
        onnx.checker.check_model(exported)
        print(f"output={args.output} input_shape={onnx_config['input_shape']}")
        return 0
    except (DependencyError, FileNotFoundError, ValueError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
