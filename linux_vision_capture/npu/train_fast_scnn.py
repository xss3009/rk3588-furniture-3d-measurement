#!/usr/bin/env python3
"""Train Fast-SCNN on a two-class 320x320 segmentation dataset."""

from __future__ import annotations

import argparse
from pathlib import Path
import random
import sys
from typing import Any, Sequence

from npu.model_toolchain import DEFAULT_CONFIG_PATH, DependencyError, load_config, require_artifact, require_stage_dependencies


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Train Fast-SCNN 320x320 binary segmentation.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    parser.add_argument("--train-manifest", type=Path)
    parser.add_argument("--val-manifest", type=Path)
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts/fast_scnn_320"))
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--epochs", type=int)
    parser.add_argument("--check", action="store_true", help="Validate dependencies/config only; do not train or write files.")
    return parser


def _evaluate(model: Any, loader: Any, device: Any, ignore_index: int) -> tuple[float, float]:
    import torch

    model.eval()
    correct = total = intersection = union = 0
    with torch.no_grad():
        for images, labels in loader:
            predictions = model(images.to(device)).argmax(dim=1).cpu()
            valid = labels != ignore_index
            correct += int(((predictions == labels) & valid).sum())
            total += int(valid.sum())
            pred_foreground = (predictions == 1) & valid
            true_foreground = (labels == 1) & valid
            intersection += int((pred_foreground & true_foreground).sum())
            union += int((pred_foreground | true_foreground).sum())
    return correct / max(total, 1), intersection / max(union, 1)


def _run_training(args: argparse.Namespace, config: dict[str, Any]) -> int:
    import numpy as np
    import torch
    from torch import nn
    from torch.utils.data import DataLoader

    from npu.fast_scnn import FastSCNN
    from npu.quality_gates import validate_capture_records
    from npu.segmentation_data import SegmentationManifestDataset

    if args.train_manifest is None or args.val_manifest is None:
        raise ValueError("--train-manifest and --val-manifest are required unless --check is used")
    train_manifest = require_artifact(args.train_manifest, "training manifest")
    val_manifest = require_artifact(args.val_manifest, "validation manifest")
    if args.device.startswith("cuda") and not torch.cuda.is_available():
        raise RuntimeError("CUDA was requested but torch.cuda.is_available() is false; use --device cpu or install CUDA PyTorch")

    training = config["training"]
    dataset_config = config["dataset"]
    seed = int(training["seed"])
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)

    dataset_args = {
        "input_size": config["model"]["input_size"],
        "mean": dataset_config["mean"],
        "std": dataset_config["std"],
        "image_field": dataset_config["image_field"],
        "label_field": dataset_config["label_field"],
    }
    train_dataset = SegmentationManifestDataset(train_manifest, **dataset_args)
    val_dataset = SegmentationManifestDataset(val_manifest, **dataset_args)
    minimum_depth_ratio = float(config["quality_gates"]["roi_depth_valid_ratio_min"])
    validate_capture_records(
        train_dataset.records,
        minimum_depth_valid_ratio=minimum_depth_ratio,
        formal=True,
    )
    validate_capture_records(
        val_dataset.records,
        minimum_depth_valid_ratio=minimum_depth_ratio,
        formal=True,
    )
    train_loader = DataLoader(
        train_dataset,
        batch_size=int(training["batch_size"]),
        shuffle=True,
        num_workers=int(training["num_workers"]),
    )
    val_loader = DataLoader(
        val_dataset,
        batch_size=int(training["batch_size"]),
        shuffle=False,
        num_workers=int(training["num_workers"]),
    )

    device = torch.device(args.device)
    model = FastSCNN(num_classes=int(config["model"]["num_classes"])).to(device)
    criterion = nn.CrossEntropyLoss(ignore_index=int(dataset_config["ignore_index"]))
    optimizer = torch.optim.AdamW(
        model.parameters(),
        lr=float(training["learning_rate"]),
        weight_decay=float(training["weight_decay"]),
    )
    epochs = int(args.epochs if args.epochs is not None else training["epochs"])
    if epochs <= 0:
        raise ValueError("epochs must be positive")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    best_iou = -1.0
    for epoch in range(1, epochs + 1):
        model.train()
        running_loss = 0.0
        for images, labels in train_loader:
            images = images.to(device)
            labels = labels.to(device)
            optimizer.zero_grad(set_to_none=True)
            loss = criterion(model(images), labels)
            loss.backward()
            optimizer.step()
            running_loss += float(loss.detach())
        accuracy, foreground_iou = _evaluate(model, val_loader, device, int(dataset_config["ignore_index"]))
        checkpoint = {
            "architecture": "fast_scnn",
            "epoch": epoch,
            "model_state_dict": model.state_dict(),
            "config": config,
            "validation_foreground_iou": foreground_iou,
        }
        torch.save(checkpoint, args.output_dir / "last.pt")
        if foreground_iou > best_iou:
            best_iou = foreground_iou
            torch.save(checkpoint, args.output_dir / "best.pt")
        print(
            f"epoch={epoch}/{epochs} loss={running_loss / max(len(train_loader), 1):.6f} "
            f"val_accuracy={accuracy:.6f} val_foreground_iou={foreground_iou:.6f}"
        )
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        require_stage_dependencies("train")
        config = load_config(args.config)
        if args.check:
            print("train preflight OK: numpy, Pillow, torch, and config are available")
            return 0
        return _run_training(args, config)
    except (DependencyError, FileNotFoundError, ValueError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
