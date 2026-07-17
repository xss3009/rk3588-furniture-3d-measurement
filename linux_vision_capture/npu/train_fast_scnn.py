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
    parser.add_argument(
        "--smoke-batches",
        type=int,
        help=(
            "Run at most this many real train and validation batches per epoch. "
            "Intended only for end-to-end smoke verification."
        ),
    )
    parser.add_argument("--check", action="store_true", help="Validate dependencies/config only; do not train or write files.")
    return parser


def _evaluate(
    model: Any,
    loader: Any,
    device: Any,
    ignore_index: int,
    *,
    max_batches: int | None = None,
) -> tuple[float, float]:
    import torch

    model.eval()
    correct = total = intersection = union = 0
    with torch.no_grad():
        for batch_index, (images, labels) in enumerate(loader, start=1):
            predictions = model(images.to(device)).argmax(dim=1).cpu()
            valid = labels != ignore_index
            correct += int(((predictions == labels) & valid).sum())
            total += int(valid.sum())
            pred_foreground = (predictions == 1) & valid
            true_foreground = (labels == 1) & valid
            intersection += int((pred_foreground & true_foreground).sum())
            union += int((pred_foreground | true_foreground).sum())
            if max_batches is not None and batch_index >= max_batches:
                break
    return correct / max(total, 1), intersection / max(union, 1)


def _run_training(args: argparse.Namespace, config: dict[str, Any]) -> int:
    import numpy as np
    import torch
    from torch import nn
    from torch.utils.data import DataLoader

    from npu.fast_scnn import FastSCNN
    from npu.quality_gates import (
        FORMAL_ARTIFACT_PATH_FIELDS,
        FORMAL_CONTENT_HASH_FIELDS,
        QualityGateError,
        SESSION_CONTRACT_PATH_FIELD,
        load_formal_session_contract,
        validate_capture_records,
        validate_formal_training_provenance,
    )
    from npu.segmentation_data import SegmentationManifestDataset, validate_split_leakage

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
    collection_config = config["formal_data_collection"]
    object_capture = collection_config["object_capture"]
    validation_args = {
        "minimum_depth_valid_ratio": minimum_depth_ratio,
        "formal": True,
        "formal_record_count_range": collection_config["target_total_frames"],
        "empty_turntable_record_count_range": collection_config.get(
            "empty_turntable_frames_range", (90, 110)
        ),
        "maximum_sync_delta_ms": float(
            config["quality_gates"].get("rgb_depth_sync_delta_ms_max", 40.0)
        ),
        "angle_step_deg": float(object_capture["angle_step_deg"]),
        "frames_per_revolution": int(object_capture["frames_per_revolution"]),
        "exposure_group_count": int(object_capture["exposure_groups"]),
        "revolutions_per_exposure": object_capture["revolutions_per_exposure"],
        "maximum_angle_error_deg": 0.3,
    }
    artifact_hash_cache: dict[str, str] = {}
    validate_capture_records(
        train_dataset.records,
        base_dir=train_manifest.parent,
        manifest_path=train_manifest,
        line_numbers=train_dataset.record_line_numbers,
        hash_cache=artifact_hash_cache,
        **validation_args,
    )
    validate_capture_records(
        val_dataset.records,
        base_dir=val_manifest.parent,
        manifest_path=val_manifest,
        line_numbers=val_dataset.record_line_numbers,
        hash_cache=artifact_hash_cache,
        **validation_args,
    )
    validate_split_leakage(
        {
            "train": train_dataset.entries,
            "val": val_dataset.entries,
        },
        artifact_fields=FORMAL_ARTIFACT_PATH_FIELDS,
        content_fields=FORMAL_CONTENT_HASH_FIELDS,
        shared_within_session_fields=("calibration_path",),
        hash_cache=artifact_hash_cache,
    )
    contract_cache = {}
    contract_bindings = []
    for dataset in (train_dataset, val_dataset):
        for entry in dataset.entries:
            contract_value = entry.record.get(SESSION_CONTRACT_PATH_FIELD)
            if contract_value is None:
                contract_path = entry.manifest_path.parent / "session.json"
            elif not isinstance(contract_value, str) or not contract_value.strip():
                raise QualityGateError(
                    f"{entry.context(SESSION_CONTRACT_PATH_FIELD)} actual={contract_value!r}: "
                    "session contract path must be a non-empty string"
                )
            else:
                contract_path = Path(contract_value)
                if contract_path.is_absolute():
                    raise QualityGateError(
                        f"{entry.context(SESSION_CONTRACT_PATH_FIELD)} actual={contract_value!r}: "
                        "absolute session contract paths are forbidden"
                    )
                contract_path = entry.root / contract_path
            contract_path = contract_path.resolve()
            if contract_path.name != "session.json":
                raise QualityGateError(
                    f"{entry.context(SESSION_CONTRACT_PATH_FIELD)} actual={contract_value!r}: "
                    "contract filename must be session.json"
                )
            dataset_root = entry.manifest_path.parent.parent.resolve()
            try:
                contract_path.relative_to(dataset_root)
            except ValueError as exc:
                raise QualityGateError(
                    f"{entry.context(SESSION_CONTRACT_PATH_FIELD)} actual={contract_value!r}: "
                    f"contract resolves outside controlled dataset root {dataset_root}"
                ) from exc
            contract = contract_cache.get(contract_path)
            if contract is None:
                contract = load_formal_session_contract(
                    contract_path,
                    session_id=entry.record.get("session_id"),
                )
                contract_cache[contract_path] = contract
            contract_bindings.append((entry.record, contract, contract_path))
    validate_formal_training_provenance(contract_bindings)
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
    smoke_batches = args.smoke_batches
    if smoke_batches is not None and smoke_batches <= 0:
        raise ValueError("--smoke-batches must be a positive integer")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    best_iou = -1.0
    for epoch in range(1, epochs + 1):
        model.train()
        running_loss = 0.0
        train_batches = 0
        for images, labels in train_loader:
            images = images.to(device)
            labels = labels.to(device)
            optimizer.zero_grad(set_to_none=True)
            loss = criterion(model(images), labels)
            loss.backward()
            optimizer.step()
            running_loss += float(loss.detach())
            train_batches += 1
            if smoke_batches is not None and train_batches >= smoke_batches:
                break
        accuracy, foreground_iou = _evaluate(
            model,
            val_loader,
            device,
            int(dataset_config["ignore_index"]),
            max_batches=smoke_batches,
        )
        checkpoint = {
            "architecture": "fast_scnn",
            "epoch": epoch,
            "model_state_dict": model.state_dict(),
            "config": config,
            "validation_foreground_iou": foreground_iou,
            "smoke_batches_per_phase": smoke_batches,
        }
        torch.save(checkpoint, args.output_dir / "last.pt")
        if foreground_iou > best_iou:
            best_iou = foreground_iou
            torch.save(checkpoint, args.output_dir / "best.pt")
        print(
            f"epoch={epoch}/{epochs} loss={running_loss / max(train_batches, 1):.6f} "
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
