# NPU dataset and model toolchain

This directory is independent of capture production code. It does not download
datasets, train during checks, create placeholder models, or access an RK3588
board.

The seven currently readable board-side RGB/depth pairs came from an old,
unsynchronized path. They are explicitly excluded from formal training and may
only be used for pipeline smoke tests.

## Pseudo-labels

Input is an NPZ with registered arrays:

- `depth_mm`: `H x W`, positive finite depth in millimetres.
- `world_points_mm`: `H x W x 3`, world coordinates in millimetres.

Turntable calibration JSON contains `center_world_mm`,
`plane_normal_world`, and `radius_mm` (normally `122.0`). Pixels at radial
distance `<= 122 mm` and signed plane height `2..400 mm` are foreground.
Invalid depth/world points, their configured 4-neighbour boundary, and both
sides of depth discontinuities are ignore. Other pixels are background.

```powershell
python -m npu.generate_pseudo_labels --input frame.npz --calibration turntable.json --output labels.npz
```

Output NPZ contains boolean `background`, `foreground`, `ignore`, plus
`class_ids` (`0`, `1`, `255`).

## Session split

The input JSONL must contain `session_id` on every row. Records are grouped by
session before the deterministic 70/15/15 split, so one session cannot occur in
multiple outputs.

```powershell
python -m npu.split_dataset --manifest manifest.jsonl --output-dir splits --seed competition-2026
```

Formal collection is fixed in `configs/fast_scnn_320.json`: 90-110
empty-turntable frames (target 100), then one competition object every 5
degrees (72 frames/revolution), at
three exposure settings and 2-3 revolutions per exposure. The target is 500-800
frames. Every formal manifest row must reference existing `image_path` and
`depth_path` files and record ROI valid/total pixel counts, pose errors and
tolerances, before/after motion snapshots, RGB/depth hardware timestamps and
frame numbers, `sync_delta_ms`, registration mode, and
`source=formal_synchronized`. The validator recomputes the derived ROI, pose,
stationary, and synchronization gates from those capture records.

```powershell
python -m npu.validate_dataset --manifest manifest.jsonl
```

This rejects ROI depth validity below 70%, pose mismatch, non-stationary
captures, and legacy unsynchronized records before the session-level 70/15/15
split.

## Fast-SCNN 320x320

Training manifests are JSONL with `session_id`, `image_path`, and `label_path`.
Labels may be an image, NPY array, or pseudo-label NPZ containing `class_ids`.
Run preflight checks before each stage:

```powershell
python -m pip install -r npu/requirements-host.txt
python -m npu.train_fast_scnn --check
python -m npu.export_onnx --check
python -m npu.convert_rknn --check
```

The RKNN check requires the SDK-matched RKNN-Toolkit2 vendor wheel described in
`requirements-rknn.txt`; it is not replaced by a stub.

Real execution commands are:

```powershell
python -m npu.train_fast_scnn --train-manifest splits/train.jsonl --val-manifest splits/val.jsonl --output-dir artifacts/fast_scnn_320 --device cuda
python -m npu.export_onnx --checkpoint artifacts/fast_scnn_320/best.pt --output artifacts/fast_scnn_320/fast_scnn_320.onnx
python -m npu.convert_rknn --onnx artifacts/fast_scnn_320/fast_scnn_320.onnx --dataset rknn_calibration.txt --output artifacts/fast_scnn_320/fast_scnn_320.rknn
```

RKNN conversion is host-only. The quantization dataset text file must reference
real representative images; the script refuses to invent calibration data.
Acceptance thresholds in the config are foreground IoU >= 0.90 on the held-out
test sessions and ONNX/RKNN argmax prediction agreement >= 0.98.

Export real held-out labels and inference logits to NumPy arrays, then enforce
both thresholds offline (no board connection is performed by this command):

```powershell
python -m npu.verify_model_outputs --labels test_labels.npy --onnx-logits onnx_logits.npy --rknn-logits rknn_logits.npy
```
