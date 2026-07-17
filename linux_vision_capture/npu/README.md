# NPU dataset and model toolchain

This directory keeps NPU production orchestration independent of capture
session control. It does not download datasets, train during checks, create
placeholder models, or access an RK3588 board during host tests.

The seven currently readable board-side RGB/depth pairs came from an old,
unsynchronized path. They are explicitly excluded from formal training and may
only be used for pipeline smoke tests.

## Production ROI pipeline

`run_npu_pipeline` accepts exactly four captured RGB image paths. It resizes
them to 320x320 RGB24, invokes the board RKNN runtime once per frame, and only
returns `roi_source="npu_mask"` when all four masks pass runtime status, model
SHA-256, 102400-byte size, and 0/255 value checks.

```python
from npu.npu_pipeline import NpuPipelineError, run_npu_pipeline

try:
    result = run_npu_pipeline(
        rgb_paths,
        session_dir / "npu",
        mode="auto",  # auto, required, or off
        model_path=model_path,
        runtime_path=runtime_path,
    )
except NpuPipelineError as exc:
    processing = exc.processing
    raise

processing = result["processing"]
mask_paths = result["mask_paths"]
```

The mode controls segmentation availability, not whether geometry can be
reported as an equivalent measurement fallback:

- `auto`: if the `.rknn` model, board runtime, input frame, runtime attestation,
  or any mask validation is unavailable, `roi_source` is `null`, segmentation
  is unavailable, and measurement is
  `foreground_segmentation_unavailable`. Geometry remains only a
  `pointcloud_source`. A diagnostic merge may be retained as
  `intermediate/merged_turntable_geometry_debug.ply`, but
  `merged_turntable.ply` is not created or published. The session records
  `pointcloud_source=geometry_roi`, `foreground_available=false`,
  `final_result_available=false`, and an explicit `final_result_reason`; no
  length, width, height, flatness, or warpage value is published.
- `required`: the same NPU failure raises `NpuPipelineError` with explicit
  processing metadata. It does not silently continue as a measurable geometry
  ROI or create a diagnostic/final merged PLY.
- `off`: does not probe frames, model, or runtime. Segmentation and measurement
  are explicitly unavailable; geometry may still be used for non-measurement
  point-cloud output under the same diagnostic-only naming and session rules.

When all four masks are trusted, the formal merged output remains
`merged_turntable.ply`, and the session records `foreground_available=true`
and `final_result_available=true`.

Measurement becomes eligible only after all four NPU masks are valid. The
capture merge must then still pass the foreground-content quality gate and the
four-view registration quality gate. The merge compares both angle-sign
hypotheses, rejects a materially better opposite sign, rejects registration
graphs split into two frame groups, removes the calibrated `Y<=5 mm` platform
band, and aligns the axis to upright `+Y`. A valid model/runtime alone is not a
measurement success claim.

## Pseudo-labels

Input is an NPZ with registered arrays:

- `depth_mm`: `H x W`, positive finite depth in millimetres.
- `world_points_mm`: `H x W x 3`, world coordinates in millimetres.

Turntable calibration JSON contains `center_world_mm`,
`plane_normal_world`, and `radius_mm` (normally `122.0`). Pixels at radial
distance `<= 122 mm` and signed plane height `5..400 mm` are foreground.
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

Formal split manifests also carry a relative `session_contract_path`. Training
rejects absolute paths, paths that resolve outside the split manifest's dataset
root, and contract files not named exactly `session.json`. Each record is
checked against the contract at its own canonical path: the contract
`session_id` must match the record, and all records for one session must use the
same canonical contract.

This is a local integrity and consistency boundary, not cryptographic
attestation. A process or user that can modify both a manifest and its
`session.json` can still replace both with mutually consistent trusted claims.
The toolchain does not claim to prevent that attack and does not implement
signatures, hardware-backed identity, or remote attestation. Formal datasets
must therefore be protected with operating-system access controls and an
external trusted provenance/archive process when resistance to a local writer
is required.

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

`formal_collector.py` is the executable collector for this contract. It uses
the existing dashboard motion/status API, applies three explicit OpenNI
exposure values, writes one dense NPZ per frame with `depth_mm` and
`world_points_mm`, converts `turntable_roi.json` to a frozen
`npu_calibration.json`, generates pseudo-label NPZ files, and writes
`label_path` into every manifest row. The strict schedule gate verifies all 72
unique 5-degree positions in every revolution and rejects missing or duplicate
frames. The same gate is applied to injected schedules before any hardware is
moved, so API callers cannot bypass the formal distribution contract.

```powershell
python -m npu.formal_collector `
  --output-dir sessions_npu `
  --calibration turntable_roi.json `
  --exposure 100 200 300 `
  --revolutions 2 `
  --empty-frames 100 `
  --object-ready-file /tmp/rtpa_npu_object_ready
```

After the 100 empty-turntable frames finish, place the object and create the
marker with `touch /tmp/rtpa_npu_object_ready`. A stale marker is rejected at
startup and the consumed marker is removed, so object frames cannot silently
be captured from an empty platform.

The exposure values above are examples only. Use three values verified on the
installed Xtion under the final lighting. The collector fails closed when the
camera does not expose manual exposure control; it does not silently collapse
three groups into one auto-exposure stream.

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

RKNN-Toolkit2 的下载、Python 3.8 环境创建和 vendor wheel 安装可参考野火官方文档：
[RKNN Toolkit2 工具环境](https://doc.embedfire.com/linux/rk356x/Ai/zh/latest/lubancat_ai/env/toolkit2.html)。
本项目主机侧已使用 RKNN-Toolkit2 2.3.2 通过 `python -m npu.convert_rknn --check`
依赖预检；实际部署时仍应选择与板端 RKNN Runtime 匹配的版本。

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
