"""Production orchestration for four-frame RKNN foreground ROI inference."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
from typing import Any, Callable, Sequence

from PIL import Image


FRAME_COUNT = 4
INPUT_WIDTH = 320
INPUT_HEIGHT = 320
RGB_BYTE_COUNT = INPUT_WIDTH * INPUT_HEIGHT * 3
MASK_BYTE_COUNT = INPUT_WIDTH * INPUT_HEIGHT
NPU_MODES = frozenset({"auto", "required", "off"})

CommandRunner = Callable[..., Any]


class NpuPipelineError(RuntimeError):
    """Raised when required NPU processing cannot produce four valid masks."""

    def __init__(self, message: str, processing: dict[str, Any]) -> None:
        super().__init__(message)
        self.processing = processing


def _new_processing(
    mode: str,
    rgb_paths: Sequence[Path],
    model_path: Path | None,
    runtime_path: Path | None,
) -> dict[str, Any]:
    return {
        "roi_source": None,
        "pointcloud_source": "geometry_roi",
        "segmentation": {
            "available": False,
            "reason": "disabled" if mode == "off" else "not_attempted",
        },
        "measurement": {
            "available": False,
            "reason": "foreground_segmentation_unavailable",
        },
        "npu": {
            "mode": mode,
            "attempted": False,
            "success": False,
            "frames_total": FRAME_COUNT,
            "frames_succeeded": 0,
            "fallback_used": False,
            "fallback_reason": None,
            "error": None,
            "model_path": str(model_path) if model_path is not None else None,
            "model_sha256": None,
            "runtime_path": str(runtime_path) if runtime_path is not None else None,
            "frames": [
                {
                    "frame_index": index,
                    "rgb_path": str(rgb_path),
                    "status": "disabled" if mode == "off" else "not_attempted",
                    "error": None,
                }
                for index, rgb_path in enumerate(rgb_paths)
            ],
        },
    }


def _geometry_result(processing: dict[str, Any], reason: str) -> dict[str, Any]:
    processing["roi_source"] = None
    processing["pointcloud_source"] = "geometry_roi"
    processing["segmentation"] = {
        "available": False,
        "reason": reason,
    }
    processing["measurement"] = {
        "available": False,
        "reason": "foreground_segmentation_unavailable",
    }
    return {
        "roi_source": None,
        "pointcloud_source": "geometry_roi",
        "foreground_available": False,
        "mask_paths": [],
        "processing": processing,
    }


def _fail(
    mode: str,
    processing: dict[str, Any],
    reason: str,
) -> dict[str, Any]:
    npu = processing["npu"]
    npu["success"] = False
    npu["error"] = reason
    if mode == "auto":
        npu["fallback_used"] = True
        npu["fallback_reason"] = reason
        return _geometry_result(processing, reason)

    processing["roi_source"] = None
    processing["segmentation"] = {"available": False, "reason": reason}
    processing["measurement"] = {
        "available": False,
        "reason": "foreground_segmentation_unavailable",
    }
    npu["fallback_used"] = False
    npu["fallback_reason"] = None
    raise NpuPipelineError(reason, processing)


def _required_artifact(path: Path | None, label: str) -> str | None:
    if path is None:
        return f"{label} unavailable: path is not configured"
    if not path.is_file():
        return f"{label} unavailable: {path}"
    return None


def _prepare_rgb24(source: Path, destination: Path) -> None:
    with Image.open(source) as image:
        resized = image.convert("RGB").resize(
            (INPUT_WIDTH, INPUT_HEIGHT),
            resample=Image.Resampling.BILINEAR,
        )
        payload = resized.tobytes()
    if len(payload) != RGB_BYTE_COUNT:
        raise RuntimeError(f"preprocessed RGB24 must contain {RGB_BYTE_COUNT} bytes")
    destination.write_bytes(payload)


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _runtime_status(completed: Any) -> dict[str, Any]:
    stdout = getattr(completed, "stdout", "")
    if isinstance(stdout, bytes):
        stdout = stdout.decode("utf-8", errors="replace")
    lines = [line.strip() for line in str(stdout).splitlines() if line.strip()]
    if not lines:
        raise RuntimeError("NPU runtime returned no JSON status")
    try:
        status = json.loads(lines[-1])
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"NPU runtime returned invalid JSON status: {exc}") from exc
    if not isinstance(status, dict):
        raise RuntimeError("NPU runtime JSON status must be an object")
    return status


def _run_frame(
    *,
    frame_index: int,
    source_path: Path,
    output_dir: Path,
    model_path: Path,
    expected_model_sha256: str,
    runtime_path: Path,
    command_runner: CommandRunner,
) -> tuple[Path, dict[str, Any]]:
    rgb_path = output_dir / f"npu_frame_{frame_index:02d}.rgb"
    probability_path = output_dir / f"npu_probability_{frame_index:02d}.f32"
    mask_path = output_dir / f"npu_mask_{frame_index:02d}.u8"
    for stale_path in (rgb_path, probability_path, mask_path):
        stale_path.unlink(missing_ok=True)

    _prepare_rgb24(source_path, rgb_path)
    command = [
        str(runtime_path),
        "--model",
        str(model_path),
        "--rgb",
        str(rgb_path),
        "--prob-out",
        str(probability_path),
        "--mask-out",
        str(mask_path),
        "--preprocess",
        "cpu",
    ]
    completed = command_runner(
        command,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    status = _runtime_status(completed)
    returncode = int(getattr(completed, "returncode", -1))
    if returncode != 0 or status.get("status") != "ok":
        detail = status.get("error")
        if not detail:
            detail = f"runtime exited with status {returncode}"
        raise RuntimeError(str(detail))
    if status.get("fallback_used") is not False:
        raise RuntimeError("NPU runtime did not attest fallback_used=false")
    if status.get("model_sha256") != expected_model_sha256:
        raise RuntimeError("NPU runtime model_sha256 does not match the requested model")

    reported_mask = status.get("mask_output")
    if not isinstance(reported_mask, str) or Path(reported_mask).resolve() != mask_path.resolve():
        raise RuntimeError("NPU runtime mask_output does not match the requested path")
    _validate_mask(mask_path)
    return mask_path, status


def _validate_mask(mask_path: Path) -> None:
    try:
        payload = mask_path.read_bytes()
    except OSError as exc:
        raise RuntimeError(f"cannot read NPU mask {mask_path}: {exc}") from exc
    if len(payload) != MASK_BYTE_COUNT:
        raise RuntimeError(
            f"NPU mask must be 320x320 and exactly {MASK_BYTE_COUNT} bytes; got {len(payload)}"
        )
    invalid_values = set(payload).difference((0, 255))
    if invalid_values:
        raise RuntimeError("NPU mask values must be restricted to 0/255")


def _discard_masks(mask_paths: Sequence[Path]) -> None:
    for mask_path in mask_paths:
        try:
            mask_path.unlink(missing_ok=True)
        except OSError:
            pass


def _output_mask_paths(output_dir: Path) -> list[Path]:
    return [output_dir / f"npu_mask_{index:02d}.u8" for index in range(FRAME_COUNT)]


def run_npu_pipeline(
    rgb_paths: Sequence[str | Path],
    output_dir: str | Path,
    *,
    mode: str = "auto",
    model_path: str | Path | None = None,
    runtime_path: str | Path | None = None,
    command_runner: CommandRunner | None = None,
) -> dict[str, Any]:
    """Run four RKNN frames and return an NPU segmentation capability result.

    ``auto`` keeps geometry available only as a point-cloud source when NPU
    segmentation is unavailable; it never promotes geometry to a measurable
    foreground ROI. ``required`` raises :class:`NpuPipelineError` carrying
    failure metadata. ``off`` does not probe NPU artifacts or frames.
    """

    if mode not in NPU_MODES:
        raise ValueError("mode must be one of: auto, required, off")
    frames = [Path(path) for path in rgb_paths]
    if len(frames) != FRAME_COUNT:
        raise ValueError(f"NPU pipeline requires exactly {FRAME_COUNT} RGB frames")

    model = Path(model_path) if model_path is not None else None
    runtime = Path(runtime_path) if runtime_path is not None else None
    processing = _new_processing(mode, frames, model, runtime)
    if mode == "off":
        return _geometry_result(processing, "disabled")

    for artifact_path, label in ((model, "model"), (runtime, "runtime")):
        reason = _required_artifact(artifact_path, label)
        if reason is not None:
            return _fail(mode, processing, reason)
    for index, frame_path in enumerate(frames):
        if not frame_path.is_file():
            reason = f"RGB frame {index} unavailable: {frame_path}"
            processing["npu"]["frames"][index]["error"] = reason
            return _fail(mode, processing, reason)

    assert model is not None
    assert runtime is not None
    try:
        model_sha256 = _sha256_file(model)
    except OSError as exc:
        return _fail(mode, processing, f"cannot hash NPU model: {exc}")
    runner = command_runner or subprocess.run
    output = Path(output_dir)
    npu = processing["npu"]
    npu["model_sha256"] = model_sha256
    npu["attempted"] = True
    mask_paths: list[Path] = []
    try:
        output.mkdir(parents=True, exist_ok=True)
        _discard_masks(_output_mask_paths(output))
    except OSError as exc:
        return _fail(mode, processing, f"cannot create NPU output directory: {exc}")

    for index, frame_path in enumerate(frames):
        frame_metadata = npu["frames"][index]
        frame_metadata["status"] = "running"
        try:
            mask_path, runtime_status = _run_frame(
                frame_index=index,
                source_path=frame_path,
                output_dir=output,
                model_path=model,
                expected_model_sha256=model_sha256,
                runtime_path=runtime,
                command_runner=runner,
            )
        except Exception as exc:
            reason = f"frame {index} NPU processing failed: {exc}"
            frame_metadata["status"] = "error"
            frame_metadata["error"] = str(exc)
            _discard_masks(_output_mask_paths(output))
            return _fail(mode, processing, reason)

        mask_paths.append(mask_path)
        npu["frames_succeeded"] += 1
        frame_metadata.update(
            {
                "status": "ok",
                "mask_path": str(mask_path),
                "runtime": runtime_status,
            }
        )

    npu["success"] = True
    processing["roi_source"] = "npu_mask"
    processing["pointcloud_source"] = "npu_mask"
    processing["segmentation"] = {"available": True, "reason": ""}
    processing["measurement"] = {
        "available": None,
        "reason": "pending_measurement_quality_gates",
    }
    return {
        "roi_source": "npu_mask",
        "pointcloud_source": "npu_mask",
        "foreground_available": True,
        "mask_paths": [str(path) for path in mask_paths],
        "processing": processing,
    }


__all__ = ["NpuPipelineError", "run_npu_pipeline"]
