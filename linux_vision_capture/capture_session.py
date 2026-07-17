#!/usr/bin/env python3
"""Four-angle Xtion capture session orchestration."""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict

import numpy as np
from PIL import Image

from turntable_calibration import (
    TurntableROI,
    evaluate_pose_tolerance,
    load_turntable_roi,
    validate_pose_tolerance,
)
from npu.npu_pipeline import run_npu_pipeline

SCAN_ANGLES = (0.0, 90.0, 180.0, 270.0)
HEIGHT_LIMIT_MM = (0.0, 399.0)
TURNTABLE_RELATIVE_LIMIT_DEG = (-90.0, 90.0)
DEFAULT_LINKAGE_CAPTURE_TIMEOUT_S = 120.0
DEFAULT_LINKAGE_COMPLETION_TIMEOUT_S = 10.0
LINKAGE_COMPLETION_POLL_S = 0.05
MEASUREMENT_SCHEMA_VERSION = 1
SESSION_SCHEMA_VERSION = 1
MEASUREMENT_COORDINATE_FRAME = "turntable_upright_xyz_mm"
MEASUREMENT_AXIS_MAPPING = {"length": "X", "width": "Z", "height": "Y"}
TURNTABLE_REGISTRATION_TOLERANCE_DEG = 0.3
CAPTURE_OPEN_RETRY_LIMIT = 3
CAPTURE_OPEN_RETRY_DELAY_S = 2.0
CAPTURE_OPEN_RETRY_MARKERS = (
    "failed to send a usb control request",
    "could not open",
    "no devices found",
    "deviceopen",
)
FINAL_MERGED_PLY_NAME = "merged_turntable.ply"
DEBUG_GEOMETRY_PLY_RELATIVE = Path("intermediate") / "merged_turntable_geometry_debug.ply"


class MeasurementContractError(RuntimeError):
    def __init__(self, reason: str, message: str) -> None:
        super().__init__(message)
        self.reason = reason

RTPA_LINKAGE_TASK_NONE = 0
RTPA_LINKAGE_TASK_SCAN4 = 1
RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE = 6
RTPA_LINKAGE_STATE_NEXT_STEP = 7
RTPA_LINKAGE_STATE_DONE = 8
RTPA_LINKAGE_STATE_FAULT = 9
RTPA_LINKAGE_STATE_ABORTED = 10

CaptureFunc = Callable[..., Dict[str, Any]]
MergeFunc = Callable[[Path, Path], Dict[str, Any]]


def _mdeg_to_deg(value: Any) -> float:
    if isinstance(value, bool):
        raise RuntimeError(f"invalid millidegree angle: {value!r}")
    try:
        angle = float(value) / 1000.0
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"invalid millidegree angle: {value!r}") from exc
    if not math.isfinite(angle):
        raise RuntimeError(f"invalid millidegree angle: {value!r}")
    return round(angle, 3)


def _ring_angle_deg(value: Any) -> float:
    try:
        angle = float(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"invalid RT linkage angle: {value!r}") from exc
    if not math.isfinite(angle):
        raise RuntimeError(f"invalid RT linkage angle: {value!r}")
    normalized = angle % 360.0
    if math.isclose(normalized, 360.0, abs_tol=1e-9):
        return 0.0
    return normalized


def _unwrap_angle_near(value: Any, reference: float) -> float:
    ring = _ring_angle_deg(value)
    return ring + 360.0 * round((float(reference) - ring) / 360.0)


def _circular_error_deg(value: float, reference: float) -> float:
    return (float(value) - float(reference) + 180.0) % 360.0 - 180.0


def _cli_float(value: Any) -> str:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"non-finite CLI value: {value!r}")
    return f"{number:.6f}".rstrip("0").rstrip(".") or "0"


def _strict_int(mapping: dict[str, Any], key: str, context: str) -> int:
    if key not in mapping:
        raise RuntimeError(f"RT linkage {context} missing {key}")
    value = mapping[key]
    if isinstance(value, bool):
        raise RuntimeError(f"RT linkage {context} invalid {key}: {value!r}")
    try:
        parsed = int(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"RT linkage {context} invalid {key}: {value!r}") from exc
    if isinstance(value, float) and not value.is_integer():
        raise RuntimeError(f"RT linkage {context} invalid {key}: {value!r}")
    return parsed


def _format_linkage_failure(token: Any, default: str) -> str:
    if not isinstance(token, dict):
        return default
    message = str(token.get("error") or default)
    linkage = token.get("linkage")
    if not isinstance(linkage, dict):
        return message
    ready_seq = int(linkage.get("capture_ready_seq", token.get("capture_ready_seq", 0)) or 0)
    done_seq = int(linkage.get("capture_done_seq", token.get("capture_done_seq", 0)) or 0)
    task_state = linkage.get("task_state", token.get("task_state", ""))
    capture_index = int(linkage.get("capture_index", token.get("capture_index", 0)) or 0)
    if "angle_deg" in token:
        angle_deg = float(token.get("angle_deg") or 0.0)
    else:
        try:
            angle_deg = _mdeg_to_deg(linkage.get("target_turntable_mdeg"))
        except RuntimeError:
            angle_deg = "invalid"
    return (
        f"{message}: ready_seq={ready_seq} done_seq={done_seq}"
        f" task_state={task_state} capture_index={capture_index} angle_deg={angle_deg}"
    )


def _is_transient_capture_open_error(detail: str) -> bool:
    normalized = detail.lower()
    return any(marker in normalized for marker in CAPTURE_OPEN_RETRY_MARKERS)


def timestamp_id() -> str:
    return time.strftime("%Y%m%d_%H%M%S")


def calibration_snapshot(calibration: TurntableROI) -> dict[str, Any]:
    """Serialize the validated calibration used for every step of a session."""
    return {
        "schema": "turntable_roi",
        "version": int(calibration.version),
        "units": "mm",
        "axis": {
            "point_mm": list(calibration.axis.point_mm),
            "direction": list(calibration.axis.direction),
            "angle_sign": int(calibration.axis.angle_sign),
        },
        "pose": {
            "height_mm": calibration.pose.height_mm,
            "pan_deg": calibration.pose.pan_deg,
            "tilt_deg": calibration.pose.tilt_deg,
        },
        "roi": {
            "diameter_mm": calibration.roi.diameter_mm,
            "radius_mm": calibration.roi.radius_mm,
            "edge_margin_mm": calibration.roi.edge_margin_mm,
            "min_height_mm": calibration.roi.min_height_mm,
            "max_height_mm": calibration.roi.max_height_mm,
        },
        "pose_tolerance": {
            "height_mm": calibration.pose_tolerance.height_mm,
            "pan_deg": calibration.pose_tolerance.pan_deg,
            "tilt_deg": calibration.pose_tolerance.tilt_deg,
        },
    }


def _bilinear_resample(image_module: Any = Image) -> Any:
    """Support both Pillow < 9.1 and the current Resampling enum."""
    return getattr(image_module, "Resampling", image_module).BILINEAR


def evaluate_visual_rotation(rgb_paths: list[Path]) -> dict[str, Any]:
    """Use textured turntable content to reject four physically identical views."""
    if len(rgb_paths) != len(SCAN_ANGLES):
        raise ValueError("visual rotation validation requires four RGB paths")
    normalized: list[np.ndarray] = []
    texture_values: list[float] = []
    try:
        for path in rgb_paths:
            with Image.open(path) as image:
                gray = np.asarray(image.convert("L"), dtype=np.float64)
            height, width = gray.shape
            crop = gray[height // 2 :, width // 5 : width * 4 // 5]
            resized = np.asarray(
                Image.fromarray(crop.astype(np.uint8), mode="L").resize(
                    (160, 120),
                    resample=_bilinear_resample(),
                ),
                dtype=np.float64,
            )
            deviation = float(np.std(resized))
            texture_values.append(deviation)
            normalized.append((resized - float(np.mean(resized))) / max(deviation, 1e-9))
    except (OSError, ValueError) as exc:
        return {
            "available": False,
            "changed": None,
            "reason": "rgb_unavailable",
            "error": str(exc),
        }

    minimum_texture = min(texture_values)
    if minimum_texture < 8.0:
        return {
            "available": False,
            "changed": None,
            "reason": "insufficient_visual_texture",
            "texture_std_min": round(minimum_texture, 3),
        }
    reference = normalized[0]
    correlations = [float(np.mean(reference * candidate)) for candidate in normalized[1:]]
    minimum_correlation = min(correlations)
    if minimum_correlation >= 0.975:
        return {
            "available": True,
            "changed": False,
            "reason": "views_are_nearly_identical",
            "correlations_to_zero": [round(value, 6) for value in correlations],
            "texture_std_min": round(minimum_texture, 3),
        }
    return {
        "available": True,
        "changed": True,
        "reason": "view_change_detected",
        "correlations_to_zero": [round(value, 6) for value in correlations],
        "texture_std_min": round(minimum_texture, 3),
    }


class FourAngleCaptureService:
    def __init__(
        self,
        *,
        xtion_dir: Path,
        motion_backend: Any,
        capture_func: CaptureFunc | None = None,
        merge_func: MergeFunc | None = None,
        sleep_func: Callable[[float], None] = time.sleep,
        turntable_settle_s: float = 1.0,
        linkage_capture_timeout_s: float = DEFAULT_LINKAGE_CAPTURE_TIMEOUT_S,
        linkage_completion_timeout_s: float = DEFAULT_LINKAGE_COMPLETION_TIMEOUT_S,
        calibration_path: Path | None = None,
        sample_type: str = "object",
        npu_mode: str | None = None,
        npu_model_path: Path | None = None,
        npu_runtime_path: Path | None = None,
        allow_geometry_measurement: bool = False,
    ) -> None:
        self.xtion_dir = Path(xtion_dir)
        self.sessions_dir = self.xtion_dir / "sessions"
        self.motion_backend = motion_backend
        self._production_capture = capture_func is None
        self._production_merge = merge_func is None
        self.capture_func = capture_func or self._capture_current_pose
        self.merge_func = merge_func or self._merge_session
        self.calibration_path = Path(calibration_path) if calibration_path is not None else self.xtion_dir / "turntable_roi.json"
        self.require_calibration = calibration_path is not None or self._production_capture or self._production_merge
        if sample_type not in {"object", "empty_turntable"}:
            raise ValueError("sample_type must be 'object' or 'empty_turntable'")
        self.sample_type = sample_type
        self.npu_mode = npu_mode or os.environ.get("RTPA_NPU_MODE", "auto")
        self.npu_model_path = Path(npu_model_path) if npu_model_path is not None else self.xtion_dir / "npu" / "models" / "fast_scnn_320.rknn"
        self.npu_runtime_path = Path(npu_runtime_path) if npu_runtime_path is not None else self.xtion_dir / "npu" / "bin" / "rknn_fast_scnn"
        self.allow_geometry_measurement = bool(allow_geometry_measurement)
        self._active_calibration: TurntableROI | None = None
        self.sleep_func = sleep_func
        self.turntable_settle_s = float(turntable_settle_s)
        self.linkage_capture_timeout_s = float(linkage_capture_timeout_s)
        self.linkage_completion_timeout_s = float(linkage_completion_timeout_s)
        if self.linkage_capture_timeout_s <= 0.0:
            raise ValueError("linkage_capture_timeout_s must be positive")
        if self.linkage_completion_timeout_s <= 0.0:
            raise ValueError("linkage_completion_timeout_s must be positive")
        self._lock = threading.RLock()
        self._busy = False
        self._state: dict[str, Any] = {
            "busy": False,
            "state": "idle",
            "step": "",
            "angle_deg": None,
            "session_dir": "",
            "error": "",
            "updated_at": "",
        }
        self.current_session_dir: Path | None = None

    def status(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    def _set_state(self, **updates: Any) -> None:
        self._state.update(updates)
        self._state["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")

    def _new_session_dir(self) -> Path:
        base = self.sessions_dir / timestamp_id()
        candidate = base
        suffix = 1
        while candidate.exists():
            candidate = self.sessions_dir / f"{base.name}_{suffix:02d}"
            suffix += 1
        candidate.mkdir(parents=True, exist_ok=False)
        return candidate

    def _empty_session(self, session_dir: Path) -> dict[str, Any]:
        return {
            "schema_version": SESSION_SCHEMA_VERSION,
            "session_id": session_dir.name,
            "started_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "motion_mode": "legacy-linux",
            "sample_type": self.sample_type,
            "turntable_roi_path": str(self.calibration_path),
            "scan_angles_deg": list(SCAN_ANGLES),
            "motion_limits": {
                "height_mm": list(HEIGHT_LIMIT_MM),
                "turntable_relative_deg": list(TURNTABLE_RELATIVE_LIMIT_DEG),
                "turntable_scan_angles_deg": list(SCAN_ANGLES),
            },
            "captures": [],
            "merged_ply": "",
            "debug_ply": "",
            "pointcloud_source": "",
            "foreground_available": False,
            "final_result_available": False,
            "final_result_reason": "merge_not_completed",
            "result_state": "pending",
            "merge": {},
            "npu": {
                "enabled": False,
                "reserved_for": "RKNN foreground segmentation/status recognition",
                "preprocess_backend": "opencv",
            },
        }

    def _write_session(self, session_dir: Path, session: dict[str, Any]) -> None:
        self._atomic_write_text(
            session_dir / "session.json",
            json.dumps(session, ensure_ascii=False, indent=2),
        )
        rows = [self._manifest_record(session, capture, index) for index, capture in enumerate(session.get("captures", []))]
        self._atomic_write_text(
            session_dir / "manifest.jsonl",
            "".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows),
        )

    @staticmethod
    def _atomic_write_text(path: Path, payload: str) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(f".{path.name}.tmp")
        try:
            with temporary.open("w", encoding="utf-8") as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(path)
            if os.name != "nt":
                directory_fd = os.open(path.parent, os.O_RDONLY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
        except Exception:
            temporary.unlink(missing_ok=True)
            raise

    def _read_session(self, session_dir: Path) -> dict[str, Any]:
        return json.loads((session_dir / "session.json").read_text(encoding="utf-8"))

    def _snapshot(self) -> dict[str, Any]:
        try:
            snapshot = self.motion_backend.snapshot()
            if isinstance(snapshot, dict):
                return snapshot
        except Exception as exc:
            return {"error": str(exc)}
        return {}

    def _load_calibration(self) -> TurntableROI:
        calibration = load_turntable_roi(self.calibration_path)
        self._active_calibration = calibration
        return calibration

    @staticmethod
    def _motion_is_stationary(snapshot: dict[str, Any]) -> bool:
        motion = snapshot.get("motion")
        if not isinstance(motion, dict) or not motion:
            return False
        states = [state for state in motion.values() if isinstance(state, dict)]
        return bool(states) and all(
            state.get("moving") is False and state.get("fault") is False
            for state in states
        )

    @staticmethod
    def _pose_values(snapshot: dict[str, Any]) -> tuple[float, float, float]:
        motion = snapshot.get("motion")
        if not isinstance(motion, dict):
            raise RuntimeError("capture pose snapshot missing motion")
        try:
            height = float(motion["height"]["actual"])
            pan = float(motion["pan"]["actual"])
            tilt = float(motion["tilt"]["actual"])
        except (KeyError, TypeError, ValueError) as exc:
            raise RuntimeError("capture pose snapshot missing height/pan/tilt actual values") from exc
        if not all(math.isfinite(value) for value in (height, pan, tilt)):
            raise RuntimeError("capture pose snapshot contains non-finite values")
        return height, pan, tilt

    def _validate_capture_snapshot(self, snapshot: dict[str, Any], calibration: TurntableROI) -> None:
        if not self._motion_is_stationary(snapshot):
            raise RuntimeError("capture pose is not stationary or has a motion fault")
        height, pan, tilt = self._pose_values(snapshot)
        validate_pose_tolerance(
            calibration,
            height_mm=height,
            pan_deg=pan,
            tilt_deg=tilt,
        )

    def _prepare_calibrated_pose(self, calibration: TurntableROI) -> None:
        prepare = getattr(self.motion_backend, "prepare_capture_pose", None)
        if not callable(prepare):
            if self._rt_linkage_supported():
                raise RuntimeError("RT linkage backend cannot prepare the calibrated capture pose")
            return
        self._set_state(step="prepare-capture-pose", angle_deg=None)
        result = prepare(
            height_mm=calibration.pose.height_mm,
            pan_deg=calibration.pose.pan_deg,
            tilt_deg=calibration.pose.tilt_deg,
            height_tolerance_mm=calibration.pose_tolerance.height_mm,
            pan_tolerance_deg=calibration.pose_tolerance.pan_deg,
            tilt_tolerance_deg=calibration.pose_tolerance.tilt_deg,
        )
        if not isinstance(result, dict) or result.get("ok") is False:
            detail = result.get("error", "capture pose preparation failed") if isinstance(result, dict) else result
            raise RuntimeError(str(detail))
        self._validate_capture_snapshot(self._snapshot(), calibration)

    def _capture_evidence(
        self,
        *,
        before: dict[str, Any],
        after: dict[str, Any],
    ) -> dict[str, Any]:
        stationary = self._motion_is_stationary(before) and self._motion_is_stationary(after)
        evidence: dict[str, Any] = {
            "stationary": stationary,
            "motion_before": before,
            "motion_after": after,
            "pose_matched": False,
        }
        calibration = self._active_calibration
        if calibration is None:
            return evidence
        height, pan, tilt = self._pose_values(after)
        result = evaluate_pose_tolerance(
            calibration,
            height_mm=height,
            pan_deg=pan,
            tilt_deg=tilt,
        )
        evidence.update(
            {
                "pose_matched": result.within_tolerance,
                "pose_error": {
                    "height_mm": result.height_error_mm,
                    "pan_deg": result.pan_error_deg,
                    "tilt_deg": result.tilt_error_deg,
                },
                "pose_tolerance": {
                    "height_mm": calibration.pose_tolerance.height_mm,
                    "pan_deg": calibration.pose_tolerance.pan_deg,
                    "tilt_deg": calibration.pose_tolerance.tilt_deg,
                },
            }
        )
        return evidence

    def _manifest_record(
        self,
        session: dict[str, Any],
        capture: dict[str, Any],
        index: int,
    ) -> dict[str, Any]:
        stats = capture.get("stats") if isinstance(capture.get("stats"), dict) else {}
        record = dict(stats)
        record.update({
            "session_id": session.get("session_id", ""),
            "capture_index": capture.get("capture_index", index),
            "angle_deg": capture.get("angle_deg"),
            "commanded_angle_deg": capture.get("commanded_angle_deg", capture.get("angle_deg")),
            "actual_angle_deg": capture.get("actual_angle_deg"),
            "registration_angle_deg": capture.get("registration_angle_deg"),
            "sample_type": session.get("sample_type", self.sample_type),
            "image_path": capture.get("rgb_path", ""),
            "depth_path": capture.get("depth_raw_path", capture.get("depth_path", "")),
            "depth_preview_path": capture.get("depth_path", ""),
            "ply_path": capture.get("ply_path", ""),
            "captured_at": capture.get("captured_at", ""),
            "stationary": capture.get("stationary", False),
            "motion_before": capture.get("motion_before", {}),
            "motion_after": capture.get("motion_after", capture.get("motion", {})),
            "pose_matched": capture.get("pose_matched", False),
            "pose_error": capture.get("pose_error", {}),
            "pose_tolerance": capture.get("pose_tolerance", {}),
        })
        return record

    @staticmethod
    def _capture_actual_turntable_deg(capture: dict[str, Any], commanded_angle: float) -> float:
        candidates: list[Any] = [capture.get("actual_angle_deg")]
        linkage_token = capture.get("linkage")
        if isinstance(linkage_token, dict):
            pose = linkage_token.get("pose")
            if isinstance(pose, dict):
                candidates.append(pose.get("turntable_deg"))
            linkage = linkage_token.get("linkage")
            if isinstance(linkage, dict) and "actual_turntable_mdeg" in linkage:
                try:
                    candidates.append(_mdeg_to_deg(linkage.get("actual_turntable_mdeg")))
                except RuntimeError:
                    pass
        snapshot = capture.get("motion_after", capture.get("motion"))
        if isinstance(snapshot, dict):
            motion = snapshot.get("motion")
            if isinstance(motion, dict):
                turntable = motion.get("turntable")
                if isinstance(turntable, dict):
                    candidates.append(turntable.get("actual"))
        for candidate in candidates:
            if candidate is None or isinstance(candidate, bool):
                continue
            try:
                actual = float(candidate)
            except (TypeError, ValueError):
                continue
            if math.isfinite(actual):
                return _unwrap_angle_near(actual, commanded_angle)
        raise ValueError(f"capture at {commanded_angle:g}deg is missing actual turntable feedback")

    @classmethod
    def _record_capture_registration(
        cls,
        capture: dict[str, Any],
        *,
        zero_actual_deg: float | None,
    ) -> float:
        try:
            commanded = _ring_angle_deg(capture.get("commanded_angle_deg", capture["angle_deg"]))
        except KeyError as exc:
            raise ValueError("capture is missing commanded angle") from exc
        actual = cls._capture_actual_turntable_deg(capture, commanded)
        baseline = actual if zero_actual_deg is None else float(zero_actual_deg)
        registration = actual - baseline
        expected_registration = commanded - float(SCAN_ANGLES[0])
        command_error = _circular_error_deg(actual, commanded)
        registration_error = _circular_error_deg(registration, expected_registration)
        if abs(command_error) > TURNTABLE_REGISTRATION_TOLERANCE_DEG + 1e-9:
            raise ValueError(
                "capture registration angle error exceeds tolerance: "
                f"commanded={commanded:.3f}deg actual={actual:.3f}deg "
                f"registration={registration:.3f}deg command_error={command_error:.3f}deg "
                f"tolerance={TURNTABLE_REGISTRATION_TOLERANCE_DEG:.3f}deg"
            )
        capture["angle_deg"] = commanded
        capture["commanded_angle_deg"] = commanded
        capture["actual_angle_deg"] = round(actual, 3)
        capture["registration_angle_deg"] = round(registration, 3)
        capture["command_error_deg"] = round(command_error, 3)
        capture["registration_error_deg"] = round(registration_error, 3)
        capture["registration_source"] = "recorded-hardware-feedback"
        return baseline

    @classmethod
    def _prepare_registration_metadata(cls, captures: list[dict[str, Any]]) -> None:
        baseline: float | None = None
        for capture in captures:
            baseline = cls._record_capture_registration(capture, zero_actual_deg=baseline)

    def _validate_merge_session(self, session_dir: Path) -> tuple[dict[str, Any], TurntableROI]:
        try:
            session = self._read_session(session_dir)
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(f"cannot read production capture session: {exc}") from exc
        snapshot = session.get("calibration_snapshot")
        if not isinstance(snapshot, dict):
            raise ValueError("production merge requires a session calibration snapshot")
        try:
            calibration = load_turntable_roi(snapshot)
        except ValueError as exc:
            raise ValueError(f"session calibration snapshot is invalid: {exc}") from exc
        captures = session.get("captures")
        if not isinstance(captures, list) or len(captures) != len(SCAN_ANGLES):
            raise ValueError("production merge requires exactly four recorded captures")
        angles = []
        for index, capture in enumerate(captures):
            if not isinstance(capture, dict):
                raise ValueError(f"capture {index} record must be an object")
            try:
                angle = _ring_angle_deg(capture["angle_deg"])
            except KeyError as exc:
                raise ValueError(f"capture {index} is missing angle_deg") from exc
            angles.append(angle)
            expected_ply = session_dir / f"capture_{int(round(angle)):03d}.ply"
            recorded_ply = Path(capture.get("ply_path", expected_ply))
            if recorded_ply != expected_ply or not expected_ply.is_file():
                raise ValueError(f"capture {index} PLY does not exist at expected path: {expected_ply}")
            snapshot = capture.get("motion_after", capture.get("motion"))
            if not isinstance(snapshot, dict):
                raise ValueError(f"capture {index} is missing recorded pose evidence")
            self._validate_capture_snapshot(snapshot, calibration)
        if angles != list(SCAN_ANGLES):
            raise ValueError(f"production merge capture angles must be {list(SCAN_ANGLES)}")
        self._prepare_registration_metadata(captures)
        return session, calibration

    @staticmethod
    def _session_roi_arguments(session: dict[str, Any]) -> list[str]:
        try:
            calibration = load_turntable_roi(session["calibration_snapshot"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("session calibration snapshot is invalid") from exc
        return [
            "--axis-point-mm=" + ",".join(
                _cli_float(value) for value in calibration.axis.point_mm
            ),
            "--axis-direction=" + ",".join(
                _cli_float(value) for value in calibration.axis.direction
            ),
            "--angle-sign",
            str(int(calibration.axis.angle_sign)),
            "--radius-mm",
            _cli_float(calibration.roi.radius_mm),
            "--margin-mm",
            _cli_float(calibration.roi.edge_margin_mm),
            "--min-height-mm",
            _cli_float(calibration.roi.min_height_mm),
            "--max-height-mm",
            _cli_float(calibration.roi.max_height_mm),
        ]

    def _software_zero_turntable(self) -> dict[str, Any]:
        targets = getattr(self.motion_backend, "targets", None)
        if targets is not None and hasattr(targets, "turntable_deg"):
            targets.turntable_deg = 0.0
            return {"ok": True, "results": {"turntable": {"ok": True, "mode": "software-zero"}}}
        home_axes = getattr(self.motion_backend, "home_axes", None)
        if callable(home_axes):
            return home_axes(("turntable",))
        return {"ok": True, "results": {"turntable": {"ok": True, "mode": "software-zero"}}}

    def _move_turntable_90(self) -> dict[str, Any]:
        move_turntable_relative = getattr(self.motion_backend, "move_turntable_relative", None)
        if not callable(move_turntable_relative):
            raise RuntimeError("turntable relative move backend unavailable")
        result = move_turntable_relative(90.0)
        if isinstance(result, dict) and result.get("ok") is False:
            raise RuntimeError("; ".join(str(x) for x in result.get("errors", []) or [result.get("error", "turntable move failed")]))
        return result if isinstance(result, dict) else {"ok": True}

    def _wait_turntable_stopped(self, timeout_s: float = 20.0, poll_s: float = 0.2) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            snapshot = self._snapshot()
            motion = snapshot.get("motion", {}) if isinstance(snapshot, dict) else {}
            turntable = motion.get("turntable", {}) if isinstance(motion, dict) else {}
            if not bool(turntable.get("moving", False)):
                return
            self.sleep_func(poll_s)
        raise TimeoutError("turntable did not stop before capture timeout")

    def _capture_current_pose(
        self,
        *,
        angle_deg: float,
        rgb_path: Path,
        depth_path: Path,
        depth_raw_path: Path,
        ply_path: Path,
    ) -> dict[str, Any]:
        script = self.xtion_dir / "xtion_pointcloud_capture.py"
        if not script.exists():
            script = Path(__file__).resolve().with_name("xtion_pointcloud_capture.py")
        command = [
            "python3",
            str(script),
            "--rgb",
            str(rgb_path),
            "--depth",
            str(depth_path),
            "--depth-raw",
            str(depth_raw_path),
            "--ply",
            str(ply_path),
            "--json",
        ]
        outputs = (rgb_path, depth_path, depth_raw_path, ply_path)
        completed = None
        for attempt in range(1, CAPTURE_OPEN_RETRY_LIMIT + 1):
            for output in outputs:
                try:
                    output.unlink(missing_ok=True)
                except OSError as exc:
                    raise RuntimeError(f"cannot remove stale capture output {output}: {exc}") from exc

            timed_out = False
            try:
                completed = subprocess.run(
                    command,
                    cwd=str(self.xtion_dir),
                    check=False,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    timeout=30.0,
                )
            except subprocess.TimeoutExpired as exc:
                completed = None
                timed_out = True
                detail = f"Xtion capture subprocess timed out after {exc.timeout:g}s"
            else:
                stderr = str(completed.stderr or "").strip()
                stdout = str(completed.stdout or "").strip()
                detail = "\n".join(part for part in (stderr, stdout) if part)
                if completed.returncode == 0:
                    break

            retryable = timed_out or _is_transient_capture_open_error(detail)
            if attempt >= CAPTURE_OPEN_RETRY_LIMIT or not retryable:
                result = "timeout" if timed_out else str(completed.returncode)
                raise RuntimeError(detail or f"Xtion capture subprocess failed: {result}")
            self.sleep_func(CAPTURE_OPEN_RETRY_DELAY_S * attempt)

        if completed is None:
            raise RuntimeError("Xtion capture subprocess was not started")
        try:
            stats = json.loads(completed.stdout)
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"Xtion capture subprocess returned invalid JSON: {exc}") from exc
        if not isinstance(stats, dict):
            raise RuntimeError("Xtion capture subprocess returned non-object JSON")
        points = stats.get("points")
        if isinstance(points, bool) or not isinstance(points, (int, float)) or points <= 0:
            raise RuntimeError(f"Xtion capture subprocess returned zero points: {points!r}")
        for output in outputs:
            if not output.is_file() or output.stat().st_size <= 0:
                raise RuntimeError(f"Xtion capture subprocess did not create output: {output}")
        return stats

    def _capture_frame_set(
        self,
        *,
        angle_deg: float,
        rgb_path: Path,
        depth_path: Path,
        depth_raw_path: Path,
        ply_path: Path,
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        before = self._snapshot()
        if self._active_calibration is not None:
            self._validate_capture_snapshot(before, self._active_calibration)
        stats = self.capture_func(
            angle_deg=angle_deg,
            rgb_path=rgb_path,
            depth_path=depth_path,
            depth_raw_path=depth_raw_path,
            ply_path=ply_path,
        )
        if not isinstance(stats, dict):
            raise RuntimeError("capture function must return a statistics mapping")
        after = self._snapshot()
        if self._active_calibration is not None:
            self._validate_capture_snapshot(after, self._active_calibration)
        evidence = self._capture_evidence(before=before, after=after)
        return stats, evidence

    def _merge_session(self, session_dir: Path, output_path: Path) -> dict[str, Any]:
        session, _calibration = self._validate_merge_session(session_dir)
        captures_meta = session["captures"]
        self._write_session(session_dir, session)
        script = self.xtion_dir / "turntable_scan.py"
        if not script.exists():
            script = Path(__file__).resolve().with_name("turntable_scan.py")
        captures = [
            f"{_cli_float(capture['registration_angle_deg'])}={capture['ply_path']}"
            for capture in captures_meta
        ]
        rgb_paths = [session_dir / f"rgb_{int(angle):03d}.png" for angle in SCAN_ANGLES]
        visual_rotation = evaluate_visual_rotation(rgb_paths)
        visual_rotation["authoritative"] = False
        if visual_rotation.get("available") and visual_rotation.get("changed") is False:
            visual_rotation["warning"] = "symmetric_or_low_texture_object"
        npu_result = run_npu_pipeline(
            rgb_paths,
            session_dir / "npu",
            mode=self.npu_mode,
            model_path=self.npu_model_path,
            runtime_path=self.npu_runtime_path,
        )
        pointcloud_source = str(npu_result.get("pointcloud_source") or "geometry_roi")
        foreground_available = (
            npu_result.get("roi_source") == "npu_mask"
            and npu_result.get("foreground_available") is not False
        )
        final_result_reason = "" if foreground_available else "foreground_segmentation_unavailable"
        merge_output_path = (
            output_path
            if foreground_available or self.allow_geometry_measurement
            else session_dir / DEBUG_GEOMETRY_PLY_RELATIVE
        )
        processing = npu_result.setdefault("processing", {})
        if isinstance(processing, dict):
            processing["visual_rotation"] = visual_rotation
        command = ["python3", str(script)]
        for capture in captures:
            command.extend(["--capture", capture])
        summary_path = session_dir / "measurement.json"
        try:
            summary_path.unlink(missing_ok=True)
        except OSError as exc:
            raise RuntimeError(f"cannot remove stale measurement summary: {exc}") from exc
        command.extend(self._session_roi_arguments(session))
        calibration_source = "session-snapshot"
        merge_output_path.parent.mkdir(parents=True, exist_ok=True)
        command.extend(["--output", str(merge_output_path), "--summary-json", str(summary_path)])
        if self.allow_geometry_measurement:
            command.append("--allow-geometry-measurement")
        if npu_result.get("roi_source") == "npu_mask":
            masks = npu_result.get("mask_paths")
            if not isinstance(masks, list) or len(masks) != len(SCAN_ANGLES):
                raise RuntimeError("NPU pipeline did not return four masks")
            for capture, mask_path in zip(captures_meta, masks):
                registration_angle = _cli_float(capture["registration_angle_deg"])
                commanded_angle = int(round(float(capture["commanded_angle_deg"])))
                command.extend(["--mask", f"{registration_angle}={mask_path}"])
                command.extend(
                    ["--depth-raw", f"{registration_angle}={session_dir / f'depth_raw_{commanded_angle:03d}.tiff'}"]
                )
        completed = subprocess.run(
            command,
            cwd=str(self.xtion_dir),
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=120.0,
        )
        generated_summary: dict[str, Any] = {}
        try:
            decoded_summary = json.loads(summary_path.read_text(encoding="utf-8"))
            if isinstance(decoded_summary, dict):
                generated_summary = decoded_summary
        except (OSError, json.JSONDecodeError):
            pass
        geometry_measurement_ready = (
            self.allow_geometry_measurement
            and generated_summary.get("state") == "ready"
            and generated_summary.get("pointcloud_source") == "geometry_cylinder_base_removed"
            and generated_summary.get("final_result_available") is True
        )
        if geometry_measurement_ready:
            pointcloud_source = "geometry_cylinder_base_removed"
            foreground_available = True
            final_result_reason = ""
        measurement_status = processing.get("measurement") if isinstance(processing, dict) else None
        measurement_unavailable = (
            isinstance(measurement_status, dict)
            and measurement_status.get("available") is False
            and not geometry_measurement_ready
        )
        if measurement_unavailable:
            unavailable_reason = str(
                (
                    generated_summary.get("unavailable_reason")
                    if self.allow_geometry_measurement
                    else None
                )
                or measurement_status.get("reason")
                or "foreground_segmentation_unavailable"
            )
            raw_measurement: dict[str, Any] = {}
            try:
                self._validate_unavailable_measurement_summary(
                    summary_path,
                    unavailable_reason,
                )
                decoded_measurement = json.loads(summary_path.read_text(encoding="utf-8"))
                if isinstance(decoded_measurement, dict):
                    raw_measurement = decoded_measurement
            except RuntimeError:
                if completed.returncode != 0:
                    raise
            ply_available = merge_output_path.is_file()
            processing["pointcloud"] = {
                "available": ply_available,
                "source": pointcloud_source,
                "reason": "diagnostic_geometry_only" if ply_available else "merged_pointcloud_unavailable",
            }
            measurement = self._unavailable_measurement_summary(
                unavailable_reason,
                output_path=merge_output_path if ply_available else None,
                calibration_source=calibration_source,
                processing=processing,
            )
            measurement.update(raw_measurement)
            measurement.update(
                {
                    "state": "unavailable",
                    "measurement_available": False,
                    "size_ready": False,
                    "unavailable_reason": unavailable_reason,
                    "aabb_min_mm": None,
                    "aabb_max_mm": None,
                    "size_mm": None,
                    "size_mm_xyz": None,
                    "length_mm": None,
                    "width_mm": None,
                    "height_mm": None,
                    "flatness_mm": None,
                    "warp_mm": None,
                    "flatness_available": False,
                    "warp_available": False,
                }
            )
            warpage = measurement.get("warpage")
            if (
                not isinstance(warpage, dict)
                or warpage.get("available") is not False
                or warpage.get("warp_mm") is not None
                or warpage.get("flatness_mm") is not None
            ):
                measurement["warpage"] = self._unavailable_measurement_summary(
                    unavailable_reason,
                    output_path=None,
                    calibration_source=calibration_source,
                    processing={},
                )["warpage"]
            measurement["filter_mode"] = str(
                measurement.get("filter_mode") or pointcloud_source
            )
            measurement["calibration_source"] = calibration_source
            measurement["output_ply"] = str(merge_output_path) if ply_available else ""
            measurement["pointcloud"] = {
                **(
                    measurement.get("pointcloud")
                    if isinstance(measurement.get("pointcloud"), dict)
                    else {}
                ),
                "available": ply_available,
                "source": pointcloud_source,
                "reason": "diagnostic_geometry_only" if ply_available else "merged_pointcloud_unavailable",
            }
            measurement["processing"] = processing
            self._atomic_write_text(
                summary_path,
                json.dumps(measurement, ensure_ascii=False, indent=2) + "\n",
            )
            return {
                "ok": True,
                "output": str(merge_output_path) if ply_available else "",
                "log": completed.stdout[-4000:],
                "ply": {
                    "available": ply_available,
                    "path": str(merge_output_path) if ply_available else "",
                    "source": pointcloud_source,
                },
                "pointcloud_source": pointcloud_source,
                "foreground_available": False,
                "final_result_available": False,
                "final_result_reason": final_result_reason,
                "measurement": measurement,
                "processing": processing,
            }
        if completed.returncode != 0:
            raise RuntimeError(completed.stdout.strip() or f"turntable_scan failed: {completed.returncode}")
        if not merge_output_path.is_file():
            raise RuntimeError(f"turntable_scan did not create merged PLY: {merge_output_path}")
        try:
            measurement = self._read_measurement_summary(summary_path, merge_output_path)
        except MeasurementContractError as exc:
            raw_measurement: dict[str, Any] = {}
            try:
                decoded = json.loads(summary_path.read_text(encoding="utf-8"))
                if isinstance(decoded, dict):
                    raw_measurement = decoded
            except (OSError, json.JSONDecodeError):
                pass
            if isinstance(processing, dict):
                processing["measurement"] = {"available": False, "reason": exc.reason}
                processing["pointcloud"] = {
                    "available": True,
                    "source": str(npu_result.get("pointcloud_source") or "npu_mask"),
                    "reason": "",
                }
            measurement = self._normalize_unavailable_measurement(
                raw_measurement,
                reason=exc.reason,
                output_path=merge_output_path,
                processing=processing if isinstance(processing, dict) else {},
            )
            measurement["filter_mode"] = str(npu_result.get("roi_source") or "geometry_roi")
            measurement["calibration_source"] = calibration_source
            self._atomic_write_text(
                summary_path,
                json.dumps(measurement, ensure_ascii=False, indent=2) + "\n",
            )
            return {
                "ok": True,
                "output": str(merge_output_path),
                "log": completed.stdout[-4000:],
                "ply": {
                    "available": True,
                    "path": str(merge_output_path),
                    "source": str(npu_result.get("pointcloud_source") or "npu_mask"),
                },
                "pointcloud_source": pointcloud_source,
                "foreground_available": foreground_available,
                "final_result_available": foreground_available,
                "final_result_reason": "" if foreground_available else final_result_reason,
                "measurement": measurement,
                "processing": processing if isinstance(processing, dict) else {},
            }
        if isinstance(processing, dict):
            processing["measurement"] = {"available": True, "reason": ""}
            processing["pointcloud"] = {
                "available": True,
                "source": str(npu_result.get("pointcloud_source") or "npu_mask"),
                "reason": "",
            }
        measurement["filter_mode"] = str(npu_result.get("roi_source") or "geometry_roi")
        measurement["calibration_source"] = calibration_source
        measurement["processing"] = npu_result.get("processing", {})
        self._atomic_write_text(
            summary_path,
            json.dumps(measurement, ensure_ascii=False, indent=2) + "\n",
        )
        return {
            "ok": True,
            "output": str(merge_output_path),
            "log": completed.stdout[-4000:],
            "ply": {
                "available": True,
                "path": str(merge_output_path),
                "source": str(npu_result.get("pointcloud_source") or "npu_mask"),
            },
            "pointcloud_source": pointcloud_source,
            "foreground_available": foreground_available,
            "final_result_available": foreground_available,
            "final_result_reason": "" if foreground_available else final_result_reason,
            "measurement": measurement,
            "processing": npu_result.get("processing", {}),
        }

    @staticmethod
    def _validate_unavailable_measurement_summary(summary_path: Path, expected_reason: str) -> None:
        try:
            payload = json.loads(summary_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise RuntimeError(f"cannot read unavailable measurement summary: {exc}") from exc
        if not isinstance(payload, dict) or payload.get("state") != "unavailable":
            raise RuntimeError("turntable_scan failed without an unavailable measurement summary")
        if payload.get("unavailable_reason") != expected_reason:
            raise RuntimeError(
                "unavailable measurement reason mismatch: "
                f"expected {expected_reason}, got {payload.get('unavailable_reason')}"
            )

    @staticmethod
    def _unavailable_measurement_summary(
        reason: str,
        *,
        output_path: Path | None,
        calibration_source: str,
        processing: dict[str, Any],
        method: Any = None,
        units: Any = None,
        coordinate_frame: Any = None,
        axis_mapping: Any = None,
    ) -> dict[str, Any]:
        return {
            "schema_version": MEASUREMENT_SCHEMA_VERSION,
            "method": method,
            "units": units,
            "coordinate_frame": coordinate_frame,
            "axis_mapping": dict(axis_mapping) if isinstance(axis_mapping, dict) else axis_mapping,
            "state": "unavailable",
            "measurement_available": False,
            "size_ready": False,
            "unavailable_reason": reason,
            "points_filtered": 0,
            "aabb_min_mm": None,
            "aabb_max_mm": None,
            "size_mm": None,
            "size_mm_xyz": None,
            "length_mm": None,
            "width_mm": None,
            "height_mm": None,
            "flatness_mm": None,
            "warp_mm": None,
            "flatness_available": False,
            "warp_available": False,
            "warpage": {
                "available": False,
                "warp_mm": None,
                "flatness_mm": None,
                "reason": f"measurement_unavailable:{reason}",
            },
            "filter_mode": None,
            "calibration_source": calibration_source,
            "output_ply": str(output_path) if output_path is not None else "",
            "processing": processing,
        }

    def _persist_legacy_measurement_unavailable(
        self,
        session_dir: Path,
        session: dict[str, Any],
    ) -> dict[str, Any] | None:
        if isinstance(session.get("calibration_snapshot"), dict):
            return None
        if session.get("schema_version") == SESSION_SCHEMA_VERSION:
            return None

        output_path = session_dir / FINAL_MERGED_PLY_NAME
        debug_path = session_dir / DEBUG_GEOMETRY_PLY_RELATIVE
        if output_path.is_file():
            debug_path.parent.mkdir(parents=True, exist_ok=True)
            candidate = debug_path
            suffix = 1
            while candidate.exists():
                candidate = debug_path.with_name(f"{debug_path.stem}_{suffix:02d}{debug_path.suffix}")
                suffix += 1
            output_path.replace(candidate)
            debug_path = candidate
        ply_available = debug_path.is_file()
        unavailable_reason = "legacy_session_missing_calibration_snapshot"
        source_measurement: dict[str, Any] = {}
        session_measurement = session.get("measurement")
        if session_measurement is not None and not isinstance(session_measurement, dict):
            unavailable_reason = "session_measurement_not_an_object"
        measurement_path = session_dir / "measurement.json"
        file_measurement: dict[str, Any] | None = None
        if measurement_path.is_file():
            try:
                decoded = json.loads(measurement_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                unavailable_reason = "measurement_file_unreadable"
            else:
                if isinstance(decoded, dict):
                    file_measurement = decoded
                else:
                    unavailable_reason = "measurement_file_not_an_object"

        if isinstance(session_measurement, dict) and isinstance(file_measurement, dict):
            if session_measurement != file_measurement:
                unavailable_reason = "measurement_sources_conflict"
            else:
                source_measurement = session_measurement
        elif isinstance(session_measurement, dict):
            source_measurement = session_measurement
        elif isinstance(file_measurement, dict):
            source_measurement = file_measurement

        if source_measurement and unavailable_reason == "legacy_session_missing_calibration_snapshot":
            explicitly_unavailable = (
                source_measurement.get("state") == "unavailable"
                or source_measurement.get("measurement_available") is False
                or source_measurement.get("size_ready") is False
            )
            if explicitly_unavailable:
                source_reason = source_measurement.get("unavailable_reason")
                unavailable_reason = (
                    source_reason.strip()
                    if isinstance(source_reason, str) and source_reason.strip()
                    else "measurement_unavailable_reason_missing"
                )
            else:
                try:
                    self._normalize_ready_measurement(source_measurement, output_path)
                except MeasurementContractError as exc:
                    unavailable_reason = exc.reason

        processing = dict(session.get("processing", {}))
        source_pointcloud = processing.get("pointcloud")
        pointcloud_source = str(
            session.get("pointcloud_source")
            or (
                source_pointcloud.get("source")
                if isinstance(source_pointcloud, dict)
                else ""
            )
            or source_measurement.get("filter_mode")
            or "legacy_untrusted"
        )
        processing["pointcloud"] = {
            "available": ply_available,
            "source": pointcloud_source,
            "reason": "legacy_untrusted_debug" if ply_available else "merged_pointcloud_unavailable",
        }
        processing["measurement"] = {
            "available": False,
            "reason": unavailable_reason,
        }
        measurement = self._unavailable_measurement_summary(
            unavailable_reason,
            output_path=debug_path if ply_available else None,
            calibration_source="legacy-session-unavailable",
            processing=processing,
            method=source_measurement.get("method"),
            units=source_measurement.get("units"),
            coordinate_frame=source_measurement.get("coordinate_frame"),
            axis_mapping=source_measurement.get("axis_mapping"),
        )
        self._atomic_write_text(
            session_dir / "measurement.json",
            json.dumps(measurement, ensure_ascii=False, indent=2) + "\n",
        )
        session["merged_ply"] = ""
        session["debug_ply"] = str(debug_path) if ply_available else ""
        session["pointcloud_source"] = pointcloud_source
        session["foreground_available"] = False
        session["final_result_available"] = False
        session["final_result_reason"] = unavailable_reason
        session["result_state"] = "diagnostic_only"
        session["measurement"] = measurement
        session["processing"] = processing
        session["merge"] = {
            "ok": False,
            "state": "unavailable",
            "reason": unavailable_reason,
            "pointcloud_source": pointcloud_source,
            "foreground_available": False,
            "final_result_available": False,
            "final_result_reason": unavailable_reason,
            "ply": {
                **processing["pointcloud"],
                "path": str(debug_path) if ply_available else "",
                "final": False,
            },
            "measurement": measurement,
            "processing": processing,
        }
        self._write_session(session_dir, session)
        return measurement

    @staticmethod
    def _measurement_vector(payload: dict[str, Any], key: str, *, positive: bool = False) -> list[float]:
        raw = payload.get(key)
        if not isinstance(raw, list) or len(raw) != 3:
            raise RuntimeError(f"measurement summary {key} must contain three values")
        values: list[float] = []
        for item in raw:
            if isinstance(item, bool):
                raise RuntimeError(f"measurement summary {key} contains an invalid value")
            try:
                value = float(item)
            except (TypeError, ValueError) as exc:
                raise RuntimeError(f"measurement summary {key} contains a non-number") from exc
            if not math.isfinite(value) or (positive and value <= 0.0):
                raise RuntimeError(f"measurement summary {key} contains an invalid value")
            values.append(value)
        return values

    @classmethod
    def _normalize_warpage(
        cls,
        payload: dict[str, Any],
    ) -> tuple[float | None, float | None, bool, dict[str, Any]]:
        source = payload.get("warpage")

        def unavailable(reason: str) -> tuple[None, None, bool, dict[str, Any]]:
            evidence = dict(source) if isinstance(source, dict) else {}
            evidence.update(
                {
                    "available": False,
                    "warp_mm": None,
                    "flatness_mm": None,
                    "reason": reason,
                }
            )
            return None, None, False, evidence

        if source is None:
            return unavailable("warpage_evidence_missing")
        if not isinstance(source, dict):
            return unavailable("warpage_evidence_invalid")
        available = source.get("available")
        if not isinstance(available, bool):
            return unavailable("warpage_available_flag_missing")
        for key in ("warp_available", "flatness_available"):
            declared = payload.get(key)
            if declared is not None and not isinstance(declared, bool):
                return unavailable("warpage_availability_invalid")
            if isinstance(declared, bool) and declared != available:
                return unavailable("warpage_availability_conflict")
        if not available:
            reason = source.get("reason")
            if not isinstance(reason, str) or not reason.strip():
                reason = "warpage_declared_unavailable"
            return unavailable(reason)

        method = source.get("method")
        if not isinstance(method, str) or not method.strip():
            return unavailable("warpage_method_missing")
        points_used = source.get("points_used")
        if isinstance(points_used, bool):
            return unavailable("warpage_points_used_invalid")
        try:
            normalized_points_used = int(points_used)
        except (TypeError, ValueError):
            return unavailable("warpage_points_used_invalid")
        if normalized_points_used <= 0:
            return unavailable("warpage_points_used_invalid")

        metrics: dict[str, float] = {}
        for key in ("warp_mm", "flatness_mm"):
            top_level = payload.get(key)
            nested = source.get(key)
            if isinstance(top_level, bool) or isinstance(nested, bool):
                return unavailable(f"warpage_{key}_invalid")
            try:
                top_value = float(top_level)
                nested_value = float(nested)
            except (TypeError, ValueError):
                return unavailable(f"warpage_{key}_missing")
            if (
                not math.isfinite(top_value)
                or not math.isfinite(nested_value)
                or top_value < 0.0
                or nested_value < 0.0
            ):
                return unavailable(f"warpage_{key}_invalid")
            if abs(top_value - nested_value) > 0.001:
                return unavailable(f"warpage_{key}_conflict")
            metrics[key] = top_value

        evidence = dict(source)
        evidence.update(
            {
                "available": True,
                "warp_mm": metrics["warp_mm"],
                "flatness_mm": metrics["flatness_mm"],
                "points_used": normalized_points_used,
                "method": method.strip(),
                "reason": "",
            }
        )
        return metrics["flatness_mm"], metrics["warp_mm"], True, evidence

    @classmethod
    def _normalize_ready_measurement(
        cls,
        payload: dict[str, Any],
        output_path: Path,
    ) -> dict[str, Any]:
        if not isinstance(payload, dict):
            raise MeasurementContractError(
                "measurement_contract_not_an_object",
                "measurement summary must be an object",
            )
        if payload.get("schema_version") != MEASUREMENT_SCHEMA_VERSION:
            raise MeasurementContractError(
                "measurement_contract_schema_version_mismatch",
                "measurement summary schema_version mismatch",
            )
        measurement_method = payload.get("method")
        if measurement_method not in {"open3d-aabb", "horizontal-percentile-aabb"}:
            raise MeasurementContractError(
                "measurement_contract_method_mismatch",
                "measurement summary method mismatch",
            )
        if measurement_method == "horizontal-percentile-aabb":
            if payload.get("horizontal_bounds_method") != "percentile":
                raise MeasurementContractError(
                    "measurement_contract_horizontal_percentile_invalid",
                    "measurement summary horizontal percentile bounds method is invalid",
                )
            raw_percentile = payload.get("horizontal_percentile")
            if isinstance(raw_percentile, bool):
                raise MeasurementContractError(
                    "measurement_contract_horizontal_percentile_invalid",
                    "measurement summary horizontal percentile is invalid",
                )
            try:
                horizontal_percentile = float(raw_percentile)
            except (TypeError, ValueError) as exc:
                raise MeasurementContractError(
                    "measurement_contract_horizontal_percentile_invalid",
                    "measurement summary horizontal percentile is invalid",
                ) from exc
            if (
                not math.isfinite(horizontal_percentile)
                or horizontal_percentile < 0.0
                or horizontal_percentile >= 50.0
            ):
                raise MeasurementContractError(
                    "measurement_contract_horizontal_percentile_invalid",
                    "measurement summary horizontal percentile is invalid",
                )
            payload = {**payload, "horizontal_percentile": horizontal_percentile}
        if payload.get("units") != "mm":
            raise MeasurementContractError(
                "measurement_contract_units_mismatch",
                "measurement summary units mismatch",
            )
        if payload.get("state") != "ready":
            raise MeasurementContractError(
                "measurement_contract_state_not_ready",
                "measurement summary state mismatch",
            )
        if "coordinate_frame" not in payload:
            raise MeasurementContractError(
                "measurement_contract_coordinate_frame_missing",
                "measurement summary coordinate_frame is missing",
            )
        if payload["coordinate_frame"] != MEASUREMENT_COORDINATE_FRAME:
            raise MeasurementContractError(
                "measurement_contract_coordinate_frame_mismatch",
                "measurement summary coordinate_frame mismatch",
            )
        if "axis_mapping" not in payload:
            raise MeasurementContractError(
                "measurement_contract_axis_mapping_missing",
                "measurement summary axis_mapping is missing",
            )
        if payload["axis_mapping"] != MEASUREMENT_AXIS_MAPPING:
            raise MeasurementContractError(
                "measurement_contract_axis_mapping_mismatch",
                "measurement summary axis_mapping mismatch",
            )
        try:
            if isinstance(payload.get("points_filtered"), bool):
                raise TypeError
            points_filtered = int(payload["points_filtered"])
        except KeyError as exc:
            raise MeasurementContractError(
                "measurement_contract_points_filtered_missing",
                "measurement summary points_filtered is missing",
            ) from exc
        except (TypeError, ValueError) as exc:
            raise MeasurementContractError(
                "measurement_contract_points_filtered_invalid",
                "measurement summary points_filtered is invalid",
            ) from exc
        if points_filtered <= 0:
            raise MeasurementContractError(
                "measurement_contract_no_filtered_points",
                "measurement summary contains no filtered points",
            )
        try:
            minimum = cls._measurement_vector(payload, "aabb_min_mm")
            maximum = cls._measurement_vector(payload, "aabb_max_mm")
            size = cls._measurement_vector(payload, "size_mm", positive=True)
        except RuntimeError as exc:
            raise MeasurementContractError(
                "measurement_contract_dimensions_invalid",
                str(exc),
            ) from exc
        expected_size = [maximum[index] - minimum[index] for index in range(3)]
        if any(abs(expected_size[index] - size[index]) > 0.01 for index in range(3)):
            raise MeasurementContractError(
                "measurement_contract_dimensions_inconsistent",
                "measurement summary AABB size is inconsistent",
            )
        raw_output = payload.get("output_ply")
        if not isinstance(raw_output, str) or not raw_output.strip():
            raise MeasurementContractError(
                "measurement_contract_output_ply_missing",
                "measurement summary output_ply is missing",
            )
        summary_output = Path(raw_output)
        if summary_output.resolve() != output_path.resolve():
            raise MeasurementContractError(
                "measurement_contract_output_ply_mismatch",
                "measurement summary output_ply mismatch",
            )

        if "size_mm_xyz" not in payload:
            raise MeasurementContractError(
                "measurement_contract_size_mm_xyz_missing",
                "measurement summary size_mm_xyz is missing",
            )
        try:
            normalized_size_xyz = cls._measurement_vector(payload, "size_mm_xyz", positive=True)
        except RuntimeError as exc:
            raise MeasurementContractError(
                "measurement_contract_dimensions_invalid",
                str(exc),
            ) from exc
        if any(abs(normalized_size_xyz[index] - size[index]) > 0.01 for index in range(3)):
            raise MeasurementContractError(
                "measurement_contract_dimensions_inconsistent",
                "measurement summary size_mm_xyz is inconsistent",
            )

        dimensions = {
            "length_mm": size[0],
            "width_mm": size[2],
            "height_mm": size[1],
        }
        for key, expected in dimensions.items():
            if key not in payload:
                raise MeasurementContractError(
                    "measurement_contract_dimensions_missing",
                    f"measurement summary {key} is missing",
                )
            raw = payload[key]
            if isinstance(raw, bool):
                raise MeasurementContractError(
                    "measurement_contract_dimensions_invalid",
                    f"measurement summary {key} is invalid",
                )
            try:
                value = float(raw)
            except (TypeError, ValueError) as exc:
                raise MeasurementContractError(
                    "measurement_contract_dimensions_invalid",
                    f"measurement summary {key} is invalid",
                ) from exc
            if not math.isfinite(value) or abs(value - expected) > 0.01:
                raise MeasurementContractError(
                    "measurement_contract_dimensions_inconsistent",
                    f"measurement summary {key} is inconsistent",
                )
        if payload.get("size_ready") not in (None, True):
            raise MeasurementContractError(
                "measurement_contract_size_ready_conflict",
                "measurement summary size_ready conflicts with ready dimensions",
            )
        if payload.get("measurement_available") not in (None, True):
            raise MeasurementContractError(
                "measurement_contract_availability_conflict",
                "measurement summary measurement_available conflicts with ready state",
            )

        flatness, warp, warp_available, warpage = cls._normalize_warpage(payload)
        return {
            **payload,
            "points_filtered": points_filtered,
            "aabb_min_mm": minimum,
            "aabb_max_mm": maximum,
            "size_mm": size,
            "size_mm_xyz": size,
            "coordinate_frame": MEASUREMENT_COORDINATE_FRAME,
            "axis_mapping": dict(MEASUREMENT_AXIS_MAPPING),
            **dimensions,
            "state": "ready",
            "measurement_available": True,
            "size_ready": True,
            "unavailable_reason": "",
            "flatness_mm": flatness,
            "warp_mm": warp,
            "flatness_available": warp_available,
            "warp_available": warp_available,
            "warpage": warpage,
            "output_ply": str(output_path),
        }

    @classmethod
    def _read_measurement_summary(cls, summary_path: Path, output_path: Path) -> dict[str, Any]:
        try:
            payload = json.loads(summary_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise MeasurementContractError(
                "measurement_summary_unreadable",
                f"cannot read measurement summary: {exc}",
            ) from exc
        return cls._normalize_ready_measurement(payload, output_path)

    @classmethod
    def _normalize_unavailable_measurement(
        cls,
        payload: dict[str, Any],
        *,
        reason: str,
        output_path: Path,
        processing: dict[str, Any],
    ) -> dict[str, Any]:
        normalized = {
            **payload,
            **cls._unavailable_measurement_summary(
                reason,
                output_path=output_path if output_path.is_file() else None,
                calibration_source=str(payload.get("calibration_source") or "measurement-contract-unavailable"),
                processing=processing,
                method=payload.get("method"),
                units=payload.get("units"),
                coordinate_frame=payload.get("coordinate_frame"),
                axis_mapping=payload.get("axis_mapping"),
            ),
        }
        source_warpage = payload.get("warpage")
        if (
            isinstance(source_warpage, dict)
            and source_warpage.get("available") is False
            and source_warpage.get("warp_mm") is None
            and source_warpage.get("flatness_mm") is None
            and isinstance(source_warpage.get("reason"), str)
            and source_warpage["reason"].strip()
        ):
            normalized["warpage"] = dict(source_warpage)
        source_pointcloud = processing.get("pointcloud")
        normalized["filter_mode"] = str(
            payload.get("filter_mode")
            or (
                source_pointcloud.get("source")
                if isinstance(source_pointcloud, dict)
                else ""
            )
            or ""
        )
        return normalized

    @staticmethod
    def _measurement_contract_fingerprint(measurement: dict[str, Any]) -> str:
        keys = (
            "schema_version",
            "method",
            "units",
            "coordinate_frame",
            "axis_mapping",
            "state",
            "measurement_available",
            "size_ready",
            "unavailable_reason",
            "points_filtered",
            "aabb_min_mm",
            "aabb_max_mm",
            "size_mm",
            "size_mm_xyz",
            "length_mm",
            "width_mm",
            "height_mm",
            "flatness_mm",
            "warp_mm",
            "flatness_available",
            "warp_available",
            "warpage",
            "output_ply",
        )
        return json.dumps(
            {key: measurement.get(key) for key in keys},
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
        )

    def _merge_foreground_status(self, merge: dict[str, Any]) -> tuple[str, bool, str]:
        processing = merge.get("processing") if isinstance(merge.get("processing"), dict) else {}
        pointcloud = processing.get("pointcloud") if isinstance(processing.get("pointcloud"), dict) else {}
        ply = merge.get("ply") if isinstance(merge.get("ply"), dict) else {}
        measurement = merge.get("measurement") if isinstance(merge.get("measurement"), dict) else {}
        measurement_pointcloud = (
            measurement.get("pointcloud")
            if isinstance(measurement.get("pointcloud"), dict)
            else {}
        )
        source = str(
            merge.get("pointcloud_source")
            or ply.get("source")
            or pointcloud.get("source")
            or processing.get("pointcloud_source")
            or processing.get("roi_source")
            or measurement_pointcloud.get("source")
            or ""
        )
        segmentation = processing.get("segmentation")
        segmentation_available = (
            segmentation.get("available")
            if isinstance(segmentation, dict)
            else None
        )
        npu = processing.get("npu")
        npu_success = npu.get("success") if isinstance(npu, dict) else None
        explicit_foreground = merge.get("foreground_available")
        foreground_available = (
            source == "npu_mask"
            and explicit_foreground is not False
            and segmentation_available is not False
            and npu_success is not False
        )
        if foreground_available:
            return source or "npu_mask", True, ""
        geometry_measurement = (
            self.allow_geometry_measurement
            and source == "geometry_cylinder_base_removed"
            and explicit_foreground is True
            and merge.get("final_result_available") is True
            and measurement.get("state") == "ready"
            and measurement.get("measurement_available") is True
        )
        if geometry_measurement:
            return source, True, ""
        reason = merge.get("final_result_reason")
        if not isinstance(reason, str) or not reason.strip():
            if isinstance(segmentation, dict):
                reason = segmentation.get("reason")
        if not isinstance(reason, str) or not reason.strip():
            measurement_status = processing.get("measurement")
            if isinstance(measurement_status, dict):
                reason = measurement_status.get("reason")
        if (not isinstance(reason, str) or not reason.strip()) and isinstance(npu, dict):
            reason = npu.get("fallback_reason") or npu.get("error")
        if not isinstance(reason, str) or not reason.strip():
            reason = (
                "foreground_segmentation_unavailable"
                if source == "geometry_roi"
                else "foreground_provenance_unavailable"
            )
        return source or "legacy_untrusted", False, reason.strip()

    @staticmethod
    def _apply_merge_result(
        session: dict[str, Any],
        merge: dict[str, Any],
        *,
        final_output_path: Path,
        artifact_path: Path,
        pointcloud_source: str,
        foreground_available: bool,
        final_result_reason: str,
    ) -> None:
        final_result_available = foreground_available and final_output_path.is_file()
        session["merged_ply"] = str(final_output_path) if final_result_available else ""
        session["debug_ply"] = (
            str(artifact_path)
            if artifact_path.is_file() and not final_result_available
            else ""
        )
        session["pointcloud_source"] = pointcloud_source
        session["foreground_available"] = foreground_available
        session["final_result_available"] = final_result_available
        session["final_result_reason"] = "" if final_result_available else final_result_reason
        session["result_state"] = "ready" if final_result_available else "diagnostic_only"
        merge["pointcloud_source"] = pointcloud_source
        merge["foreground_available"] = foreground_available
        merge["final_result_available"] = final_result_available
        merge["final_result_reason"] = "" if final_result_available else final_result_reason
        merge["output"] = str(artifact_path) if artifact_path.is_file() else ""
        merge["ply"] = {
            **(merge.get("ply") if isinstance(merge.get("ply"), dict) else {}),
            "available": artifact_path.is_file(),
            "path": str(artifact_path) if artifact_path.is_file() else "",
            "source": pointcloud_source,
            "final": final_result_available,
        }
        session["merge"] = merge
        measurement = merge.get("measurement") if isinstance(merge, dict) else None
        if isinstance(measurement, dict):
            session["measurement"] = measurement
        processing = merge.get("processing") if isinstance(merge, dict) else None
        if isinstance(processing, dict):
            session["processing"] = processing
            npu = processing.get("npu")
            if isinstance(npu, dict):
                session["npu"] = npu

    def _ensure_merge_measurement(
        self,
        merge: dict[str, Any],
        output_path: Path,
        measurement_path: Path,
        *,
        foreground_available: bool,
        unavailable_reason: str,
    ) -> dict[str, Any]:
        processing = merge.get("processing")
        if not isinstance(processing, dict):
            processing = {}
            merge["processing"] = processing
        pointcloud_available = output_path.is_file()
        source_pointcloud = processing.get("pointcloud")
        pointcloud = dict(source_pointcloud) if isinstance(source_pointcloud, dict) else {}
        pointcloud.update(
            {
                "available": pointcloud_available,
                "source": str(pointcloud.get("source") or ("merge-output" if pointcloud_available else "")),
                "reason": "" if pointcloud_available else "merged_pointcloud_unavailable",
            }
        )
        processing["pointcloud"] = pointcloud

        def unavailable(reason: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
            processing["measurement"] = {"available": False, "reason": reason}
            normalized = self._normalize_unavailable_measurement(
                payload or {},
                reason=reason,
                output_path=output_path,
                processing=processing,
            )
            merge["measurement"] = normalized
            return normalized

        returned = merge.get("measurement")
        if returned is not None and not isinstance(returned, dict):
            return unavailable("measurement_contract_not_an_object")

        file_measurement: dict[str, Any] | None = None
        if measurement_path.is_file():
            try:
                decoded = json.loads(measurement_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                return unavailable("measurement_file_unreadable")
            if not isinstance(decoded, dict):
                return unavailable("measurement_file_not_an_object")
            file_measurement = decoded

        if not foreground_available:
            source_payload = returned if isinstance(returned, dict) else file_measurement
            return unavailable(unavailable_reason, source_payload)

        sources = [
            (name, payload)
            for name, payload in (
                ("merge", returned),
                ("file", file_measurement),
            )
            if isinstance(payload, dict)
        ]
        if not sources:
            return unavailable("merge_did_not_return_measurement")

        normalized_sources: list[tuple[str, dict[str, Any]]] = []
        for name, payload in sources:
            explicitly_unavailable = (
                payload.get("state") == "unavailable"
                or payload.get("measurement_available") is False
                or payload.get("size_ready") is False
            )
            if explicitly_unavailable:
                reason = payload.get("unavailable_reason")
                if not isinstance(reason, str) or not reason.strip():
                    return unavailable("measurement_unavailable_reason_missing", payload)
                normalized = self._normalize_unavailable_measurement(
                    payload,
                    reason=reason.strip(),
                    output_path=output_path,
                    processing=processing,
                )
            else:
                try:
                    normalized = self._normalize_ready_measurement(payload, output_path)
                except MeasurementContractError as exc:
                    return unavailable(exc.reason, payload)
            normalized_sources.append((name, normalized))

        if len(normalized_sources) == 2:
            first = normalized_sources[0][1]
            second = normalized_sources[1][1]
            if self._measurement_contract_fingerprint(first) != self._measurement_contract_fingerprint(second):
                return unavailable("measurement_sources_conflict")

        measurement = normalized_sources[0][1]
        if measurement["state"] == "ready":
            processing["measurement"] = {"available": True, "reason": ""}
        else:
            processing["measurement"] = {
                "available": False,
                "reason": measurement["unavailable_reason"],
            }
            measurement["processing"] = processing
        merge["measurement"] = measurement
        return measurement

    def _merge_and_apply(self, session_dir: Path, session: dict[str, Any]) -> dict[str, Any]:
        output_path = session_dir / FINAL_MERGED_PLY_NAME
        debug_path = session_dir / DEBUG_GEOMETRY_PLY_RELATIVE
        measurement_path = session_dir / "measurement.json"
        session.pop("measurement", None)
        session.pop("error", None)
        session.pop("failed_at", None)
        session["merged_ply"] = ""
        session["debug_ply"] = ""
        session["pointcloud_source"] = ""
        session["foreground_available"] = False
        session["final_result_available"] = False
        session["final_result_reason"] = "merge_not_completed"
        session["result_state"] = "pending"
        session["merge"] = {}
        measurement_path.unlink(missing_ok=True)
        self._write_session(session_dir, session)
        output_path.unlink(missing_ok=True)
        debug_path.unlink(missing_ok=True)
        merge = self.merge_func(session_dir, output_path)
        if not isinstance(merge, dict):
            raise RuntimeError("merge function must return an object")
        pointcloud_source, foreground_available, final_result_reason = self._merge_foreground_status(merge)
        artifact_path = output_path
        if not foreground_available:
            debug_path.parent.mkdir(parents=True, exist_ok=True)
            if output_path.is_file():
                output_path.replace(debug_path)
            artifact_path = debug_path
        measurement = self._ensure_merge_measurement(
            merge,
            artifact_path,
            measurement_path,
            foreground_available=foreground_available,
            unavailable_reason=final_result_reason,
        )
        self._apply_merge_result(
            session,
            merge,
            final_output_path=output_path,
            artifact_path=artifact_path,
            pointcloud_source=pointcloud_source,
            foreground_available=foreground_available,
            final_result_reason=final_result_reason,
        )
        self._atomic_write_text(
            measurement_path,
            json.dumps(measurement, ensure_ascii=False, indent=2) + "\n",
        )
        if session["final_result_available"]:
            latest = self.xtion_dir / FINAL_MERGED_PLY_NAME
            temporary = latest.with_name(f".{latest.stem}.tmp{latest.suffix}")
            temporary.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(output_path, temporary)
            temporary.replace(latest)
        self._write_session(session_dir, session)
        return merge

    def _copy_latest_media(self, capture: dict[str, Any]) -> None:
        pairs = (
            (capture.get("rgb_path"), self.xtion_dir / "xtion_color_1280x1024.png"),
            (capture.get("depth_path"), self.xtion_dir / "xtion_depth_640x480.png"),
        )
        for src, dst in pairs:
            if src:
                try:
                    shutil.copyfile(src, dst)
                except OSError:
                    pass

    def _rt_linkage_supported(self) -> bool:
        return all(
            callable(getattr(self.motion_backend, name, None))
            for name in (
                "start_linkage_scan4",
                "wait_linkage_capture_ready",
                "mark_linkage_capture_done",
                "linkage_status",
            )
        )

    def _validate_capture_token(
        self,
        token: dict[str, Any],
        expected_index: int,
        expected_angle: float,
    ) -> tuple[int, int, float]:
        ready_seq = _strict_int(token, "capture_ready_seq", "capture token")
        capture_index = _strict_int(token, "capture_index", "capture token")
        expected_seq = expected_index + 1
        if ready_seq != expected_seq:
            raise RuntimeError(
                f"RT linkage capture_ready sequence mismatch: expected {expected_seq}, got {ready_seq}"
            )
        if capture_index != expected_index:
            raise RuntimeError(
                f"RT linkage capture_index mismatch: expected {expected_index}, got {capture_index}"
            )
        if "angle_deg" not in token:
            raise RuntimeError("RT linkage capture token missing angle_deg")
        token_angle = _ring_angle_deg(token["angle_deg"])
        expected_ring_angle = _ring_angle_deg(expected_angle)
        angular_error = abs(((token_angle - expected_ring_angle + 180.0) % 360.0) - 180.0)
        if angular_error > 0.001:
            raise RuntimeError(
                f"RT linkage angle mismatch: expected {expected_ring_angle}, got {token_angle}"
            )

        linkage = token.get("linkage")
        if isinstance(linkage, dict):
            if "update_seq" in linkage and (_strict_int(linkage, "update_seq", "snapshot") & 1) != 0:
                raise RuntimeError("RT linkage snapshot update_seq is odd")
            for key, expected in (
                ("capture_ready_seq", ready_seq),
                ("capture_index", capture_index),
                ("task_type", RTPA_LINKAGE_TASK_SCAN4),
                ("task_state", RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE),
            ):
                if key in linkage and _strict_int(linkage, key, "snapshot") != expected:
                    raise RuntimeError(f"RT linkage snapshot {key} does not match capture token")
            if "capture_done_seq" in linkage:
                done_seq = _strict_int(linkage, "capture_done_seq", "snapshot")
                if done_seq != ready_seq - 1:
                    raise RuntimeError(
                        f"RT linkage snapshot sequence invariant failed: ready={ready_seq} done={done_seq}"
                    )
            if "target_turntable_mdeg" in linkage:
                target_angle = _ring_angle_deg(_mdeg_to_deg(linkage["target_turntable_mdeg"]))
                target_error = abs(((target_angle - expected_ring_angle + 180.0) % 360.0) - 180.0)
                if target_error > 0.001:
                    raise RuntimeError("RT linkage snapshot target angle does not match capture token")

        return ready_seq, capture_index, expected_ring_angle

    def _wait_linkage_complete(self, expected_seq: int) -> dict[str, Any]:
        deadline = time.monotonic() + self.linkage_completion_timeout_s
        last_status: dict[str, Any] | None = None
        while time.monotonic() < deadline:
            status = self.motion_backend.linkage_status()
            if not isinstance(status, dict):
                raise RuntimeError("RT linkage status is not a mapping")
            last_status = status
            if status.get("available") is False:
                raise RuntimeError(str(status.get("error") or "RT linkage status unavailable"))

            task_type = _strict_int(status, "task_type", "completion status")
            task_state = _strict_int(status, "task_state", "completion status")
            capture_index = _strict_int(status, "capture_index", "completion status")
            ready_seq = _strict_int(status, "capture_ready_seq", "completion status")
            done_seq = _strict_int(status, "capture_done_seq", "completion status")
            if "update_seq" in status and (_strict_int(status, "update_seq", "completion status") & 1) != 0:
                raise RuntimeError("RT linkage completion snapshot update_seq is odd")
            if not (0 <= done_seq <= ready_seq <= len(SCAN_ANGLES)):
                raise RuntimeError(
                    f"RT linkage completion sequence invariant failed: ready={ready_seq} done={done_seq}"
                )
            if task_state in {RTPA_LINKAGE_STATE_FAULT, RTPA_LINKAGE_STATE_ABORTED}:
                raise RuntimeError(
                    f"RT linkage failed in terminal state {task_state}: ready={ready_seq} done={done_seq}"
                )
            if task_state == RTPA_LINKAGE_STATE_DONE:
                if (
                    task_type == RTPA_LINKAGE_TASK_NONE
                    and capture_index == len(SCAN_ANGLES)
                    and ready_seq == expected_seq
                    and done_seq == expected_seq
                ):
                    return status
                raise RuntimeError(
                    "RT linkage DONE snapshot invariant failed: "
                    f"task_type={task_type} index={capture_index} ready={ready_seq} done={done_seq}"
                )
            waiting_for_publish = (
                task_state == RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE
                and done_seq in {expected_seq - 1, expected_seq}
            )
            advancing_to_done = (
                task_state == RTPA_LINKAGE_STATE_NEXT_STEP
                and done_seq == expected_seq
            )
            if (
                task_type != RTPA_LINKAGE_TASK_SCAN4
                or capture_index != len(SCAN_ANGLES) - 1
                or ready_seq != expected_seq
                or not (waiting_for_publish or advancing_to_done)
            ):
                raise RuntimeError(
                    "RT linkage completion snapshot invariant failed: "
                    f"task_type={task_type} state={task_state} index={capture_index} "
                    f"ready={ready_seq} done={done_seq}"
                )
            self.sleep_func(LINKAGE_COMPLETION_POLL_S)

        raise TimeoutError(
            _format_linkage_failure(
                {"error": "RT linkage completion timeout", "linkage": last_status or {}},
                "RT linkage completion timeout",
            )
        )

    def _scan_four_angles_rt_linkage(self, session_dir: Path, session: dict[str, Any]) -> dict[str, Any]:
        linkage_active = False
        start = self.motion_backend.start_linkage_scan4()
        if isinstance(start, dict) and start.get("ok") is False:
            raise RuntimeError(str(start.get("error", "RT linkage scan start failed")))
        linkage_active = True

        session["motion_mode"] = "rt-linkage"
        session["linkage_start"] = start if isinstance(start, dict) else {"ok": True}
        self._write_session(session_dir, session)

        try:
            captures: list[dict[str, Any]] = []
            last_ready_seq = 0
            for fallback_index, fallback_angle in enumerate(SCAN_ANGLES):
                self._set_state(step="wait-rt-capture-ready", angle_deg=fallback_angle)
                token = self.motion_backend.wait_linkage_capture_ready(
                    last_ready_seq,
                    timeout_s=self.linkage_capture_timeout_s,
                )
                if not isinstance(token, dict) or token.get("ok") is False:
                    raise RuntimeError(_format_linkage_failure(token, "RT linkage capture_ready timeout"))

                ready_seq, capture_index, angle = self._validate_capture_token(
                    token,
                    fallback_index,
                    fallback_angle,
                )
                if ready_seq != last_ready_seq + 1:
                    raise RuntimeError(
                        f"RT linkage capture_ready sequence did not advance by one: "
                        f"last={last_ready_seq} ready={ready_seq}"
                    )
                last_ready_seq = ready_seq

                self._set_state(step="capture", angle_deg=angle)
                suffix = f"{int(round(angle)):03d}"
                rgb_path = session_dir / f"rgb_{suffix}.png"
                depth_path = session_dir / f"depth_{suffix}.png"
                depth_raw_path = session_dir / f"depth_raw_{suffix}.tiff"
                ply_path = session_dir / f"capture_{suffix}.ply"
                existing_paths = [
                    path
                    for path in (rgb_path, depth_path, depth_raw_path, ply_path)
                    if path.exists()
                ]
                if existing_paths:
                    raise RuntimeError(f"capture output already exists: {existing_paths[0]}")
                stats, evidence = self._capture_frame_set(
                    angle_deg=angle,
                    rgb_path=rgb_path,
                    depth_path=depth_path,
                    depth_raw_path=depth_raw_path,
                    ply_path=ply_path,
                )
                capture = {
                    "angle_deg": angle,
                    "capture_index": capture_index,
                    "rgb_path": str(rgb_path),
                    "depth_path": str(depth_path),
                    "depth_raw_path": str(depth_raw_path),
                    "ply_path": str(ply_path),
                    "stats": stats,
                    "motion": evidence["motion_after"],
                    "linkage": token,
                    "captured_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                    **evidence,
                }
                zero_actual = captures[0]["actual_angle_deg"] if captures else None
                self._record_capture_registration(capture, zero_actual_deg=zero_actual)
                capture["capture_done"] = {
                    "state": "pending",
                    "capture_ready_seq": ready_seq,
                }
                captures.append(capture)
                session["captures"] = captures
                session["linkage_checkpoint"] = {
                    "state": "capture_persisted",
                    "capture_index": capture_index,
                    "capture_ready_seq": ready_seq,
                    "capture_done_seq": ready_seq - 1,
                }
                self._write_session(session_dir, session)

                done = self.motion_backend.mark_linkage_capture_done(ready_seq)
                if not isinstance(done, dict) or done.get("ok") is False:
                    raise RuntimeError(_format_linkage_failure(done, "RT linkage capture_done failed"))
                if "capture_done_seq" in done:
                    ack_seq = _strict_int(done, "capture_done_seq", "capture_done ACK")
                    if ack_seq != ready_seq:
                        raise RuntimeError(
                            f"RT linkage capture_done ACK mismatch: expected {ready_seq}, got {ack_seq}"
                        )
                capture["capture_done"] = done
                session["linkage_checkpoint"] = {
                    "state": "capture_acked",
                    "capture_index": capture_index,
                    "capture_ready_seq": ready_seq,
                    "capture_done_seq": ready_seq,
                }
                self._write_session(session_dir, session)
                self._copy_latest_media(capture)
            self._set_state(step="wait-rt-complete", angle_deg=None)
            complete_status = self._wait_linkage_complete(last_ready_seq)
            session["linkage_complete"] = complete_status
            self._write_session(session_dir, session)
            linkage_active = False
        except Exception:
            if linkage_active:
                abort_linkage = getattr(self.motion_backend, "abort_linkage", None)
                if callable(abort_linkage):
                    try:
                        abort_result = abort_linkage()
                    except Exception as abort_exc:
                        abort_result = {"ok": False, "error": str(abort_exc)}
                    session["linkage_abort"] = abort_result
                    self._write_session(session_dir, session)
            raise

        self._set_state(step="merge", angle_deg=None)
        merge = self._merge_and_apply(session_dir, session)
        session["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        self._write_session(session_dir, session)

        final_available = bool(session.get("final_result_available"))
        self._set_state(
            busy=False,
            state="complete" if final_available else "unavailable",
            step="done" if final_available else "diagnostic-only",
            angle_deg=None,
            session_dir=str(session_dir),
        )
        return {
            "ok": final_available,
            "state": session.get("result_state", "ready" if final_available else "diagnostic_only"),
            "error": "" if final_available else str(
                session.get("final_result_reason") or "geometry measurement unavailable"
            ),
            "session_dir": str(session_dir),
            "captures": [capture["angle_deg"] for capture in captures],
            "merged_ply": session["merged_ply"],
            "debug_ply": session.get("debug_ply", ""),
            "final_result_available": final_available,
            "merge": merge,
            "motion_mode": "rt-linkage",
        }

    def scan_four_angles(self) -> dict[str, Any]:
        with self._lock:
            if self._busy:
                return {"ok": False, "error": "four-angle capture already running", "capture": self.status()}
            self._busy = True
            self._set_state(busy=True, state="running", step="start", angle_deg=None, error="")
        session_dir: Path | None = None
        session: dict[str, Any] = {}
        try:
            session_dir = self._new_session_dir()
            self.current_session_dir = session_dir
            session = self._empty_session(session_dir)
            self._write_session(session_dir, session)
            if self.require_calibration:
                calibration = self._load_calibration()
                session["calibration_snapshot"] = calibration_snapshot(calibration)
                session["turntable_roi"] = {
                    "axis_point_mm": list(calibration.axis.point_mm),
                    "axis_direction": list(calibration.axis.direction),
                    "angle_sign": int(calibration.axis.angle_sign),
                    "diameter_mm": calibration.roi.diameter_mm,
                    "effective_radius_mm": calibration.roi.effective_radius_mm,
                    "min_height_mm": calibration.roi.min_height_mm,
                    "max_height_mm": calibration.roi.max_height_mm,
                }
                self._write_session(session_dir, session)
                self._prepare_calibrated_pose(calibration)
            if self._rt_linkage_supported():
                return self._scan_four_angles_rt_linkage(session_dir, session)

            self._set_state(step="software-zero", session_dir=str(session_dir))
            zero_result = self._software_zero_turntable()
            if isinstance(zero_result, dict) and zero_result.get("ok") is False:
                raise RuntimeError("; ".join(str(x) for x in zero_result.get("errors", []) or [zero_result.get("error", "turntable zero failed")]))

            captures: list[dict[str, Any]] = []
            for index, angle in enumerate(SCAN_ANGLES):
                if index > 0:
                    self._set_state(step="move-turntable", angle_deg=angle)
                    self._move_turntable_90()
                    self.sleep_func(0.3)
                    self._wait_turntable_stopped()
                    self.sleep_func(self.turntable_settle_s)

                self._set_state(step="capture", angle_deg=angle)
                suffix = f"{int(angle):03d}"
                rgb_path = session_dir / f"rgb_{suffix}.png"
                depth_path = session_dir / f"depth_{suffix}.png"
                depth_raw_path = session_dir / f"depth_raw_{suffix}.tiff"
                ply_path = session_dir / f"capture_{suffix}.ply"
                stats, evidence = self._capture_frame_set(
                    angle_deg=angle,
                    rgb_path=rgb_path,
                    depth_path=depth_path,
                    depth_raw_path=depth_raw_path,
                    ply_path=ply_path,
                )
                capture = {
                    "angle_deg": angle,
                    "rgb_path": str(rgb_path),
                    "depth_path": str(depth_path),
                    "depth_raw_path": str(depth_raw_path),
                    "ply_path": str(ply_path),
                    "stats": stats,
                    "motion": evidence["motion_after"],
                    "captured_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                    **evidence,
                }
                zero_actual = captures[0]["actual_angle_deg"] if captures else None
                self._record_capture_registration(capture, zero_actual_deg=zero_actual)
                captures.append(capture)
                session["captures"] = captures
                self._write_session(session_dir, session)
                self._copy_latest_media(capture)

            self._set_state(step="merge", angle_deg=None)
            merge = self._merge_and_apply(session_dir, session)
            session["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self._write_session(session_dir, session)

            final_available = bool(session.get("final_result_available"))
            self._set_state(
                busy=False,
                state="complete" if final_available else "unavailable",
                step="done" if final_available else "diagnostic-only",
                angle_deg=None,
                session_dir=str(session_dir),
            )
            return {
                "ok": True,
                "state": session.get("result_state", "ready" if final_available else "diagnostic_only"),
                "session_dir": str(session_dir),
                "captures": [capture["angle_deg"] for capture in captures],
                "merged_ply": session["merged_ply"],
                "debug_ply": session.get("debug_ply", ""),
                "final_result_available": final_available,
                "merge": merge,
            }
        except Exception as exc:
            session_dir_text = str(session_dir) if session_dir is not None else ""
            if session_dir is not None and session:
                session["error"] = str(exc)
                session["failed_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
                try:
                    self._write_session(session_dir, session)
                except Exception as persist_exc:
                    session["persistence_error"] = str(persist_exc)
            self._set_state(
                busy=False,
                state="error",
                step="failed",
                angle_deg=None,
                error=str(exc),
                session_dir=session_dir_text,
            )
            return {"ok": False, "error": str(exc), "session_dir": session_dir_text}
        finally:
            with self._lock:
                self._busy = False
                self._state["busy"] = False

    def merge_current_session(self) -> dict[str, Any]:
        with self._lock:
            if self._busy:
                return {"ok": False, "error": "four-angle capture already running", "capture": self.status()}
            session_dir = self.current_session_dir or self._latest_session_dir()
            if session_dir is None:
                return {"ok": False, "error": "no capture session available"}
            self._busy = True
            self._set_state(busy=True, state="running", step="merge", session_dir=str(session_dir), error="")
        try:
            session = self._read_session(session_dir)
            legacy_measurement = self._persist_legacy_measurement_unavailable(session_dir, session)
            if legacy_measurement is not None:
                self._set_state(
                    busy=False,
                    state="unavailable",
                    step="merge-unavailable",
                    session_dir=str(session_dir),
                )
                return {
                    "ok": False,
                    "state": "unavailable",
                    "session_dir": str(session_dir),
                    "merged_ply": session["merged_ply"],
                    "debug_ply": session.get("debug_ply", ""),
                    "final_result_available": False,
                    "measurement": legacy_measurement,
                    "merge": session["merge"],
                }
            merge = self._merge_and_apply(session_dir, session)
            final_available = bool(session.get("final_result_available"))
            self._set_state(
                busy=False,
                state="complete" if final_available else "unavailable",
                step="merge-done" if final_available else "merge-diagnostic-only",
                session_dir=str(session_dir),
            )
            return {
                "ok": True,
                "state": session.get("result_state", "ready" if final_available else "diagnostic_only"),
                "session_dir": str(session_dir),
                "merged_ply": session["merged_ply"],
                "debug_ply": session.get("debug_ply", ""),
                "final_result_available": final_available,
                "merge": merge,
            }
        except Exception as exc:
            try:
                session.pop("measurement", None)
                session["merged_ply"] = ""
                session["merge"] = {}
                session["error"] = str(exc)
                self._write_session(session_dir, session)
            except Exception:
                pass
            self._set_state(busy=False, state="error", step="merge-failed", error=str(exc), session_dir=str(session_dir))
            return {"ok": False, "error": str(exc), "session_dir": str(session_dir)}
        finally:
            with self._lock:
                self._busy = False
                self._state["busy"] = False

    def merge_session(self, session_id: str) -> dict[str, Any]:
        candidate = str(session_id or "").strip()
        if not candidate or candidate in {".", ".."} or Path(candidate).name != candidate:
            return {"ok": False, "error": "invalid session_id"}
        session_dir = (self.sessions_dir / candidate).resolve()
        sessions_root = self.sessions_dir.resolve()
        if session_dir.parent != sessions_root:
            return {"ok": False, "error": "invalid session_id"}
        if not (session_dir / "session.json").is_file():
            return {"ok": False, "error": "session not found", "session_id": candidate}
        with self._lock:
            if self._busy:
                return {"ok": False, "error": "four-angle capture already running", "capture": self.status()}
            self.current_session_dir = session_dir
        return self.merge_current_session()

    def _latest_session_dir(self) -> Path | None:
        if not self.sessions_dir.exists():
            return None
        candidates = [path for path in self.sessions_dir.iterdir() if (path / "session.json").exists()]
        if not candidates:
            return None
        return max(candidates, key=lambda path: path.stat().st_mtime)
