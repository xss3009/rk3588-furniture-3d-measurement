#!/usr/bin/env python3
"""Four-angle Xtion capture session orchestration."""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict

from turntable_calibration import (
    TurntableROI,
    evaluate_pose_tolerance,
    load_turntable_roi,
    validate_pose_tolerance,
)

SCAN_ANGLES = (0.0, 90.0, 180.0, 270.0)
HEIGHT_LIMIT_MM = (0.0, 399.0)
TURNTABLE_RELATIVE_LIMIT_DEG = (-90.0, 90.0)
DEFAULT_LINKAGE_CAPTURE_TIMEOUT_S = 120.0
DEFAULT_LINKAGE_COMPLETION_TIMEOUT_S = 10.0
LINKAGE_COMPLETION_POLL_S = 0.05
CAPTURE_OPEN_RETRY_LIMIT = 3
CAPTURE_OPEN_RETRY_DELAY_S = 2.0
CAPTURE_OPEN_RETRY_MARKERS = (
    "failed to send a usb control request",
    "could not open",
    "no devices found",
    "deviceopen",
)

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
    try:
        return round(float(value) / 1000.0, 3)
    except (TypeError, ValueError):
        return 0.0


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
        angle_deg = _mdeg_to_deg(linkage.get("target_turntable_mdeg", 0))
    return (
        f"{message}: ready_seq={ready_seq} done_seq={done_seq}"
        f" task_state={task_state} capture_index={capture_index} angle_deg={angle_deg}"
    )


def _is_transient_capture_open_error(detail: str) -> bool:
    normalized = detail.lower()
    return any(marker in normalized for marker in CAPTURE_OPEN_RETRY_MARKERS)


def timestamp_id() -> str:
    return time.strftime("%Y%m%d_%H%M%S")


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
            "merge": {},
            "npu": {
                "enabled": False,
                "reserved_for": "RKNN foreground segmentation/status recognition",
                "preprocess_backend": "opencv",
            },
        }

    def _write_session(self, session_dir: Path, session: dict[str, Any]) -> None:
        (session_dir / "session.json").write_text(
            json.dumps(session, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        rows = [self._manifest_record(session, capture, index) for index, capture in enumerate(session.get("captures", []))]
        (session_dir / "manifest.jsonl").write_text(
            "".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows),
            encoding="utf-8",
        )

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

    def _validate_merge_session(self, session_dir: Path, calibration: TurntableROI) -> None:
        try:
            session = self._read_session(session_dir)
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(f"cannot read production capture session: {exc}") from exc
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
        calibration = load_turntable_roi(self.calibration_path)
        self._validate_merge_session(session_dir, calibration)
        script = self.xtion_dir / "turntable_scan.py"
        if not script.exists():
            script = Path(__file__).resolve().with_name("turntable_scan.py")
        captures = [f"{int(angle)}={session_dir / f'capture_{int(angle):03d}.ply'}" for angle in SCAN_ANGLES]
        command = ["python3", str(script)]
        for capture in captures:
            command.extend(["--capture", capture])
        command.extend(["--turntable-roi", str(self.calibration_path), "--output", str(output_path)])
        completed = subprocess.run(
            command,
            cwd=str(self.xtion_dir),
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=120.0,
        )
        if completed.returncode != 0:
            raise RuntimeError(completed.stdout.strip() or f"turntable_scan failed: {completed.returncode}")
        return {"ok": True, "output": str(output_path), "log": completed.stdout[-4000:]}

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
                done = self.motion_backend.mark_linkage_capture_done(ready_seq)
                capture["capture_done"] = done if isinstance(done, dict) else {"ok": True}
                if not isinstance(done, dict) or done.get("ok") is False:
                    raise RuntimeError(_format_linkage_failure(done, "RT linkage capture_done failed"))
                if "capture_done_seq" in done:
                    ack_seq = _strict_int(done, "capture_done_seq", "capture_done ACK")
                    if ack_seq != ready_seq:
                        raise RuntimeError(
                            f"RT linkage capture_done ACK mismatch: expected {ready_seq}, got {ack_seq}"
                        )
                captures.append(capture)
                session["captures"] = captures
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
        merge = self.merge_func(session_dir, self.xtion_dir / "merged_turntable.ply")
        session["merged_ply"] = str(self.xtion_dir / "merged_turntable.ply")
        session["merge"] = merge
        session["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        self._write_session(session_dir, session)

        self._set_state(busy=False, state="complete", step="done", angle_deg=None, session_dir=str(session_dir))
        return {
            "ok": True,
            "session_dir": str(session_dir),
            "captures": [capture["angle_deg"] for capture in captures],
            "merged_ply": session["merged_ply"],
            "merge": merge,
            "motion_mode": "rt-linkage",
        }

    def scan_four_angles(self) -> dict[str, Any]:
        with self._lock:
            if self._busy:
                return {"ok": False, "error": "four-angle capture already running", "capture": self.status()}
            self._busy = True
            self._set_state(busy=True, state="running", step="start", angle_deg=None, error="")
        session_dir = self._new_session_dir()
        self.current_session_dir = session_dir
        session = self._empty_session(session_dir)
        self._write_session(session_dir, session)

        try:
            if self.require_calibration:
                calibration = self._load_calibration()
                session["turntable_roi"] = {
                    "axis_point_mm": list(calibration.axis.point_mm),
                    "axis_direction": list(calibration.axis.direction),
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
                captures.append(capture)
                session["captures"] = captures
                self._write_session(session_dir, session)
                self._copy_latest_media(capture)

            self._set_state(step="merge", angle_deg=None)
            merge = self.merge_func(session_dir, self.xtion_dir / "merged_turntable.ply")
            session["merged_ply"] = str(self.xtion_dir / "merged_turntable.ply")
            session["merge"] = merge
            session["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self._write_session(session_dir, session)

            self._set_state(busy=False, state="complete", step="done", angle_deg=None, session_dir=str(session_dir))
            return {
                "ok": True,
                "session_dir": str(session_dir),
                "captures": [capture["angle_deg"] for capture in captures],
                "merged_ply": session["merged_ply"],
                "merge": merge,
            }
        except Exception as exc:
            session["error"] = str(exc)
            session["failed_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self._write_session(session_dir, session)
            self._set_state(busy=False, state="error", step="failed", angle_deg=None, error=str(exc), session_dir=str(session_dir))
            return {"ok": False, "error": str(exc), "session_dir": str(session_dir)}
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
            merge = self.merge_func(session_dir, self.xtion_dir / "merged_turntable.ply")
            session["merged_ply"] = str(self.xtion_dir / "merged_turntable.ply")
            session["merge"] = merge
            self._write_session(session_dir, session)
            self._set_state(busy=False, state="complete", step="merge-done", session_dir=str(session_dir))
            return {"ok": True, "session_dir": str(session_dir), "merged_ply": session["merged_ply"], "merge": merge}
        except Exception as exc:
            self._set_state(busy=False, state="error", step="merge-failed", error=str(exc), session_dir=str(session_dir))
            return {"ok": False, "error": str(exc), "session_dir": str(session_dir)}
        finally:
            with self._lock:
                self._busy = False
                self._state["busy"] = False

    def _latest_session_dir(self) -> Path | None:
        if not self.sessions_dir.exists():
            return None
        candidates = [path for path in self.sessions_dir.iterdir() if (path / "session.json").exists()]
        if not candidates:
            return None
        return max(candidates, key=lambda path: path.stat().st_mtime)
