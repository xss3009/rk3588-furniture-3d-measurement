#!/usr/bin/env python3
"""Repeatable, fail-closed motion acceptance over the dashboard HTTP API."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import platform
import sys
import time
import urllib.error
import urllib.request
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence, TextIO


DEFAULT_BASE_URL = "http://192.168.3.156:8088"
EXECUTION_CONFIRMATION = "I_CONFIRM_BOARD_MOTION_RANGE_AND_ESTOP_READY"
AXES = ("turntable", "height", "pan", "tilt")
STEPPER_AXES = {"turntable", "height"}
PHYSICAL_LIMITS = {
    "turntable": (-180.0, 180.0),
    "height": (0.0, 399.0),
    "pan": (-180.0, 180.0),
    "tilt": (-180.0, 180.0),
}
TOLERANCES = {"turntable": 0.3, "height": 0.1, "pan": 0.5, "tilt": 0.5}
LOW_HEIGHT_GUARD_MAX_MM = 20.0
LOW_HEIGHT_TILT_SAFE_FEEDBACK_MAX_DEG = 1.0
MODE_AXES = {
    "height": ("height",),
    "turntable": ("turntable",),
    "pan-tilt": ("pan", "tilt"),
    "collision": ("height", "pan", "tilt"),
    "scan4": AXES,
}
TERMINAL_CAPTURE_STATES = {"complete", "completed", "done", "ready", "captured"}
FAILED_CAPTURE_STATES = {"error", "failed", "failure", "unavailable"}


class ConfigurationError(ValueError):
    pass


class AcceptanceAbort(RuntimeError):
    pass


@dataclass(frozen=True)
class AxisRange:
    low: float
    high: float

    def contains(self, value: float, tolerance: float = 0.0) -> bool:
        margin = max(0.0, float(tolerance))
        return self.low - margin <= float(value) <= self.high + margin


@dataclass
class Config:
    mode: str = "preflight"
    execute: bool = False
    confirmation: str = ""
    axes: tuple[str, ...] = ()
    ranges: dict[str, AxisRange] = field(default_factory=dict)
    base_url: str = DEFAULT_BASE_URL
    output: Optional[Path] = None
    http_timeout: float = 3.0
    poll_interval: float = 0.5
    timeout: float = 60.0
    scan_timeout: float = 360.0


@dataclass(frozen=True)
class Step:
    action: str
    axis: str = ""
    target: Optional[float] = None
    expect_reject: bool = False
    round_index: int = 0
    label: str = ""


@dataclass(frozen=True)
class PreflightResult:
    ok: bool
    failures: tuple[str, ...]


@dataclass(frozen=True)
class ActionDecision:
    ok: bool
    rejected: bool
    reason: str


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _finite_number(value: Any, path: str) -> float:
    if isinstance(value, bool):
        raise AcceptanceAbort(f"{path} is not numeric")
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise AcceptanceAbort(f"{path} is not numeric") from exc
    if not math.isfinite(result):
        raise AcceptanceAbort(f"{path} is not finite")
    return result


def _integer(value: Any, path: str) -> int:
    if isinstance(value, bool):
        raise AcceptanceAbort(f"{path} is not an integer")
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise AcceptanceAbort(f"{path} is not an integer") from exc


def _mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise AcceptanceAbort(f"{path} is missing or not an object")
    return value


def parse_axis_range(text: str) -> tuple[str, AxisRange]:
    parts = str(text).split(":")
    if len(parts) != 3:
        raise ConfigurationError("range must use axis:min:max")
    axis = parts[0].strip().lower()
    if axis not in AXES:
        raise ConfigurationError(f"unknown range axis: {axis or '<empty>'}")
    try:
        low = float(parts[1])
        high = float(parts[2])
    except ValueError as exc:
        raise ConfigurationError(f"range for {axis} must be numeric") from exc
    if not math.isfinite(low) or not math.isfinite(high):
        raise ConfigurationError(f"range for {axis} must be finite")
    if low > high:
        raise ConfigurationError(f"range for {axis} is reversed")
    physical_low, physical_high = PHYSICAL_LIMITS[axis]
    if low < physical_low or high > physical_high:
        raise ConfigurationError(
            f"range for {axis} [{low:g}, {high:g}] exceeds physical envelope "
            f"[{physical_low:g}, {physical_high:g}]"
        )
    return axis, AxisRange(low, high)


def _normalize_axes(values: Sequence[str]) -> tuple[str, ...]:
    axes: list[str] = []
    for value in values:
        for item in str(value).split(","):
            axis = item.strip().lower()
            if not axis:
                continue
            if axis not in AXES:
                raise ConfigurationError(f"unknown axis: {axis}")
            if axis in axes:
                raise ConfigurationError(f"duplicate axis: {axis}")
            axes.append(axis)
    return tuple(axes)


def validate_config(config: Config) -> Config:
    if config.mode not in {"preflight", *MODE_AXES}:
        raise ConfigurationError(f"unknown mode: {config.mode}")
    if config.http_timeout <= 0 or config.poll_interval <= 0 or config.timeout <= 0 or config.scan_timeout <= 0:
        raise ConfigurationError("timeouts and poll interval must be positive")
    if config.mode == "preflight":
        if config.execute:
            raise ConfigurationError("preflight is read-only and does not accept --execute")
        if set(config.axes) != set(config.ranges):
            raise ConfigurationError("preflight axes and range declarations must match")
        return config

    required = MODE_AXES[config.mode]
    if set(config.axes) != set(required) or len(config.axes) != len(required):
        raise ConfigurationError(
            f"{config.mode} requires explicit axes: {','.join(required)}"
        )
    if set(config.ranges) != set(required):
        raise ConfigurationError(
            f"{config.mode} requires exactly one range for each declared axis"
        )
    if config.execute and config.confirmation != EXECUTION_CONFIRMATION:
        raise ConfigurationError(
            f"execution confirmation must exactly equal {EXECUTION_CONFIRMATION}"
        )

    if config.mode == "collision":
        height = config.ranges["height"]
        pan = config.ranges["pan"]
        tilt = config.ranges["tilt"]
        if not (height.low <= 20.0 < height.high):
            raise ConfigurationError("collision height range must cross the 20 mm guard boundary")
        if not (tilt.low < 0.0 <= tilt.high and tilt.high >= 65.0):
            raise ConfigurationError("collision tilt range must include negative, zero, and at least 65 deg")
        if not pan.contains(0.0) or max(abs(pan.low), abs(pan.high)) <= 1.0:
            raise ConfigurationError("collision pan range must include zero and a target outside +/-1 deg")
    return config


def parse_args(argv: Optional[Sequence[str]] = None) -> Config:
    parser = argparse.ArgumentParser(
        description="Fail-closed board motion acceptance; defaults to read-only preflight."
    )
    parser.add_argument(
        "--mode",
        choices=("preflight", "height", "turntable", "pan-tilt", "collision", "scan4"),
        default="preflight",
    )
    parser.add_argument("--base-url", default=DEFAULT_BASE_URL)
    parser.add_argument("--execute", action="store_true", help="allow POST /api/action")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--axes", nargs="+", default=())
    parser.add_argument("--range", dest="range_specs", action="append", default=[])
    parser.add_argument("--output", type=Path)
    parser.add_argument("--http-timeout", type=float, default=3.0)
    parser.add_argument("--poll", type=float, default=0.5)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--scan-timeout", type=float, default=360.0)
    args = parser.parse_args(argv)

    axes = _normalize_axes(args.axes)
    ranges: dict[str, AxisRange] = {}
    for text in args.range_specs:
        axis, axis_range = parse_axis_range(text)
        if axis in ranges:
            raise ConfigurationError(f"duplicate range for {axis}")
        ranges[axis] = axis_range
    config = Config(
        mode=args.mode,
        execute=bool(args.execute),
        confirmation=str(args.confirm),
        axes=axes,
        ranges=ranges,
        base_url=str(args.base_url).rstrip("/"),
        output=args.output,
        http_timeout=float(args.http_timeout),
        poll_interval=float(args.poll),
        timeout=float(args.timeout),
        scan_timeout=float(args.scan_timeout),
    )
    return validate_config(config)


def _three_point_targets(axis_range: AxisRange) -> list[float]:
    if math.isclose(axis_range.low, axis_range.high, abs_tol=1e-12):
        return [axis_range.low]
    center = 0.0 if axis_range.contains(0.0) else (axis_range.low + axis_range.high) / 2.0
    values = [axis_range.low, axis_range.high, center]
    result: list[float] = []
    for value in values:
        if not result or not math.isclose(value, result[-1], abs_tol=1e-12):
            result.append(value)
    return result


def build_plan(config: Config) -> list[Step]:
    validate_config(config)
    if config.mode == "preflight":
        return []
    if config.mode in {"height", "turntable"}:
        axis = config.mode
        axis_range = config.ranges[axis]
        targets = [axis_range.low] if math.isclose(axis_range.low, axis_range.high) else [
            axis_range.low,
            axis_range.high,
            axis_range.low,
        ]
        return [
            Step("apply-control", axis, target, label=f"{axis} target {target:g}")
            for target in targets
        ]
    if config.mode == "pan-tilt":
        return [
            Step("apply-control", axis, target, label=f"{axis} target {target:g}")
            for axis in ("pan", "tilt")
            for target in _three_point_targets(config.ranges[axis])
        ]
    if config.mode == "collision":
        height = config.ranges["height"]
        pan = config.ranges["pan"]
        tilt = config.ranges["tilt"]
        unsafe_pan = pan.low if abs(pan.low) >= abs(pan.high) else pan.high
        return [
            Step("apply-control", "height", height.high, label="leave low-height guard zone"),
            Step("apply-control", "pan", 0.0, label="center pan"),
            Step("apply-control", "tilt", tilt.low, label="negative tilt above low zone"),
            Step("apply-control", "height", height.low, True, label="reject low height with negative tilt"),
            Step("apply-control", "tilt", 5.0, label="restore positive safe tilt before descent"),
            Step("apply-control", "height", height.low, label="enter low-height guard zone"),
            Step("apply-control", "tilt", tilt.low, True, label="reject negative tilt at low height"),
            Step("apply-control", "height", height.high, label="leave low-height guard zone"),
            Step("apply-control", "tilt", tilt.high, label="enter high-tilt pan guard"),
            Step("apply-control", "pan", unsafe_pan, True, label="reject pan outside high-tilt center"),
            Step("apply-control", "tilt", 0.0, label="restore tilt neutral"),
            Step("apply-control", "pan", 0.0, label="restore pan center"),
        ]
    if config.mode == "scan4":
        return [
            Step("scan-4", round_index=index, label=f"scan4 round {index}")
            for index in range(1, 4)
        ]
    raise ConfigurationError(f"no plan for mode: {config.mode}")


def _axis_error(axis: str, actual: float, target: float) -> float:
    error = float(actual) - float(target)
    if axis == "turntable":
        error = ((error + 180.0) % 360.0) - 180.0
    return error


def _axis_evidence(status: Mapping[str, Any], axis: str) -> dict[str, Any]:
    motion = _mapping(status.get("motion"), "motion")
    raw = _mapping(motion.get(axis), f"motion.{axis}")
    target = _finite_number(raw.get("target"), f"motion.{axis}.target")
    actual = _finite_number(raw.get("actual"), f"motion.{axis}.actual")
    reported_error = raw.get("error")
    try:
        error = _finite_number(reported_error, f"motion.{axis}.error")
    except AcceptanceAbort:
        error = _axis_error(axis, actual, target)
    return {
        "target": target,
        "actual": actual,
        "error": error,
        "moving": bool(raw.get("moving", raw.get("is_moving", False)) or raw.get("homing", False)),
        "homing": bool(raw.get("homing", False)),
        "fault": bool(raw.get("fault", False) or raw.get("fault_latched", False)),
        "enabled": raw.get("enabled"),
        "zero_valid": raw.get("zero_valid"),
        "command_seq": raw.get("command_seq"),
        "command_ack": raw.get("command_ack"),
        "can_error_count": raw.get("can_error_count"),
        "mks_status": raw.get("mks_status"),
        "position_warning": bool(raw.get("position_warning", False)),
        "target_confirm_pending": bool(raw.get("target_confirm_pending", False)),
        "target_confirm_reason": raw.get("target_confirm_reason", ""),
        "node_id": raw.get("node_id"),
        "last_result": raw.get("last_result"),
        "last_error": raw.get("last_error"),
        "unit": raw.get("unit", ""),
    }


def _camera_frames(status: Mapping[str, Any]) -> dict[str, Any]:
    vision = status.get("vision") if isinstance(status.get("vision"), Mapping) else {}
    camera = vision.get("camera_status") if isinstance(vision.get("camera_status"), Mapping) else {}
    raw = camera.get("raw") if isinstance(camera.get("raw"), Mapping) else {}
    rgb = camera.get("rgb") if isinstance(camera.get("rgb"), Mapping) else {}
    depth = camera.get("depth") if isinstance(camera.get("depth"), Mapping) else {}
    return {
        "rgb": rgb.get("frame_count", raw.get("frame_count")),
        "depth": depth.get("frame_count", raw.get("depth_frame_count")),
        "rgb_live": bool(camera.get("rgb_live", rgb.get("live", False))),
        "depth_live": bool(camera.get("depth_live", depth.get("live", False))),
        "state": camera.get("state", ""),
    }


def extract_evidence(status: Mapping[str, Any]) -> dict[str, Any]:
    rtthread = _mapping(status.get("rtthread"), "rtthread")
    runtime = _mapping(rtthread.get("runtime"), "rtthread.runtime")
    linkage = status.get("linkage") if isinstance(status.get("linkage"), Mapping) else {}
    vision = status.get("vision") if isinstance(status.get("vision"), Mapping) else {}
    capture = vision.get("capture") if isinstance(vision.get("capture"), Mapping) else {}
    token_fields = (
        "update_seq",
        "task_type",
        "task_state",
        "capture_index",
        "capture_ready_seq",
        "capture_done_seq",
        "target_turntable_mdeg",
        "actual_turntable_mdeg",
        "actual_height_um",
        "actual_pan_mdeg",
        "actual_tilt_mdeg",
        "moving_flags",
        "stable_flags",
        "fault_flags",
        "block_reason",
        "abort_requested",
    )
    return {
        "time": status.get("time", ""),
        "heartbeat": _integer(runtime.get("heartbeat"), "rtthread.runtime.heartbeat"),
        "axes": {axis: _axis_evidence(status, axis) for axis in AXES},
        "linkage_token": {key: linkage.get(key) for key in token_fields if key in linkage},
        "linkage_busy": bool(linkage.get("busy", False)),
        "camera_frames": _camera_frames(status),
        "capture": {
            "busy": bool(capture.get("busy", False)),
            "state": capture.get("state", ""),
            "step": capture.get("step", ""),
            "angle_deg": capture.get("angle_deg"),
            "session_dir": capture.get("session_dir", ""),
            "error": capture.get("error", ""),
        },
    }


def _heartbeat_advanced(first: int, second: int) -> bool:
    delta = (int(second) - int(first)) & 0xFFFFFFFF
    return 0 < delta < 0x80000000


def _emergency_stop(status: Mapping[str, Any]) -> tuple[bool, bool]:
    keys = ("emergency_stop", "emergency_stop_active", "estop", "e_stop", "stop_active")
    present = False
    active = False
    safety = status.get("safety") if isinstance(status.get("safety"), Mapping) else {}
    for key in keys:
        if key in safety:
            present = True
            active = active or bool(safety.get(key))
    motion = status.get("motion") if isinstance(status.get("motion"), Mapping) else {}
    for axis in AXES:
        raw = motion.get(axis) if isinstance(motion.get(axis), Mapping) else {}
        for key in keys:
            if key in raw:
                present = True
                active = active or bool(raw.get(key))
    return present, active


def _background_busy(status: Mapping[str, Any]) -> bool:
    background = status.get("background_action")
    if not isinstance(background, Mapping):
        return False
    state = str(background.get("state") or "").strip().lower()
    return bool(background.get("busy", False)) or state in {"running", "pending", "busy"}


def _background_failure(status: Mapping[str, Any]) -> str:
    background = status.get("background_action")
    if not isinstance(background, Mapping):
        return ""
    state = str(background.get("state") or "").strip().lower()
    result = background.get("result") if isinstance(background.get("result"), Mapping) else {}
    if state in {"failed", "error"} or result.get("ok") is False:
        return str(result.get("error") or background.get("error") or f"background state={state}")
    return ""


def evaluate_preflight(first: Mapping[str, Any], second: Mapping[str, Any], config: Config) -> PreflightResult:
    failures: list[str] = []
    try:
        first_evidence = extract_evidence(first)
        second_evidence = extract_evidence(second)
    except AcceptanceAbort as exc:
        return PreflightResult(False, (str(exc),))

    if not _heartbeat_advanced(first_evidence["heartbeat"], second_evidence["heartbeat"]):
        failures.append(
            f"heartbeat did not advance ({first_evidence['heartbeat']} -> {second_evidence['heartbeat']})"
        )
    rtthread = second.get("rtthread") if isinstance(second.get("rtthread"), Mapping) else {}
    runtime = rtthread.get("runtime") if isinstance(rtthread.get("runtime"), Mapping) else {}
    if runtime.get("available") is not True:
        failures.append("RT runtime is unavailable")
    if runtime.get("version") != 1 or int(runtime.get("size", 0) or 0) < 256:
        failures.append("RT runtime ABI is incompatible")
    if rtthread.get("stepper_abi") != "live":
        failures.append("stepper ABI is not live")
    if rtthread.get("gimbal_abi") != "live":
        failures.append("gimbal ABI is not live")

    linkage = second.get("linkage") if isinstance(second.get("linkage"), Mapping) else {}
    if linkage.get("available") is not True:
        failures.append("linkage ABI is unavailable")
    if linkage.get("version") != 1 or int(linkage.get("size", 0) or 0) < 192:
        failures.append("linkage ABI is incompatible")
    if bool(linkage.get("busy", False)):
        failures.append("linkage is busy")
    if int(linkage.get("fault_flags", 0) or 0) != 0:
        failures.append(f"linkage fault_flags={linkage.get('fault_flags')}")
    if bool(linkage.get("abort_requested", False)):
        failures.append("linkage abort is active")
    if "update_seq" in linkage and int(linkage.get("update_seq", 0) or 0) & 1:
        failures.append("linkage token update_seq is odd")

    present, active = _emergency_stop(second)
    if not present:
        failures.append("emergency-stop status is missing")
    elif active:
        failures.append("emergency stop is active")

    for axis, state in second_evidence["axes"].items():
        if state["fault"]:
            failures.append(f"{axis} fault is active")
        if state["enabled"] is not True:
            failures.append(f"{axis} is not enabled")
        if state["moving"]:
            failures.append(f"{axis} is moving")
        if axis in STEPPER_AXES and state["zero_valid"] is not True:
            failures.append(f"{axis} zero_valid is not true")
        physical = AxisRange(*PHYSICAL_LIMITS[axis])
        for field_name in ("actual", "target"):
            if not physical.contains(state[field_name]):
                failures.append(
                    f"{axis} {field_name} is outside physical envelope "
                    f"[{physical.low:g}, {physical.high:g}]"
                )
        if axis in config.ranges:
            allowed = config.ranges[axis]
            tolerance = TOLERANCES[axis]
            if not allowed.contains(state["actual"], tolerance=tolerance):
                failures.append(f"{axis} actual is outside declared range")
            if not allowed.contains(state["target"], tolerance=tolerance):
                failures.append(f"{axis} target is outside declared range")

    capture = second_evidence["capture"]
    if capture["busy"]:
        failures.append("capture service is busy")
    if _background_busy(second):
        failures.append("background action is busy")
    if config.mode == "scan4":
        frames = second_evidence["camera_frames"]
        if not frames["rgb_live"] or not frames["depth_live"]:
            failures.append("camera RGB/Depth streams are not live")
        try:
            if int(frames["rgb"] or 0) <= 0 or int(frames["depth"] or 0) <= 0:
                failures.append("camera frame counters are not positive")
        except (TypeError, ValueError):
            failures.append("camera frame counters are invalid")
    return PreflightResult(not failures, tuple(failures))


class JsonlReporter:
    def __init__(self, target: Path | TextIO):
        self._owns_stream = isinstance(target, (str, Path))
        if self._owns_stream:
            path = Path(target)
            path.parent.mkdir(parents=True, exist_ok=True)
            self.stream: TextIO = path.open("w", encoding="utf-8", newline="\n")
        else:
            self.stream = target

    def emit(self, event: str, **fields: Any) -> dict[str, Any]:
        record = {"timestamp": utc_now(), "event": event, **fields}
        self.stream.write(json.dumps(record, ensure_ascii=True, separators=(",", ":")) + "\n")
        self.stream.flush()
        return record

    def close(self) -> None:
        if self._owns_stream:
            self.stream.close()


class HttpTransport:
    _ALLOWED = {("GET", "/api/status"), ("POST", "/api/action")}

    def __init__(self, base_url: str, timeout: float = 3.0):
        self.base_url = str(base_url).rstrip("/")
        self.timeout = float(timeout)

    def request(self, method: str, path: str, payload: Optional[Mapping[str, Any]] = None) -> dict[str, Any]:
        method = method.upper()
        if (method, path) not in self._ALLOWED:
            raise AcceptanceAbort(f"HTTP operation is not allowed: {method} {path}")
        data = None
        headers = {"Accept": "application/json"}
        if payload is not None:
            data = json.dumps(dict(payload), separators=(",", ":")).encode("utf-8")
            headers["Content-Type"] = "application/json"
        request = urllib.request.Request(self.base_url + path, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                body = response.read().decode("utf-8")
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")
            raise AcceptanceAbort(f"HTTP {exc.code} for {method} {path}: {body[:300]}") from exc
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            raise AcceptanceAbort(f"HTTP request failed for {method} {path}: {exc}") from exc
        try:
            decoded = json.loads(body)
        except json.JSONDecodeError as exc:
            raise AcceptanceAbort(f"invalid JSON from {method} {path}") from exc
        if not isinstance(decoded, dict):
            raise AcceptanceAbort(f"JSON from {method} {path} is not an object")
        return decoded


def classify_action_response(
    response: Mapping[str, Any], expect_reject: bool, axis: str = ""
) -> ActionDecision:
    rejected = response.get("ok") is False
    reasons: list[str] = []
    state = str(response.get("state", "")).strip().lower()
    if state in {"rejected", "blocked", "busy", "error", "failed", "unavailable"}:
        rejected = True
        reasons.append(f"state={state}")
    if response.get("error"):
        rejected = True
        reasons.append(str(response.get("error")))
    if response.get("errors"):
        rejected = True
        reasons.append(str(response.get("errors")))
    results = response.get("results") if isinstance(response.get("results"), Mapping) else {}
    result = results.get(axis) if axis and isinstance(results.get(axis), Mapping) else None
    if isinstance(result, Mapping):
        result_state = str(result.get("state", "")).strip().lower()
        result_error = result.get("error")
        result_error_text = result_error.strip() if isinstance(result_error, str) else ""
        if result.get("ok") is False or result_state in {
            "rejected",
            "blocked",
            "busy",
            "error",
            "failed",
            "unavailable",
        } or result_error_text or result.get("skipped"):
            rejected = True
            reasons.append(str(result_error_text or result.get("skipped") or result_state or "ok=false"))
    reason = "; ".join(item for item in reasons if item) or ("rejected" if rejected else "accepted")
    if expect_reject:
        return ActionDecision(rejected, rejected, reason if rejected else "expected backend rejection, got acceptance")
    return ActionDecision(not rejected, rejected, reason)


def _validate_stepper_progress(before: Mapping[str, Any], current: Mapping[str, Any], axis: str) -> None:
    try:
        before_seq = _integer(before.get("command_seq"), f"{axis}.command_seq") & 0xFFFFFFFF
        current_seq = _integer(current.get("command_seq"), f"{axis}.command_seq") & 0xFFFFFFFF
    except AcceptanceAbort as exc:
        raise AcceptanceAbort(f"stepper command seq missing: {exc}") from exc
    seq_delta = (current_seq - before_seq) & 0xFFFFFFFF
    if seq_delta != 1:
        raise AcceptanceAbort(
            f"{axis} command stacking mismatch: seq {before_seq}->{current_seq}"
        )


class AcceptanceRunner:
    def __init__(
        self,
        transport: Any,
        reporter: JsonlReporter,
        *,
        sleep: Callable[[float], None] = time.sleep,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self.transport = transport
        self.reporter = reporter
        self.sleep = sleep
        self.monotonic = monotonic
        self.post_count = 0
        self.scan_sessions: list[str] = []

    def _get_status(self, phase: str, **fields: Any) -> tuple[dict[str, Any], dict[str, Any]]:
        status = self.transport.request("GET", "/api/status")
        evidence = extract_evidence(status)
        self.reporter.emit("status", phase=phase, evidence=evidence, **fields)
        return status, evidence

    def _post_action(self, payload: Mapping[str, Any], step: Step) -> Mapping[str, Any]:
        self.reporter.emit("command", phase="dispatch", step=asdict(step), payload=dict(payload))
        response = self.transport.request("POST", "/api/action", dict(payload))
        self.post_count += 1
        self.reporter.emit(
            "action_response",
            step=asdict(step),
            response=response,
            post_count=self.post_count,
        )
        return response

    def _check_status(
        self,
        status: Mapping[str, Any],
        evidence: Mapping[str, Any],
        config: Config,
        *,
        allow_linkage_busy: bool = False,
    ) -> None:
        present, active = _emergency_stop(status)
        if not present or active:
            raise AcceptanceAbort("emergency-stop status missing or active")
        axes = _mapping(evidence.get("axes"), "evidence.axes")
        for axis in AXES:
            state = _mapping(axes.get(axis), f"evidence.axes.{axis}")
            if state.get("fault"):
                raise AcceptanceAbort(f"{axis} fault asserted")
            if state.get("enabled") is not True:
                raise AcceptanceAbort(f"{axis} became disabled")
            if axis in STEPPER_AXES and state.get("zero_valid") is not True:
                raise AcceptanceAbort(f"{axis} zero_valid became false")
            physical = AxisRange(*PHYSICAL_LIMITS[axis])
            for field_name in ("target", "actual"):
                value = _finite_number(state.get(field_name), f"{axis}.{field_name}")
                if not physical.contains(value):
                    raise AcceptanceAbort(
                        f"{axis} {field_name}={value:g} left physical envelope "
                        f"[{physical.low:g}, {physical.high:g}]"
                    )
            if axis in STEPPER_AXES:
                can_errors = _integer(state.get("can_error_count"), f"{axis}.can_error_count")
                if can_errors != 0:
                    raise AcceptanceAbort(f"{axis} CAN error count is {can_errors}")
            if axis in config.ranges:
                allowed = config.ranges[axis]
                for field_name in ("target", "actual"):
                    if field_name == "actual" and bool(state.get("moving", False)):
                        continue
                    value = _finite_number(state.get(field_name), f"{axis}.{field_name}")
                    if not allowed.contains(value, tolerance=TOLERANCES[axis]):
                        raise AcceptanceAbort(
                            f"{axis} {field_name}={value:g} left declared range "
                            f"[{allowed.low:g}, {allowed.high:g}]"
                        )
        token = evidence.get("linkage_token") if isinstance(evidence.get("linkage_token"), Mapping) else {}
        if int(token.get("fault_flags", 0) or 0) != 0:
            raise AcceptanceAbort(f"linkage fault_flags={token.get('fault_flags')}")
        if bool(token.get("abort_requested", False)):
            raise AcceptanceAbort("linkage abort requested")
        if not allow_linkage_busy and bool(evidence.get("linkage_busy", False)):
            raise AcceptanceAbort("unexpected linkage activity during manual motion")
        if not allow_linkage_busy and _background_busy(status):
            raise AcceptanceAbort("unexpected background action during manual motion")

    @staticmethod
    def _moving_axes(evidence: Mapping[str, Any]) -> list[str]:
        axes = evidence.get("axes") if isinstance(evidence.get("axes"), Mapping) else {}
        return [
            axis
            for axis in AXES
            if isinstance(axes.get(axis), Mapping) and bool(axes[axis].get("moving", False))
        ]

    def _assert_command_boundary(self, evidence: Mapping[str, Any]) -> None:
        moving = self._moving_axes(evidence)
        capture = evidence.get("capture") if isinstance(evidence.get("capture"), Mapping) else {}
        if moving or evidence.get("linkage_busy") or capture.get("busy"):
            raise AcceptanceAbort(
                f"next command blocked: moving={moving}, linkage_busy={bool(evidence.get('linkage_busy'))}, "
                f"capture_busy={bool(capture.get('busy'))}"
            )

    @staticmethod
    def _local_motion_gate(step: Step, evidence: Mapping[str, Any]) -> None:
        if step.expect_reject or step.target is None:
            return
        axes = _mapping(evidence.get("axes"), "evidence.axes")
        height = _finite_number(_mapping(axes.get("height"), "height").get("actual"), "height.actual")
        tilt = _finite_number(_mapping(axes.get("tilt"), "tilt").get("actual"), "tilt.actual")
        if step.axis == "tilt" and step.target < 0.0 and height <= 20.0:
            raise AcceptanceAbort("local guard blocked negative Tilt at height <= 20 mm")
        if step.axis == "height" and step.target <= 20.0 and tilt < 0.0:
            raise AcceptanceAbort("local guard blocked height <= 20 mm while Tilt is negative")
        if step.axis == "pan" and abs(step.target) > 1.0 and tilt >= 65.0:
            raise AcceptanceAbort("local guard blocked Pan outside +/-1 deg while Tilt >= 65 deg")

    @staticmethod
    def _inactive_axis_guard(
        before: Mapping[str, Any], current: Mapping[str, Any], active_axis: str
    ) -> None:
        before_axes = _mapping(before.get("axes"), "before.axes")
        current_axes = _mapping(current.get("axes"), "current.axes")
        for axis in AXES:
            if axis == active_axis:
                continue
            old = _mapping(before_axes.get(axis), f"before.axes.{axis}")
            new = _mapping(current_axes.get(axis), f"current.axes.{axis}")
            if bool(new.get("moving", False)):
                old_height = _mapping(before_axes.get("height"), "before.axes.height")
                new_height = _mapping(current_axes.get("height"), "current.axes.height")
                old_actual = _finite_number(old.get("actual"), f"{axis}.actual")
                new_actual = _finite_number(new.get("actual"), f"{axis}.actual")
                old_target = _finite_number(old.get("target"), f"{axis}.target")
                new_target = _finite_number(new.get("target"), f"{axis}.target")
                low_height_tilt_release = (
                    active_axis == "height"
                    and axis == "tilt"
                    and _finite_number(old_height.get("actual"), "height.actual") <= LOW_HEIGHT_GUARD_MAX_MM
                    and _finite_number(new_height.get("actual"), "height.actual") > LOW_HEIGHT_GUARD_MAX_MM
                    and _finite_number(new_height.get("target"), "height.target") > LOW_HEIGHT_GUARD_MAX_MM
                    and abs(old_target) <= 0.001
                    and abs(new_target) <= 0.001
                    and 0.0 <= old_actual <= LOW_HEIGHT_TILT_SAFE_FEEDBACK_MAX_DEG
                    and 0.0 <= new_actual <= LOW_HEIGHT_TILT_SAFE_FEEDBACK_MAX_DEG
                    and abs(new_actual) <= abs(old_actual) + 0.1
                )
                if not low_height_tilt_release:
                    raise AcceptanceAbort(f"concurrent motion detected on inactive axis {axis}")
            drift = _axis_error(
                axis,
                _finite_number(new.get("actual"), f"{axis}.actual"),
                _finite_number(old.get("actual"), f"{axis}.actual"),
            )
            if abs(drift) > TOLERANCES[axis]:
                raise AcceptanceAbort(f"inactive axis {axis} drifted by {drift:g}")

    def _run_motion_step(
        self, config: Config, step: Step, current: dict[str, Any], before: dict[str, Any]
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        self._assert_command_boundary(before)
        self._local_motion_gate(step, before)
        assert step.axis in AXES and step.target is not None
        before_axis = _mapping(_mapping(before.get("axes"), "before.axes").get(step.axis), step.axis)
        if (
            not bool(before_axis.get("moving", False))
            and abs(_axis_error(step.axis, float(before_axis["actual"]), step.target)) <= TOLERANCES[step.axis]
            and abs(_axis_error(step.axis, float(before_axis["target"]), step.target)) <= TOLERANCES[step.axis]
        ):
            self.reporter.emit("step_complete", step=asdict(step), outcome="already_reached")
            return current, before

        response = self._post_action(
            {"action": "apply-control", "control": {step.axis: float(step.target)}}, step
        )
        decision = classify_action_response(response, False, step.axis)
        if not decision.ok:
            raise AcceptanceAbort(f"{step.label} was not accepted: {decision.reason}")

        deadline = self.monotonic() + config.timeout
        command_confirmed = step.axis not in STEPPER_AXES
        confirmed_seq: Optional[int] = None
        stable_candidate: Optional[tuple[float, int]] = None
        target_published = False
        observed_motion = False
        before_actual = float(before_axis["actual"])
        while self.monotonic() <= deadline:
            self.sleep(config.poll_interval)
            current, evidence = self._get_status("motion-poll", step=asdict(step))
            self._check_status(current, evidence, config)
            self._inactive_axis_guard(before, evidence, step.axis)
            axis = _mapping(_mapping(evidence.get("axes"), "evidence.axes").get(step.axis), step.axis)

            if step.axis in STEPPER_AXES:
                before_seq = _integer(before_axis.get("command_seq"), "command_seq")
                current_seq = _integer(axis.get("command_seq"), "command_seq")
                if not command_confirmed and current_seq != before_seq:
                    _validate_stepper_progress(before_axis, axis, step.axis)
                    command_confirmed = True
                    confirmed_seq = current_seq
                elif command_confirmed:
                    if current_seq != confirmed_seq:
                        raise AcceptanceAbort(
                            f"{step.axis} received another command before arrival: {confirmed_seq} -> {current_seq}"
                        )

            if bool(axis.get("moving", False)):
                observed_motion = True
                stable_candidate = None
                continue
            if not command_confirmed:
                stable_candidate = None
                continue
            target_error = _axis_error(step.axis, float(axis["target"]), step.target)
            actual_error = _axis_error(step.axis, float(axis["actual"]), step.target)
            if abs(target_error) > TOLERANCES[step.axis]:
                if target_published:
                    raise AcceptanceAbort(
                        f"{step.axis} target mismatch after dispatch: expected={step.target:g} "
                        f"reported={float(axis['target']):g}"
                    )
                stable_candidate = None
                continue
            target_published = True
            if abs(_axis_error(step.axis, float(axis["actual"]), before_actual)) > TOLERANCES[step.axis] * 0.25:
                observed_motion = True
            if abs(actual_error) > TOLERANCES[step.axis]:
                if observed_motion:
                    raise AcceptanceAbort(
                        f"{step.axis} stopped outside tolerance: error={actual_error:g}"
                    )
                stable_candidate = None
                continue

            heartbeat = _integer(evidence.get("heartbeat"), "heartbeat")
            actual = float(axis["actual"])
            if stable_candidate is not None:
                previous_actual, previous_heartbeat = stable_candidate
                if _heartbeat_advanced(previous_heartbeat, heartbeat) and abs(actual - previous_actual) <= TOLERANCES[step.axis] * 0.5:
                    if step.axis in STEPPER_AXES:
                        final_ack = _integer(axis.get("command_ack"), f"{step.axis}.command_ack")
                        if confirmed_seq is None or final_ack != confirmed_seq:
                            raise AcceptanceAbort(
                                f"{step.axis} final ack mismatch: expected={confirmed_seq} actual={final_ack}"
                            )
                    self.reporter.emit(
                        "step_complete",
                        step=asdict(step),
                        outcome="arrived",
                        error=actual_error,
                        evidence=evidence,
                    )
                    return current, evidence
            stable_candidate = (actual, heartbeat)
        raise AcceptanceAbort(f"timeout waiting for {step.axis} target {step.target:g}")

    def _run_rejection_step(
        self, config: Config, step: Step, current: dict[str, Any], before: dict[str, Any]
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        self._assert_command_boundary(before)
        assert step.axis in AXES and step.target is not None
        before_axis = _mapping(_mapping(before.get("axes"), "before.axes").get(step.axis), step.axis)
        response = self._post_action(
            {"action": "apply-control", "control": {step.axis: float(step.target)}}, step
        )
        decision = classify_action_response(response, True, step.axis)
        if not decision.ok:
            raise AcceptanceAbort(f"{step.label}: {decision.reason}")
        self.sleep(config.poll_interval)
        current, evidence = self._get_status("rejection-check", step=asdict(step))
        self._check_status(current, evidence, config)
        self._assert_command_boundary(evidence)
        after_axis = _mapping(_mapping(evidence.get("axes"), "evidence.axes").get(step.axis), step.axis)
        if step.axis in STEPPER_AXES and (
            before_axis.get("command_seq"), before_axis.get("command_ack")
        ) != (after_axis.get("command_seq"), after_axis.get("command_ack")):
            raise AcceptanceAbort(f"rejected {step.axis} command still advanced command_seq/ack")
        if abs(_axis_error(step.axis, float(after_axis["target"]), float(before_axis["target"]))) > TOLERANCES[step.axis]:
            raise AcceptanceAbort(f"rejected {step.axis} command changed the reported target")
        self.reporter.emit(
            "step_complete",
            step=asdict(step),
            outcome="rejected_as_expected",
            reason=decision.reason,
            evidence=evidence,
        )
        return current, evidence

    @staticmethod
    def _linkage_token_guard(token: Mapping[str, Any]) -> None:
        ready = _integer(token.get("capture_ready_seq", 0), "capture_ready_seq")
        done = _integer(token.get("capture_done_seq", 0), "capture_done_seq")
        index = _integer(token.get("capture_index", 0), "capture_index")
        if not (0 <= done <= ready <= 4 and 0 <= index <= 4):
            raise AcceptanceAbort(
                f"invalid linkage token sequence: ready={ready} done={done} index={index}"
            )
        if "update_seq" in token and _integer(token.get("update_seq"), "update_seq") & 1:
            raise AcceptanceAbort("linkage token update_seq is odd")
        moving_flags = _integer(token.get("moving_flags", 0), "moving_flags")
        if moving_flags and moving_flags & (moving_flags - 1):
            raise AcceptanceAbort(f"scan4 reported simultaneous multi-axis motion flags={moving_flags}")

    @staticmethod
    def _all_axes_stable(previous: Mapping[str, Any], current: Mapping[str, Any]) -> bool:
        if not _heartbeat_advanced(int(previous["heartbeat"]), int(current["heartbeat"])):
            return False
        previous_axes = _mapping(previous.get("axes"), "previous.axes")
        current_axes = _mapping(current.get("axes"), "current.axes")
        for axis in AXES:
            old = _mapping(previous_axes.get(axis), axis)
            new = _mapping(current_axes.get(axis), axis)
            if bool(new.get("moving", False)):
                return False
            if abs(_axis_error(axis, float(new["actual"]), float(old["actual"]))) > TOLERANCES[axis] * 0.5:
                return False
        return True

    def _run_scan_step(
        self, config: Config, step: Step, current: dict[str, Any], before: dict[str, Any]
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        self._assert_command_boundary(before)
        frames = _mapping(before.get("camera_frames"), "camera_frames")
        if not frames.get("rgb_live") or not frames.get("depth_live"):
            raise AcceptanceAbort("scan4 camera streams are not live at dispatch")
        previous_session = str(_mapping(before.get("capture"), "capture").get("session_dir") or "")
        response = self._post_action({"action": "scan-4"}, step)
        decision = classify_action_response(response, False)
        if not decision.ok:
            raise AcceptanceAbort(f"scan4 round {step.round_index} was not accepted: {decision.reason}")

        deadline = self.monotonic() + config.scan_timeout
        fresh_session = ""
        terminal_candidate: Optional[dict[str, Any]] = None
        while self.monotonic() <= deadline:
            self.sleep(config.poll_interval)
            current, evidence = self._get_status("scan4-poll", step=asdict(step))
            self._check_status(current, evidence, config, allow_linkage_busy=True)
            token = _mapping(evidence.get("linkage_token"), "linkage_token")
            self._linkage_token_guard(token)
            moving_axes = self._moving_axes(evidence)
            if len(moving_axes) > 1:
                raise AcceptanceAbort(f"scan4 observed simultaneous moving axes: {moving_axes}")

            capture = _mapping(evidence.get("capture"), "capture")
            session = str(capture.get("session_dir") or "")
            if session and session != previous_session:
                fresh_session = session
            capture_state = str(capture.get("state") or "").strip().lower()
            if capture_state in FAILED_CAPTURE_STATES or capture.get("error"):
                raise AcceptanceAbort(
                    f"scan4 capture failed: {capture.get('error') or capture_state}"
                )
            background_failure = _background_failure(current)
            if background_failure:
                raise AcceptanceAbort(f"scan4 background action failed: {background_failure}")
            terminal = (
                bool(fresh_session)
                and session == fresh_session
                and not bool(capture.get("busy"))
                and not bool(evidence.get("linkage_busy"))
                and not _background_busy(current)
                and not moving_axes
                and capture_state in TERMINAL_CAPTURE_STATES
                and _integer(token.get("task_state"), "task_state") == 8
                and _integer(token.get("capture_index"), "capture_index") == 4
                and _integer(token.get("capture_ready_seq"), "capture_ready_seq") == 4
                and _integer(token.get("capture_done_seq"), "capture_done_seq") == 4
                and _integer(token.get("fault_flags", 0), "fault_flags") == 0
            )
            if not terminal:
                terminal_candidate = None
                continue
            terminal_frames = _mapping(evidence.get("camera_frames"), "camera_frames")
            if (
                not terminal_frames.get("rgb_live")
                or not terminal_frames.get("depth_live")
                or int(terminal_frames.get("rgb") or 0) <= 0
                or int(terminal_frames.get("depth") or 0) <= 0
            ):
                raise AcceptanceAbort("scan4 completed without live RGB/Depth frame evidence")
            if terminal_candidate is not None and self._all_axes_stable(terminal_candidate, evidence):
                if fresh_session in self.scan_sessions:
                    raise AcceptanceAbort(f"scan4 reused capture session {fresh_session}")
                self.scan_sessions.append(fresh_session)
                self.reporter.emit(
                    "step_complete",
                    step=asdict(step),
                    outcome="scan4_complete",
                    session_dir=fresh_session,
                    evidence=evidence,
                )
                return current, evidence
            terminal_candidate = dict(evidence)
        raise AcceptanceAbort(f"timeout waiting for scan4 round {step.round_index}")

    def _summary(self, config: Config, *, ok: bool, aborted: bool, reason: str) -> dict[str, Any]:
        summary = {
            "mode": config.mode,
            "ok": bool(ok),
            "dry_run": not config.execute,
            "aborted": bool(aborted),
            "reason": reason,
            "post_count": self.post_count,
            "scan_sessions": list(self.scan_sessions),
        }
        self.reporter.emit("summary", **summary)
        return summary

    def run(self, config: Config) -> dict[str, Any]:
        try:
            validate_config(config)
            self.reporter.emit(
                "run_start",
                mode=config.mode,
                execute=config.execute,
                axes=list(config.axes),
                ranges={axis: asdict(value) for axis, value in config.ranges.items()},
                base_url=config.base_url,
                script_path=str(Path(__file__).resolve()),
                script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                python_version=platform.python_version(),
                tolerances=dict(TOLERANCES),
                http_timeout=config.http_timeout,
                poll_interval=config.poll_interval,
                motion_timeout=config.timeout,
                scan_timeout=config.scan_timeout,
            )
            first_status, _ = self._get_status("preflight-1")
            self.sleep(config.poll_interval)
            second_status, second_evidence = self._get_status("preflight-2")
            preflight = evaluate_preflight(first_status, second_status, config)
            self.reporter.emit(
                "preflight",
                outcome="pass" if preflight.ok else "fail",
                failures=list(preflight.failures),
            )
            if not preflight.ok:
                raise AcceptanceAbort("; ".join(preflight.failures))

            plan = build_plan(config)
            for index, step in enumerate(plan, 1):
                self.reporter.emit("plan", index=index, step=asdict(step))
            if not config.execute:
                return self._summary(config, ok=True, aborted=False, reason="dry-run preflight and plan complete")

            current = second_status
            evidence = second_evidence
            for step in plan:
                self._check_status(current, evidence, config, allow_linkage_busy=step.action == "scan-4")
                if step.action == "scan-4":
                    current, evidence = self._run_scan_step(config, step, current, evidence)
                elif step.expect_reject:
                    current, evidence = self._run_rejection_step(config, step, current, evidence)
                else:
                    current, evidence = self._run_motion_step(config, step, current, evidence)
            if config.mode == "scan4" and len(self.scan_sessions) != 3:
                raise AcceptanceAbort(
                    f"scan4 completed {len(self.scan_sessions)} fresh sessions instead of 3"
                )
            return self._summary(config, ok=True, aborted=False, reason="acceptance complete")
        except (AcceptanceAbort, ConfigurationError, AssertionError, KeyError, TypeError, ValueError) as exc:
            self.reporter.emit("abort", reason=str(exc), post_count=self.post_count)
            return self._summary(config, ok=False, aborted=True, reason=str(exc))


def _default_output() -> Path:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    configured = os.environ.get("RTPA_ACCEPTANCE_LOG_DIR", "").strip()
    if configured:
        output_dir = Path(configured).expanduser()
    elif os.name == "nt" and os.environ.get("LOCALAPPDATA"):
        output_dir = Path(os.environ["LOCALAPPDATA"]) / "rtpa" / "acceptance"
    else:
        state_home = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local" / "state"))
        output_dir = state_home / "rtpa" / "acceptance"
    output_dir.mkdir(parents=True, exist_ok=True)
    return output_dir / f"board_motion_acceptance_{stamp}.jsonl"


def main(argv: Optional[Sequence[str]] = None) -> int:
    try:
        config = parse_args(argv)
    except ConfigurationError as exc:
        print(f"configuration error: {exc}", file=sys.stderr)
        return 2
    output = config.output or _default_output()
    reporter = JsonlReporter(output)
    try:
        runner = AcceptanceRunner(
            HttpTransport(config.base_url, config.http_timeout),
            reporter,
        )
        summary = runner.run(config)
    finally:
        reporter.close()
    print(json.dumps({**summary, "jsonl": str(output)}, ensure_ascii=True))
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
