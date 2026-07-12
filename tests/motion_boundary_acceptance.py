#!/usr/bin/env python3
"""Fail-closed motion acceptance harness for the board dashboard HTTP API."""

from __future__ import annotations

import argparse
import csv
import json
import math
import random
import re
import sys
import time
import urllib.error
import urllib.request
from collections import Counter, namedtuple
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence


DEFAULT_BASE_URL = "http://192.168.3.156:8088"
SAFETY_CONFIRMATION = "I_CONFIRM_OBSERVER_CLEAR_AND_ESTOP_READY"
EXPECTED_RUNTIME_VERSION = 1
EXPECTED_RUNTIME_SIZE = 256
EXPECTED_LINKAGE_VERSION = 1
EXPECTED_LINKAGE_SIZE = 192
HEIGHT_LOW_ZONE_MM = 20.0
AXIS_LIMITS = {
    "turntable": (-180.0, 180.0),
    "height": (0.0, 399.0),
    "pan": (-180.0, 180.0),
    "tilt": (-180.0, 180.0),
}
TOLERANCES = {"turntable": 0.3, "height": 0.1, "pan": 0.5, "tilt": 0.5}
MKS_MAX_FOLLOWING_ERROR_RAW = 4096
ESTOP_KEYS = {"estop", "e_stop", "emergency_stop", "emergency_stop_active", "stop_active"}

AxisState = namedtuple(
    "AxisState",
    "name target actual busy homing fault enabled zero_valid last_result last_error "
    "mks_status can_error_count command_seq command_ack reported_error",
)
PreflightResult = namedtuple("PreflightResult", "ok failures details")
GateDecision = namedtuple("GateDecision", "allowed reason")
MotionDecision = namedtuple("MotionDecision", "state reason error axis")
MksDiag = namedtuple(
    "MksDiag",
    "run_ret run error_ret error_raw enable_ret enabled io_ret position_ret position_um",
)
MksStall = namedtuple("MksStall", "ret status")
Step = namedtuple(
    "Step",
    "kind axis target node_id label manual_observation expect_local_reject",
    defaults=(None, None, None, "", False, False),
)


class StatusError(ValueError):
    pass


class AcceptanceStop(RuntimeError):
    pass


def parse_mks_diag(output: str) -> MksDiag:
    values: dict[str, int] = {}
    for key in (
        "run_ret",
        "run",
        "error_ret",
        "error_raw",
        "enable_ret",
        "enabled",
        "io_ret",
        "position_ret",
        "um",
    ):
        match = re.search(rf"(?:^|\s){key}=(-?\d+)(?:\s|\(|$)", str(output))
        if match is None:
            raise StatusError(f"mks_diag1 output is missing {key}")
        values[key] = int(match.group(1))
    return MksDiag(
        values["run_ret"],
        values["run"],
        values["error_ret"],
        values["error_raw"],
        values["enable_ret"],
        bool(values["enabled"]),
        values["io_ret"],
        values["position_ret"],
        values["um"],
    )


def evaluate_mks_diag(
    diag: MksDiag,
    max_error_raw: int = MKS_MAX_FOLLOWING_ERROR_RAW,
) -> GateDecision:
    if diag.run_ret != 0:
        return GateDecision(False, f"MKS run-state query failed: {diag.run_ret}")
    if diag.run != 1:
        return GateDecision(False, f"MKS is not stopped: run={diag.run}")
    if diag.error_ret != 0:
        return GateDecision(False, f"MKS following-position query failed: {diag.error_ret}")
    if abs(diag.error_raw) > int(max_error_raw):
        return GateDecision(
            False,
            f"MKS following-position error {diag.error_raw} exceeds {int(max_error_raw)}",
        )
    if diag.enable_ret != 0:
        return GateDecision(False, f"MKS enable-state query failed: {diag.enable_ret}")
    if not diag.enabled:
        return GateDecision(False, "MKS height driver is disabled")
    if diag.io_ret != 0:
        return GateDecision(False, f"MKS IO-state query failed: {diag.io_ret}")
    if diag.position_ret != 0:
        return GateDecision(False, f"MKS position query failed: {diag.position_ret}")
    return GateDecision(True, "MKS height driver is stopped, enabled, and inside the following-error gate")


def evaluate_mks_position(diag: MksDiag, expected_mm: float, tolerance_mm: float) -> GateDecision:
    actual_mm = float(diag.position_um) / 1000.0
    error_mm = actual_mm - float(expected_mm)
    if abs(error_mm) > float(tolerance_mm):
        return GateDecision(
            False,
            f"MKS 31H position mismatch: expected={expected_mm:.3f}mm "
            f"actual={actual_mm:.3f}mm error={error_mm:.3f}mm",
        )
    return GateDecision(True, f"MKS 31H position is within +/-{float(tolerance_mm):.3f} mm")


def parse_mks_stall(output: str) -> MksStall:
    match = re.search(r"mks_stall1\s+ret=(-?\d+)\s+status=(\d+)", str(output))
    if match is None:
        raise StatusError("mks_stall1 output is incomplete")
    return MksStall(int(match.group(1)), int(match.group(2)))


def evaluate_mks_stall(stall: MksStall) -> GateDecision:
    if stall.ret != 0:
        return GateDecision(False, f"MKS 3EH protection query failed: {stall.ret}")
    if stall.status != 0:
        return GateDecision(False, f"MKS protection is still active: status={stall.status}")
    return GateDecision(True, "MKS 3EH protection status is clear")


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _positive_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("value must be a finite number greater than zero")
    return number


def _nonnegative_int(value: str) -> int:
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError("value must be zero or greater")
    return number


def _mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise StatusError(f"{path} is missing or is not an object")
    return value


def _number(value: Any, path: str) -> float:
    if isinstance(value, bool):
        raise StatusError(f"{path} is not numeric")
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise StatusError(f"{path} is missing or is not numeric") from exc
    if not math.isfinite(result):
        raise StatusError(f"{path} is not finite")
    return result


def _int(value: Any, path: str) -> int:
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise StatusError(f"{path} is missing or is not an integer") from exc


def parse_axis(status: Mapping[str, Any], axis: str) -> AxisState:
    motion = _mapping(status.get("motion"), "motion")
    raw = _mapping(motion.get(axis), f"motion.{axis}")
    target = _number(raw.get("target"), f"{axis}.target")
    actual = _number(raw.get("actual"), f"{axis}.actual")
    return AxisState(
        name=axis,
        target=target,
        actual=actual,
        busy=bool(raw.get("moving", raw.get("is_moving", False))) or bool(raw.get("homing", False)),
        homing=bool(raw.get("homing", False)),
        fault=bool(raw.get("fault", False)),
        enabled=bool(raw.get("enabled", True)),
        zero_valid=(None if "zero_valid" not in raw else bool(raw.get("zero_valid"))),
        last_result=raw.get("last_result"),
        last_error=raw.get("last_error", raw.get("serial_last_error")),
        mks_status=raw.get("mks_status"),
        can_error_count=raw.get("can_error_count", raw.get("serial_error_count")),
        command_seq=raw.get("command_seq"),
        command_ack=raw.get("command_ack"),
        reported_error=raw.get("error"),
    )


def read_emergency_stop(status: Mapping[str, Any]) -> tuple[bool, bool, list[str]]:
    sources: list[str] = []

    def visit(value: Any, path: str) -> None:
        if not isinstance(value, Mapping):
            return
        for key, child in value.items():
            child_path = f"{path}.{key}" if path else str(key)
            if str(key).lower() in ESTOP_KEYS:
                if bool(child):
                    sources.append(child_path)
                else:
                    sources.append(f"{child_path}=false")
            elif isinstance(child, Mapping):
                visit(child, child_path)

    visit(status, "")
    present = bool(sources)
    active = any(not item.endswith("=false") for item in sources)
    return present, active, sources


def _heartbeat_advanced(first: int, second: int) -> bool:
    delta = (second - first) & 0xFFFFFFFF
    return 0 < delta < 0x80000000


def evaluate_preflight(
    first: Mapping[str, Any],
    second: Mapping[str, Any],
    required_zero_axes: Sequence[str] = ("turntable", "height"),
) -> PreflightResult:
    failures: list[str] = []
    details: dict[str, Any] = {}
    try:
        rt_first = _mapping(_mapping(first.get("rtthread"), "rtthread").get("runtime"), "rtthread.runtime")
        rt_second_root = _mapping(second.get("rtthread"), "rtthread")
        rt_second = _mapping(rt_second_root.get("runtime"), "rtthread.runtime")
        hb_first = _int(rt_first.get("heartbeat"), "rtthread.runtime.heartbeat")
        hb_second = _int(rt_second.get("heartbeat"), "rtthread.runtime.heartbeat")
        details["heartbeat_first"] = hb_first
        details["heartbeat_second"] = hb_second
        if not bool(rt_second.get("available", False)):
            failures.append("RT runtime is unavailable")
        if not _heartbeat_advanced(hb_first, hb_second):
            failures.append(f"heartbeat did not advance ({hb_first} -> {hb_second})")
        if _int(rt_second.get("version"), "rtthread.runtime.version") != EXPECTED_RUNTIME_VERSION:
            failures.append("runtime ABI version mismatch")
        if _int(rt_second.get("size"), "rtthread.runtime.size") < EXPECTED_RUNTIME_SIZE:
            failures.append("runtime ABI size is too small")
        if rt_second_root.get("stepper_abi") != "live":
            failures.append("stepper ABI is not live")
        if rt_second_root.get("gimbal_abi") != "live":
            failures.append("gimbal ABI is not live")
    except StatusError as exc:
        failures.append(str(exc))

    try:
        linkage = _mapping(second.get("linkage"), "linkage")
        if not bool(linkage.get("available", False)):
            failures.append("linkage ABI is unavailable")
        if _int(linkage.get("version"), "linkage.version") != EXPECTED_LINKAGE_VERSION:
            failures.append("linkage ABI version mismatch")
        if _int(linkage.get("size"), "linkage.size") < EXPECTED_LINKAGE_SIZE:
            failures.append("linkage ABI size is too small")
        if bool(linkage.get("abort_requested", False)):
            failures.append("linkage abort is active")
        if _int(linkage.get("fault_flags", 0), "linkage.fault_flags") != 0:
            failures.append(f"linkage fault_flags={linkage.get('fault_flags')}")
    except StatusError as exc:
        failures.append(str(exc))

    present, active, sources = read_emergency_stop(second)
    details["emergency_stop_sources"] = sources
    if not present:
        failures.append("emergency-stop signal missing")
    elif active:
        failures.append("emergency stop is active")

    for axis_name in ("turntable", "height", "pan", "tilt"):
        try:
            axis = parse_axis(second, axis_name)
        except StatusError as exc:
            failures.append(str(exc))
            continue
        if axis.fault:
            failures.append(f"{axis_name} fault is active")
        if not axis.enabled:
            failures.append(f"{axis_name} is disabled")
        if axis_name in required_zero_axes and axis.zero_valid is not True:
            failures.append(f"{axis_name} zero_valid is false")
    return PreflightResult(not failures, failures, details)


def action_gate(armed: bool, confirmation: str) -> GateDecision:
    if not armed:
        return GateDecision(False, "--armed is required")
    if confirmation != SAFETY_CONFIRMATION:
        return GateDecision(False, f"--confirm must exactly equal {SAFETY_CONFIRMATION}")
    return GateDecision(True, "double safety confirmation accepted")


def _axis_error(axis: str, actual: float, target: float) -> float:
    error = actual - target
    if axis == "turntable":
        error = ((error + 180.0) % 360.0) - 180.0
    return error


def validate_command(kind: str, command: Mapping[str, Any], status: Mapping[str, Any]) -> GateDecision:
    if kind == "scan4":
        return GateDecision(False, "scan4 execution is disabled until lower-level motion acceptance passes")
    if kind == "manual":
        return GateDecision(False, "manual-observation boundary steps are never auto-executed")
    if kind == "home":
        if command.get("axis") != "height" and command.get("axis") != "turntable":
            return GateDecision(False, "only height or turntable home is supported")
        if command.get("axis") == "height" and parse_axis(status, "tilt").actual < 0.0:
            return GateDecision(False, "height home is blocked while Tilt is negative")
        return GateDecision(True, "home command allowed")
    if kind != "move":
        return GateDecision(False, f"unknown command kind: {kind}")

    axis = str(command.get("axis", ""))
    if axis not in AXIS_LIMITS:
        return GateDecision(False, f"unknown axis: {axis}")
    try:
        target = _number(command.get("target"), f"{axis}.target")
    except StatusError as exc:
        return GateDecision(False, str(exc))
    low, high = AXIS_LIMITS[axis]
    if target < low or target > high:
        return GateDecision(False, f"{axis} target {target:g} is outside [{low:g}, {high:g}]")

    height = parse_axis(status, "height").actual
    tilt = parse_axis(status, "tilt").actual
    if axis == "tilt" and target < 0.0 and height <= HEIGHT_LOW_ZONE_MM:
        return GateDecision(False, "negative Tilt is blocked at height <= 20 mm")
    if axis == "height" and target <= HEIGHT_LOW_ZONE_MM and tilt < 0.0:
        return GateDecision(False, "height <= 20 mm is blocked while Tilt is negative")
    if axis == "height" and parse_axis(status, "height").zero_valid is not True:
        return GateDecision(False, "height move requires zero_valid=true after a real home")
    if axis == "turntable" and parse_axis(status, "turntable").zero_valid is not True:
        return GateDecision(False, "turntable move requires zero_valid=true after zeroing")
    return GateDecision(True, "command is inside the local safety envelope")


def judge_motion(
    status: Mapping[str, Any],
    axis_name: str,
    expected_target: float,
    tolerance: float,
    observed_motion: bool,
) -> MotionDecision:
    axis = parse_axis(status, axis_name)
    error = _axis_error(axis_name, axis.actual, expected_target)
    target_error = abs(_axis_error(axis_name, axis.target, expected_target))
    if axis.fault:
        return MotionDecision("fatal", f"{axis_name} fault asserted", error, axis)
    if axis.busy:
        return MotionDecision("pending", "motion is in progress", error, axis)
    if target_error > tolerance:
        return MotionDecision(
            "fatal",
            f"target mismatch/stacking: expected={expected_target:.3f} reported={axis.target:.3f}",
            error,
            axis,
        )
    if abs(error) <= tolerance:
        return MotionDecision("reached", "idle and within tolerance", error, axis)
    if not observed_motion:
        return MotionDecision(
            "fatal",
            f"false success: idle without observed motion and error={error:.3f}",
            error,
            axis,
        )
    return MotionDecision("fatal", f"stopped outside tolerance: error={error:.3f}", error, axis)


def stable_arrival_pair(
    previous_actual: float,
    current_actual: float,
    previous_heartbeat: int,
    current_heartbeat: int,
    tolerance: float,
) -> bool:
    return _heartbeat_advanced(previous_heartbeat, current_heartbeat) and abs(
        current_actual - previous_actual
    ) <= float(tolerance) * 0.5


def home_confirmation_fresh(before: AxisState, current: AxisState, observed_homing: bool) -> bool:
    del observed_homing
    return evaluate_stepper_command_progress(before, current).allowed


def evaluate_stepper_command_progress(before: AxisState, current: AxisState) -> GateDecision:
    if (
        before.command_seq is None
        or before.command_ack is None
        or current.command_seq is None
        or current.command_ack is None
    ):
        return GateDecision(False, "stepper command seq/ack is missing")
    try:
        before_seq = int(before.command_seq) & 0xFFFFFFFF
        before_ack = int(before.command_ack) & 0xFFFFFFFF
        current_seq = int(current.command_seq) & 0xFFFFFFFF
        current_ack = int(current.command_ack) & 0xFFFFFFFF
    except (TypeError, ValueError):
        return GateDecision(False, "stepper command seq/ack is invalid")
    seq_delta = (current_seq - before_seq) & 0xFFFFFFFF
    ack_delta = (current_ack - before_ack) & 0xFFFFFFFF
    if seq_delta != 1 or ack_delta != 1 or current_seq != current_ack:
        return GateDecision(
            False,
            f"stepper command progress is not exactly one ACK: "
            f"seq {before_seq}->{current_seq}, ack {before_ack}->{current_ack}",
        )
    return GateDecision(True, "stepper command seq/ack advanced exactly once")


def detect_inactive_axis_drift(
    before: Mapping[str, Any], after: Mapping[str, Any], active_axis: str
) -> dict[str, float]:
    drift: dict[str, float] = {}
    for name, tolerance in TOLERANCES.items():
        if name == active_axis:
            continue
        old = parse_axis(before, name)
        new = parse_axis(after, name)
        delta = _axis_error(name, new.actual, old.actual)
        if abs(delta) > tolerance:
            drift[name] = delta
    return drift


def evaluate_can_probe_sample(
    baseline: Mapping[str, Any], current: Mapping[str, Any], axis_name: str, node_id: int
) -> GateDecision:
    axis = parse_axis(current, axis_name)
    if axis.fault:
        return GateDecision(False, f"CAN node {node_id} {axis_name} fault is active")
    if not axis.enabled:
        return GateDecision(False, f"CAN node {node_id} {axis_name} is disabled")
    base_raw = _mapping(_mapping(baseline.get("motion"), "motion").get(axis_name), f"motion.{axis_name}")
    current_raw = _mapping(_mapping(current.get("motion"), "motion").get(axis_name), f"motion.{axis_name}")
    if "node_id" not in current_raw:
        return GateDecision(False, f"CAN node_id missing for {axis_name}")
    reported_node = _int(current_raw.get("node_id"), f"{axis_name}.node_id")
    if reported_node != node_id:
        return GateDecision(False, f"CAN node mismatch for {axis_name}: expected {node_id}, got {reported_node}")
    baseline_errors = _int(base_raw.get("can_error_count", 0), f"{axis_name}.can_error_count")
    current_errors = _int(current_raw.get("can_error_count", 0), f"{axis_name}.can_error_count")
    if current_errors != baseline_errors:
        return GateDecision(
            False,
            f"CAN node {node_id} can_error_count changed {baseline_errors} -> {current_errors}",
        )
    return GateDecision(True, f"CAN node {node_id} feedback and error counter are stable")


def can_probe_steps(samples_per_node: int = 100) -> list[Step]:
    return [
        Step("probe", axis, None, node_id, f"CAN node {node_id} sample {sample + 1}")
        for node_id, axis in ((1, "turntable"), (2, "height"))
        for sample in range(samples_per_node)
    ]


def turntable_steps() -> list[Step]:
    targets = (1.0, -1.0, 10.0, -10.0, 45.0, -45.0, 90.0, -90.0, 0.0)
    return [Step("home", "turntable", 0.0, label="establish software zero")] + [
        Step("move", "turntable", target, label=f"turntable target {target:+g} deg") for target in targets
    ]


def height_key_points() -> list[float]:
    return [0.0, 1.0, 5.0, 10.0, 20.0, 21.0] + [float(x) for x in range(25, 376, 25)] + [390.0, 399.0]


def height_steps(seed: int = 260712, random_roundtrips: int = 12) -> list[Step]:
    points = height_key_points()
    steps = [Step("home", "height", 0.0, label="real height home")]
    steps.extend(Step("move", "height", target, label=f"height key point {target:g} mm") for target in points)
    rng = random.Random(seed)
    random_points = [point for point in points if point not in (0.0, 50.0)]
    for index in range(random_roundtrips):
        target = rng.choice(random_points)
        steps.append(Step("move", "height", target, label=f"seed {seed} roundtrip {index + 1} outbound"))
        steps.append(Step("move", "height", 50.0, label=f"seed {seed} roundtrip {index + 1} return"))
    return steps


def height_recovery_steps(
    rounds: int = 3,
    levels: Sequence[float] = (1.0, 2.0, 5.0, 10.0, 25.0, 50.0, 75.0, 100.0),
) -> list[Step]:
    steps = [Step("home", "height", 0.0, label="real height home")]
    for level in levels:
        for round_index in range(rounds):
            steps.append(
                Step(
                    "move",
                    "height",
                    float(level),
                    label=f"height recovery +{float(level):g} mm round {round_index + 1}",
                )
            )
            steps.append(
                Step(
                    "move",
                    "height",
                    0.0,
                    label=f"height recovery return zero after {float(level):g} mm round {round_index + 1}",
                )
            )
    return steps


def gimbal_steps() -> list[Step]:
    values = (0.0, 5.0, -5.0, 10.0, -10.0, 0.0)
    return [Step("move", axis, value, label=f"{axis} target {value:+g} deg") for axis in ("pan", "tilt") for value in values]


def safety_interlock_steps() -> list[Step]:
    return [
        Step("move", "height", 21.0, label="enter negative-Tilt-safe height"),
        Step("move", "tilt", -5.0, label="negative Tilt allowed above 20 mm"),
        Step("move", "height", 20.0, label="must reject low descent with negative Tilt", expect_local_reject=True),
        Step("move", "tilt", 0.0, label="return Tilt to neutral"),
        Step("move", "height", 20.0, label="safe low-height entry"),
        Step("move", "tilt", -5.0, label="must reject negative Tilt at low height", expect_local_reject=True),
        Step("move", "height", 21.0, label="leave low-height zone"),
    ]


def collision_boundary_plan() -> list[Step]:
    labels = (
        "Observer clears workspace, verifies E-stop reachability, and records bracket/cable baseline",
        "At highest verified height, hold Pan=0 and Tilt=0; inspect all sides",
        "Explore positive Pan in 5 deg steps; switch to 2 deg near unknown clearance; return Pan=0",
        "Explore negative Pan with the same staged observation; return Pan=0",
        "Explore positive Tilt in 5 deg steps, then 2 deg near unknown clearance; return Tilt=0",
        "For high Tilt 70-90 deg, use 1 deg Pan plan increments and observe every increment",
        "Only after a full pose is visually cleared, lower height by at most 5 mm and repeat",
        "Stop the stage on contact, clearance loss, cable tension, abnormal sound/current, or deflection",
    )
    return [Step("manual", label=label, manual_observation=True) for label in labels]


def steps_for_suite(suite: str, seed: int, random_roundtrips: int) -> list[Step]:
    if suite == "can-probe":
        return can_probe_steps()
    if suite == "turntable":
        return turntable_steps()
    if suite == "height":
        return height_steps(seed, random_roundtrips)
    if suite == "height-recovery":
        return height_recovery_steps()
    if suite == "gimbal":
        return gimbal_steps()
    if suite == "safety":
        return safety_interlock_steps()
    if suite == "boundary-plan":
        return collision_boundary_plan()
    if suite == "scan4":
        return [Step("scan4", label="scan4 intentionally disabled")]
    if suite == "all":
        return (
            can_probe_steps()
            + turntable_steps()
            + height_steps(seed, random_roundtrips)
            + gimbal_steps()
            + safety_interlock_steps()
            + collision_boundary_plan()
        )
    return []


class HttpClient:
    def __init__(self, base_url: str, timeout: float, armed: bool, confirmation: str):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.armed = armed
        self.confirmation = confirmation
        self.post_count = 0
        self.stop_count = 0

    def _request(self, method: str, path: str, payload: Optional[Mapping[str, Any]] = None) -> dict[str, Any]:
        data = None
        headers = {"Accept": "application/json"}
        if payload is not None:
            data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            headers["Content-Type"] = "application/json"
        request = urllib.request.Request(self.base_url + path, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                raw = response.read()
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            raise AcceptanceStop(f"HTTP {method} {path} failed: {exc}") from exc
        try:
            decoded = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise AcceptanceStop(f"HTTP {method} {path} returned invalid JSON") from exc
        if not isinstance(decoded, dict):
            raise AcceptanceStop(f"HTTP {method} {path} returned a non-object JSON value")
        return decoded

    def get_status(self) -> dict[str, Any]:
        return self._request("GET", "/api/status")

    def post_action(self, action: str, control: Optional[Mapping[str, Any]] = None) -> dict[str, Any]:
        gate = action_gate(self.armed, self.confirmation)
        if not gate.allowed:
            raise AcceptanceStop(f"internal POST guard: {gate.reason}")
        payload: dict[str, Any] = {"action": action}
        if control is not None:
            payload["control"] = dict(control)
        self.post_count += 1
        return self._request("POST", "/api/action", payload)

    def get_mks_diag(self) -> MksDiag:
        response = self._request(
            "POST",
            "/api/msh",
            {"command": "mks_diag1", "timeout_ms": 8000},
        )
        if response.get("requires_confirmation"):
            raise AcceptanceStop("mks_diag1 was not classified as a read-only MSH command")
        if response.get("ok") is not True:
            raise AcceptanceStop(f"mks_diag1 failed: {response.get('error') or response}")
        return parse_mks_diag(str(response.get("output", "")))

    def get_mks_stall(self) -> MksStall:
        response = self._request(
            "POST",
            "/api/msh",
            {"command": "mks_stall1", "timeout_ms": 8000},
        )
        if response.get("requires_confirmation"):
            raise AcceptanceStop("mks_stall1 was not classified as a read-only MSH command")
        if response.get("ok") is not True:
            raise AcceptanceStop(f"mks_stall1 failed: {response.get('error') or response}")
        return parse_mks_stall(str(response.get("output", "")))

    def stop_height(self) -> dict[str, Any]:
        gate = action_gate(self.armed, self.confirmation)
        if not gate.allowed:
            raise AcceptanceStop(f"internal height-stop guard: {gate.reason}")
        self.stop_count += 1
        payload: dict[str, Any] = {"command": "mks_stop1", "timeout_ms": 8000}
        response = self._request("POST", "/api/msh", payload)
        if response.get("requires_confirmation"):
            token = str(response.get("confirm_token") or "")
            if not token:
                raise AcceptanceStop("mks_stop1 confirmation token is missing")
            payload["confirm_token"] = token
            response = self._request("POST", "/api/msh", payload)
        if response.get("ok") is not True:
            raise AcceptanceStop(f"mks_stop1 failed: {response.get('error') or response}")
        return response


class Reporter:
    FIELDS = (
        "timestamp", "suite", "phase", "step", "kind", "label", "axis", "node_id", "target",
        "reported_target", "actual", "error", "busy", "fault", "zero_valid", "last_result",
        "last_error", "heartbeat", "mks_run", "mks_error_raw", "mks_enabled", "mks_position_um",
        "mks_status", "can_error_count", "command_seq", "command_ack", "homing",
        "outcome", "reason", "post_count", "safety_stop_count", "response",
    )

    def __init__(self, out_dir: Path, suite: str):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        prefix = f"motion_boundary_{suite.replace('-', '_')}_{stamp}"
        self.json_path = out_dir / f"{prefix}.json"
        self.csv_path = out_dir / f"{prefix}.csv"
        self.summary_path = out_dir / f"{prefix}_summary.json"
        self.suite = suite
        self.records: list[dict[str, Any]] = []

    def add(self, **values: Any) -> None:
        row = {field: "" for field in self.FIELDS}
        row.update(values)
        row["timestamp"] = row["timestamp"] or utc_now()
        row["suite"] = row["suite"] or self.suite
        if isinstance(row.get("response"), (dict, list)):
            row["response"] = json.dumps(row["response"], ensure_ascii=True, sort_keys=True)
        self.records.append(row)

    def add_status(self, status: Mapping[str, Any], phase: str, outcome: str, reason: str = "", **extra: Any) -> None:
        heartbeat = ""
        try:
            heartbeat = status["rtthread"]["runtime"]["heartbeat"]
        except (KeyError, TypeError):
            pass
        axis_name = str(extra.get("axis") or "")
        axis = None
        if axis_name:
            try:
                axis = parse_axis(status, axis_name)
            except StatusError:
                axis = None
        self.add(
            phase=phase,
            outcome=outcome,
            reason=reason,
            heartbeat=heartbeat,
            reported_target=(axis.target if axis else ""),
            actual=(axis.actual if axis else ""),
            busy=(axis.busy if axis else ""),
            homing=(axis.homing if axis else ""),
            fault=(axis.fault if axis else ""),
            zero_valid=(axis.zero_valid if axis else ""),
            last_result=(axis.last_result if axis else ""),
            last_error=(axis.last_error if axis else ""),
            mks_status=(axis.mks_status if axis else ""),
            can_error_count=(axis.can_error_count if axis else ""),
            command_seq=(axis.command_seq if axis else ""),
            command_ack=(axis.command_ack if axis else ""),
            **extra,
        )

    def add_mks_diag(self, diag: MksDiag, phase: str, outcome: str, reason: str, **extra: Any) -> None:
        self.add(
            phase=phase,
            outcome=outcome,
            reason=reason,
            mks_run=diag.run,
            mks_error_raw=diag.error_raw,
            mks_enabled=diag.enabled,
            mks_position_um=diag.position_um,
            **extra,
        )

    def finalize(self, stopped: bool, stop_reason: str, post_count: int) -> dict[str, Any]:
        counts = Counter(str(row.get("outcome") or "") for row in self.records)
        summary = {
            "suite": self.suite,
            "finished_at": utc_now(),
            "stopped": stopped,
            "stop_reason": stop_reason,
            "post_count": post_count,
            "record_count": len(self.records),
            "outcomes": dict(sorted(counts.items())),
            "json": str(self.json_path),
            "csv": str(self.csv_path),
            "summary": str(self.summary_path),
        }
        self.json_path.write_text(json.dumps(self.records, indent=2, ensure_ascii=True) + "\n", encoding="utf-8")
        with self.csv_path.open("w", newline="", encoding="utf-8-sig") as stream:
            writer = csv.DictWriter(stream, fieldnames=self.FIELDS, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(self.records)
        self.summary_path.write_text(json.dumps(summary, indent=2, ensure_ascii=True) + "\n", encoding="utf-8")
        return summary


def _action_response_failure(response: Mapping[str, Any], axis: str) -> str:
    if response.get("ok") is False:
        return f"action rejected: {response.get('error') or response.get('errors') or 'ok=false'}"
    result = response.get("results", {}).get(axis) if isinstance(response.get("results"), Mapping) else None
    if isinstance(result, Mapping):
        if result.get("ok") is False or result.get("error") or result.get("skipped"):
            return f"axis action not accepted: {result.get('error') or result.get('skipped') or 'ok=false'}"
        if result.get("state") in {"busy", "blocked"}:
            return f"axis action was not dispatched: state={result.get('state')}"
    return ""


def _wait_until_idle(client: HttpClient, reporter: Reporter, axes: Iterable[str], timeout: float, poll: float) -> dict[str, Any]:
    deadline = time.monotonic() + timeout
    while True:
        status = client.get_status()
        busy = any(parse_axis(status, axis).busy for axis in axes)
        linkage = status.get("linkage", {})
        busy = busy or bool(linkage.get("busy", False))
        reporter.add_status(status, "pre-action-wait", "pending" if busy else "ok", reason="motion in progress" if busy else "idle")
        if not busy:
            return status
        if time.monotonic() >= deadline:
            raise AcceptanceStop("timeout waiting for pre-action idle state")
        time.sleep(poll)


def _run_probe_step(
    client: HttpClient,
    reporter: Reporter,
    step: Step,
    index: int,
    baseline: Mapping[str, Any],
) -> None:
    status = client.get_status()
    decision = evaluate_can_probe_sample(baseline, status, step.axis, step.node_id)
    motion_axis = status["motion"][step.axis]
    reporter.add_status(
        status,
        "can-probe",
        "pass" if decision.allowed else "fatal",
        step=index,
        kind=step.kind,
        label=step.label,
        axis=step.axis,
        node_id=step.node_id,
        reason=f"{decision.reason}; can_error_count={motion_axis.get('can_error_count', '')}",
        post_count=client.post_count,
    )
    if not decision.allowed:
        raise AcceptanceStop(decision.reason)


def _stop_height_after_failure(
    client: Any,
    reporter: Reporter,
    step: Step,
    index: int,
    reason: str,
    poll: float,
) -> None:
    stop_height = getattr(client, "stop_height", None)
    if not callable(stop_height):
        reporter.add(
            phase="safety-stop",
            step=index,
            kind=step.kind,
            label=step.label,
            axis=step.axis,
            target=step.target,
            outcome="unavailable",
            reason=f"height stop backend unavailable after: {reason}",
            post_count=getattr(client, "post_count", 0),
        )
        return
    try:
        response = stop_height()
        reporter.add(
            phase="safety-stop",
            step=index,
            kind=step.kind,
            label=step.label,
            axis=step.axis,
            target=step.target,
            outcome="sent",
            reason=reason,
            post_count=getattr(client, "post_count", 0),
            safety_stop_count=getattr(client, "stop_count", 0),
            response=response,
        )
    except Exception as exc:
        reporter.add(
            phase="safety-stop",
            step=index,
            kind=step.kind,
            label=step.label,
            axis=step.axis,
            target=step.target,
            outcome="failed",
            reason=f"{reason}; stop failed: {exc}",
            post_count=getattr(client, "post_count", 0),
            safety_stop_count=getattr(client, "stop_count", 0),
        )
        return

    deadline = time.monotonic() + 10.0
    while True:
        try:
            status = client.get_status()
            axis = parse_axis(status, "height")
            reporter.add_status(
                status,
                "safety-stop-monitor",
                "stopped" if not axis.busy else "pending",
                reason=reason,
                step=index,
                kind=step.kind,
                label=step.label,
                axis="height",
                target=step.target,
                post_count=getattr(client, "post_count", 0),
                safety_stop_count=getattr(client, "stop_count", 0),
            )
            if not axis.busy:
                return
        except Exception as exc:
            reporter.add(
                phase="safety-stop-monitor",
                step=index,
                axis="height",
                target=step.target,
                outcome="status-failed",
                reason=f"{reason}; stop monitor failed: {exc}",
                safety_stop_count=getattr(client, "stop_count", 0),
            )
            return
        if time.monotonic() >= deadline:
            reporter.add(
                phase="safety-stop-monitor",
                step=index,
                axis="height",
                target=step.target,
                outcome="still-moving",
                reason=f"{reason}; height remained busy 10s after stop",
                safety_stop_count=getattr(client, "stop_count", 0),
            )
            return
        time.sleep(max(0.05, poll))


def _height_driver_sample(
    client: Any,
    reporter: Reporter,
    step: Step,
    index: int,
    phase: str,
    expected_mm: float,
    max_error_raw: int,
) -> MksDiag:
    diag = client.get_mks_diag()
    stall = client.get_mks_stall()
    checks = (
        evaluate_mks_diag(diag, max_error_raw),
        evaluate_mks_stall(stall),
        evaluate_mks_position(diag, expected_mm, TOLERANCES["height"]),
    )
    failure = next((check.reason for check in checks if not check.allowed), "")
    reporter.add_mks_diag(
        diag,
        phase,
        "fatal" if failure else "pass",
        failure or "; ".join(check.reason for check in checks),
        step=index,
        kind=step.kind,
        label=step.label,
        axis="height",
        target=step.target,
        mks_status=stall.status,
        post_count=getattr(client, "post_count", 0),
    )
    if failure:
        raise AcceptanceStop(failure)
    return diag


def _run_motion_step(
    client: HttpClient,
    reporter: Reporter,
    step: Step,
    index: int,
    timeout: float,
    home_timeout: float,
    poll: float,
) -> None:
    pre = _wait_until_idle(client, reporter, (step.axis,), timeout, poll)
    pre_axis = parse_axis(pre, step.axis)
    if step.axis == "height":
        _height_driver_sample(
            client,
            reporter,
            step,
            index,
            "mks-pre-action",
            pre_axis.actual,
            MKS_MAX_FOLLOWING_ERROR_RAW,
        )
    command = {"axis": step.axis, "target": step.target}
    decision = validate_command(step.kind, command, pre)
    if step.expect_local_reject:
        outcome = "pass" if not decision.allowed else "fatal"
        reporter.add_status(
            pre, "local-safety-gate", outcome, reason=decision.reason, step=index, kind=step.kind,
            label=step.label, axis=step.axis, target=step.target, post_count=client.post_count,
        )
        if decision.allowed:
            raise AcceptanceStop(f"unsafe command unexpectedly passed local gate: {step.label}")
        return
    if not decision.allowed:
        raise AcceptanceStop(f"local command gate rejected {step.label}: {decision.reason}")

    if step.kind == "home":
        action = "height-home" if step.axis == "height" else "turntable-zero"
        response = client.post_action(action)
    else:
        response = client.post_action("apply-control", {step.axis: step.target})
    failure = _action_response_failure(response, step.axis)
    reporter.add_status(
        pre, "action-response", "fatal" if failure else "accepted", reason=failure,
        step=index, kind=step.kind, label=step.label, axis=step.axis, target=step.target,
        post_count=client.post_count, response=response,
    )
    if failure:
        raise AcceptanceStop(failure)

    def fail_after_dispatch(reason: str) -> None:
        if step.axis == "height":
            _stop_height_after_failure(client, reporter, step, index, reason, poll)
        raise AcceptanceStop(reason)

    deadline = time.monotonic() + (home_timeout if step.kind == "home" else timeout)
    dispatch_grace_deadline = min(deadline, time.monotonic() + 2.0)
    observed_motion = False
    observed_homing = False
    last_actual = pre_axis.actual
    stable_reached = 0
    last_reached_actual: Optional[float] = None
    last_reached_heartbeat: Optional[int] = None
    command_confirmed = step.axis not in {"height", "turntable"}
    while True:
        status = client.get_status()
        axis = parse_axis(status, step.axis)
        observed_homing = observed_homing or axis.homing
        if axis.busy or abs(_axis_error(step.axis, axis.actual, last_actual)) > TOLERANCES[step.axis] * 0.25:
            observed_motion = True
        last_actual = axis.actual

        if not command_confirmed:
            unchanged = (
                axis.command_seq == pre_axis.command_seq
                and axis.command_ack == pre_axis.command_ack
            )
            if not unchanged:
                command_gate = evaluate_stepper_command_progress(pre_axis, axis)
                if not command_gate.allowed:
                    fail_after_dispatch(command_gate.reason)
                command_confirmed = True

        if (
            pre_axis.can_error_count is not None
            and axis.can_error_count is not None
            and int(axis.can_error_count) != int(pre_axis.can_error_count)
        ):
            fail_after_dispatch(
                f"{step.axis} communication error count changed "
                f"{pre_axis.can_error_count} -> {axis.can_error_count}"
            )

        drift = detect_inactive_axis_drift(pre, status, step.axis)
        if drift:
            reporter.add_status(
                status, "poll", "fatal", reason=f"inactive-axis drift/stacking: {drift}", step=index,
                kind=step.kind, label=step.label, axis=step.axis, target=step.target,
                error=_axis_error(step.axis, axis.actual, step.target), post_count=client.post_count,
            )
            fail_after_dispatch(f"inactive-axis drift/stacking: {drift}")

        motion = judge_motion(status, step.axis, float(step.target), TOLERANCES[step.axis], observed_motion)
        if motion.state == "fatal" and "false success" in motion.reason and time.monotonic() < dispatch_grace_deadline:
            outcome = "pending"
            reason = "dispatch grace: waiting for first motion/arrival evidence"
        else:
            outcome = motion.state
            reason = motion.reason
        if (
            outcome == "reached"
            and not command_confirmed
        ):
            outcome = "pending"
            reason = "waiting for the current stepper command ACK"
        if (
            outcome == "reached"
            and step.kind == "home"
            and step.axis == "height"
            and not home_confirmation_fresh(pre_axis, axis, observed_homing)
        ):
            outcome = "pending"
            reason = "waiting for current height-home homing evidence or command ACK"
        reporter.add_status(
            status, "poll", outcome, reason=reason, step=index, kind=step.kind, label=step.label,
            axis=step.axis, target=step.target, error=motion.error, post_count=client.post_count,
        )
        if outcome == "fatal":
            fail_after_dispatch(reason)
        if outcome == "reached":
            if step.kind == "home" and step.axis == "height" and axis.zero_valid is not True:
                stable_reached = 0
            else:
                heartbeat = _int(
                    _mapping(_mapping(status.get("rtthread"), "rtthread").get("runtime"), "rtthread.runtime").get("heartbeat"),
                    "rtthread.runtime.heartbeat",
                )
                if last_reached_actual is None or last_reached_heartbeat is None:
                    stable_reached = 1
                elif stable_arrival_pair(
                    last_reached_actual,
                    axis.actual,
                    last_reached_heartbeat,
                    heartbeat,
                    TOLERANCES[step.axis],
                ):
                    stable_reached += 1
                else:
                    stable_reached = 1
                last_reached_actual = axis.actual
                last_reached_heartbeat = heartbeat
                if stable_reached >= 2:
                    if step.axis == "height":
                        try:
                            first_diag = _height_driver_sample(
                                client,
                                reporter,
                                step,
                                index,
                                "mks-post-action-1",
                                float(step.target),
                                512,
                            )
                            time.sleep(max(0.05, poll))
                            second_diag = _height_driver_sample(
                                client,
                                reporter,
                                step,
                                index,
                                "mks-post-action-2",
                                float(step.target),
                                512,
                            )
                            if abs(second_diag.position_um - first_diag.position_um) > 50:
                                fail_after_dispatch(
                                    "MKS 31H position changed by more than 0.05 mm between final samples"
                                )
                        except AcceptanceStop as exc:
                            fail_after_dispatch(str(exc))
                    return
        else:
            stable_reached = 0
        if time.monotonic() >= deadline:
            timeout_reason = (
                f"timeout target={step.target} actual={axis.actual} error={motion.error} busy={axis.busy} "
                f"fault={axis.fault} last_result={axis.last_result} last_error={axis.last_error}"
            )
            reporter.add_status(
                status, "timeout", "fatal", reason=timeout_reason, step=index, kind=step.kind,
                label=step.label, axis=step.axis, target=step.target, error=motion.error,
                post_count=client.post_count,
            )
            fail_after_dispatch(timeout_reason)
        time.sleep(poll)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-url", default=DEFAULT_BASE_URL)
    parser.add_argument(
        "--suite", default="preflight",
        choices=("preflight", "can-probe", "turntable", "height", "height-recovery", "gimbal", "safety", "boundary-plan", "all", "scan4"),
    )
    parser.add_argument("--armed", action="store_true", help="enable the first action gate")
    parser.add_argument("--confirm", default="", help=f"second gate; exact value: {SAFETY_CONFIRMATION}")
    parser.add_argument("--out-dir", type=Path, default=Path(__file__).with_name("acceptance_logs"))
    parser.add_argument("--seed", type=int, default=260712)
    parser.add_argument("--random-roundtrips", type=_nonnegative_int, default=12)
    parser.add_argument("--heartbeat-delay", type=_positive_float, default=0.5)
    parser.add_argument("--poll-interval", type=_positive_float, default=0.5)
    parser.add_argument("--probe-interval", type=_positive_float, default=0.05)
    parser.add_argument("--timeout", type=_positive_float, default=90.0)
    parser.add_argument("--home-timeout", type=_positive_float, default=180.0)
    parser.add_argument("--http-timeout", type=_positive_float, default=10.0)
    return parser


def _zero_axes_for_suite(suite: str) -> tuple[str, ...]:
    if suite == "turntable":
        return ("turntable",)
    if suite in {"height", "height-recovery", "gimbal", "safety"}:
        return ("height",)
    if suite == "all":
        return ("turntable", "height")
    if suite == "preflight":
        return ("turntable", "height")
    return ()


def suite_requires_action_gate(suite: str) -> bool:
    return suite in {"turntable", "height", "height-recovery", "gimbal", "safety", "all", "scan4"}


def run(args: argparse.Namespace) -> int:
    reporter = Reporter(args.out_dir, args.suite)
    client = HttpClient(args.base_url, args.http_timeout, args.armed, args.confirm)
    stopped = False
    stop_reason = ""
    exit_code = 0
    try:
        first = client.get_status()
        reporter.add_status(first, "preflight-1", "observed")
        time.sleep(max(0.0, args.heartbeat_delay))
        second = client.get_status()
        reporter.add_status(second, "preflight-2", "observed")
        required_zeros = _zero_axes_for_suite(args.suite)
        preflight = evaluate_preflight(first, second, required_zeros)
        if args.suite == "height-recovery":
            failures = list(preflight.failures)
            try:
                diag = client.get_mks_diag()
                driver_gate = evaluate_mks_diag(diag)
                reporter.add_mks_diag(
                    diag,
                    "mks-preflight",
                    "pass" if driver_gate.allowed else "blocked",
                    driver_gate.reason,
                    post_count=client.post_count,
                )
                if not driver_gate.allowed:
                    failures.append(driver_gate.reason)
            except (AcceptanceStop, StatusError) as exc:
                failures.append(str(exc))
                reporter.add(
                    phase="mks-preflight",
                    outcome="blocked",
                    reason=str(exc),
                    post_count=client.post_count,
                )
            try:
                stall = client.get_mks_stall()
                stall_gate = evaluate_mks_stall(stall)
                reporter.add(
                    phase="mks-stall-preflight",
                    outcome="pass" if stall_gate.allowed else "blocked",
                    reason=stall_gate.reason,
                    mks_status=stall.status,
                    post_count=client.post_count,
                )
                if not stall_gate.allowed:
                    failures.append(stall_gate.reason)
            except (AcceptanceStop, StatusError) as exc:
                failures.append(str(exc))
                reporter.add(
                    phase="mks-stall-preflight",
                    outcome="blocked",
                    reason=str(exc),
                    post_count=client.post_count,
                )
            preflight = PreflightResult(not failures, failures, preflight.details)
        reporter.add_status(
            second, "preflight-result", "pass" if preflight.ok else "blocked",
            reason="; ".join(preflight.failures), post_count=client.post_count,
        )

        steps = steps_for_suite(args.suite, args.seed, args.random_roundtrips)
        for index, step in enumerate(steps, 1):
            reporter.add(
                phase="plan", step=index, kind=step.kind, label=step.label, axis=step.axis or "",
                node_id=step.node_id or "", target="" if step.target is None else step.target,
                outcome="manual" if step.manual_observation else "planned", post_count=client.post_count,
            )

        if args.suite == "preflight":
            if not preflight.ok:
                stopped = True
                stop_reason = "; ".join(preflight.failures)
                exit_code = 2
            return exit_code
        if args.suite == "boundary-plan":
            return 0
        if args.suite == "scan4":
            raise AcceptanceStop("scan4 execution is disabled until lower-level motion acceptance passes")

        if suite_requires_action_gate(args.suite):
            gate = action_gate(args.armed, args.confirm)
            if not gate.allowed:
                reporter.add(phase="action-gate", outcome="read-only", reason=gate.reason, post_count=client.post_count)
                return 0
            if not preflight.ok:
                zero_only = all("zero_valid is false" in failure for failure in preflight.failures)
                first_step_is_home = bool(steps and steps[0].kind == "home")
                if not (zero_only and first_step_is_home):
                    raise AcceptanceStop("armed preflight blocked: " + "; ".join(preflight.failures))
                reporter.add(
                    phase="zero-recovery-gate", outcome="allowed-home-only",
                    reason="zero_valid recovery is limited to the first home command", post_count=client.post_count,
                )

        probe_baselines = {1: second, 2: second}
        for index, step in enumerate(steps, 1):
            if step.kind == "probe":
                _run_probe_step(client, reporter, step, index, probe_baselines[step.node_id])
                time.sleep(max(0.0, args.probe_interval))
            elif step.kind == "manual":
                reporter.add(
                    phase="manual-boundary", step=index, kind=step.kind, label=step.label,
                    outcome="manual-observation-required", reason="no HTTP action sent", post_count=client.post_count,
                )
            else:
                _run_motion_step(
                    client, reporter, step, index, args.timeout, args.home_timeout, args.poll_interval
                )
    except KeyboardInterrupt:
        stopped = True
        stop_reason = "operator interrupted the run; no automatic follow-up action was sent"
        exit_code = 130
        reporter.add(phase="run-stop", outcome="fatal", reason=stop_reason, post_count=client.post_count)
    except (AcceptanceStop, StatusError) as exc:
        stopped = True
        stop_reason = str(exc)
        exit_code = 2
        reporter.add(phase="run-stop", outcome="fatal", reason=stop_reason, post_count=client.post_count)
    except Exception as exc:
        stopped = True
        stop_reason = f"unexpected harness error: {type(exc).__name__}: {exc}"
        exit_code = 3
        reporter.add(phase="run-stop", outcome="fatal", reason=stop_reason, post_count=client.post_count)
    finally:
        summary = reporter.finalize(stopped, stop_reason, client.post_count)
        print(json.dumps(summary, indent=2, ensure_ascii=True))
    return exit_code


def main(argv: Optional[Sequence[str]] = None) -> int:
    return run(build_parser().parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
