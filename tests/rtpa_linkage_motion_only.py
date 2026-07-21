#!/usr/bin/env python3

from __future__ import annotations

import argparse
import json
import time

from rtpa_motor import (
    RTPA_LINKAGE_STATE_ABORTED,
    RTPA_LINKAGE_STATE_DONE,
    RTPA_LINKAGE_STATE_FAULT,
    RtpaMotor,
)

RTPA_LINKAGE_TASK_SCAN4 = 1
RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE = 6
SCAN4_TARGETS_MDEG = (0, 90000, 180000, 270000)
TURNTABLE_TOLERANCE_MDEG = 300


def turntable_error_mdeg(actual: int, target: int) -> int:
    return (actual - target + 180000) % 360000 - 180000


def status_evidence(motor: RtpaMotor, linkage: dict[str, object]) -> dict[str, object]:
    evidence: dict[str, object] = {"linkage": linkage}
    try:
        evidence["stepper"] = motor.status()
    except Exception as exc:
        evidence["stepper_error"] = str(exc)
    try:
        evidence["gimbal"] = motor.gimbal_status()
    except Exception as exc:
        evidence["gimbal_error"] = str(exc)
    return evidence


def acknowledge_capture(
    motor: RtpaMotor,
    ready_seq: int,
    deadline: float,
) -> dict[str, object]:
    last_status: dict[str, object] = {}
    last_error = ""
    for _attempt in range(3):
        try:
            motor.linkage_mark_capture_done(ready_seq)
        except Exception as exc:
            last_error = str(exc)
        ack_deadline = min(deadline, time.monotonic() + 0.5)
        while time.monotonic() < ack_deadline:
            last_status = motor.linkage_status()
            if int(last_status["capture_done_seq"]) >= ready_seq:
                return last_status
            state = int(last_status["task_state"])
            if state in {RTPA_LINKAGE_STATE_FAULT, RTPA_LINKAGE_STATE_ABORTED}:
                break
            time.sleep(0.01)
        if int(last_status.get("capture_done_seq", 0)) >= ready_seq:
            return last_status
        if int(last_status.get("task_state", 0)) in {
            RTPA_LINKAGE_STATE_FAULT,
            RTPA_LINKAGE_STATE_ABORTED,
        }:
            break
    raise RuntimeError(
        f"capture_done was not acknowledged: last_error={last_error!r} "
        + json.dumps(status_evidence(motor, last_status), ensure_ascii=True)
    )


def _run_round(motor: RtpaMotor, round_index: int, timeout_s: float) -> dict[str, object]:
    previous = motor.linkage_status()
    previous_started_tick = int(previous["started_tick"])
    previous_last_ack = int(previous["last_ack"])
    motor.linkage_start_scan4(timeout_ms=int(timeout_s * 1000))
    deadline = time.monotonic() + timeout_s
    start_deadline = min(deadline, time.monotonic() + 2.0)
    captures: list[dict[str, object]] = []
    acknowledged: set[int] = set()

    while time.monotonic() < start_deadline:
        status = motor.linkage_status()
        new_run = (
            int(status["task_type"]) == RTPA_LINKAGE_TASK_SCAN4
            and int(status["started_tick"]) != previous_started_tick
            and int(status["last_ack"]) != previous_last_ack
        )
        if new_run:
            break
        time.sleep(0.01)
    else:
        raise RuntimeError(
            "new scan4 state was not published: "
            + json.dumps(status_evidence(motor, status), ensure_ascii=True)
        )

    while time.monotonic() < deadline:
        status = motor.linkage_status()
        state = int(status["task_state"])
        if state in {RTPA_LINKAGE_STATE_FAULT, RTPA_LINKAGE_STATE_ABORTED}:
            raise RuntimeError(
                "linkage failed: "
                + json.dumps(
                    {"round": round_index, **status_evidence(motor, status)},
                    ensure_ascii=True,
                )
            )

        ready_seq = int(status["capture_ready_seq"])
        if bool(status["capture_ready"]) and ready_seq not in acknowledged:
            expected_index = len(captures)
            expected_seq = expected_index + 1
            done_seq = int(status["capture_done_seq"])
            target = int(status["target_turntable_mdeg"])
            actual = int(status["actual_turntable_mdeg"])
            error = turntable_error_mdeg(actual, target)
            ready_valid = (
                int(status["task_type"]) == RTPA_LINKAGE_TASK_SCAN4
                and state == RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE
                and int(status["capture_index"]) == expected_index
                and ready_seq == expected_seq
                and done_seq == ready_seq - 1
                and target == SCAN4_TARGETS_MDEG[expected_index]
                and int(status["moving_flags"]) == 0
                and int(status["fault_flags"]) == 0
                and int(status["stable_flags"]) != 0
                and int(status["block_reason"]) == 0
                and abs(error) <= TURNTABLE_TOLERANCE_MDEG
            )
            if not ready_valid:
                raise RuntimeError(
                    "invalid capture_ready state: "
                    + json.dumps(status_evidence(motor, status), ensure_ascii=True)
                )
            captures.append(
                {
                    "capture_index": int(status["capture_index"]),
                    "ready_seq": ready_seq,
                    "target_mdeg": target,
                    "actual_mdeg": actual,
                    "error_mdeg": error,
                    "moving_flags": int(status["moving_flags"]),
                    "fault_flags": int(status["fault_flags"]),
                }
            )
            acknowledge_capture(motor, ready_seq, deadline)
            acknowledged.add(ready_seq)

        if state == RTPA_LINKAGE_STATE_DONE:
            complete = (
                len(captures) == 4
                and int(status["task_type"]) == 0
                and int(status["capture_index"]) == 4
                and int(status["capture_ready_seq"]) == 4
                and int(status["capture_done_seq"]) == 4
                and int(status["moving_flags"]) == 0
                and int(status["fault_flags"]) == 0
                and int(status["last_result"]) == 0
                and int(status["last_error"]) == 0
            )
            if not complete:
                raise RuntimeError(
                    "linkage reported incomplete DONE: "
                    + json.dumps(status_evidence(motor, status), ensure_ascii=True)
                )
            return {"round": round_index, "captures": captures, "status": status}
        time.sleep(0.05)

    motor.linkage_abort()
    raise TimeoutError(
        f"round {round_index} timed out after {timeout_s:.1f}s: "
        + json.dumps(status_evidence(motor, motor.linkage_status()), ensure_ascii=True)
    )


def run_round(motor: RtpaMotor, round_index: int, timeout_s: float) -> dict[str, object]:
    try:
        return _run_round(motor, round_index, timeout_s)
    except Exception:
        try:
            status = motor.linkage_status()
            if bool(status.get("busy")):
                motor.linkage_abort()
        except Exception:
            pass
        raise


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--timeout-s", type=float, default=120.0)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")

    with RtpaMotor(bitrate=500000) as motor:
        for round_index in range(1, args.rounds + 1):
            result = run_round(motor, round_index, args.timeout_s)
            print(json.dumps(result, ensure_ascii=True), flush=True)
            time.sleep(0.5)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
