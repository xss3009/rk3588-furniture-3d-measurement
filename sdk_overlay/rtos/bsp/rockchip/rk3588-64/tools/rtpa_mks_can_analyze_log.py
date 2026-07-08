#!/usr/bin/env python3
#
# Analyze rtpa_mks_can_smoke_test.sh logs without touching the board.
#

import argparse
import json
import sys


EXPECTED_NODES = {
    0: 1,
    1: 2,
}
EXPECTED_TRANSPORT = 1


def load_status_snapshots(path):
    snapshots = []

    with open(path, "r", encoding="utf-8") as log_file:
        for line_no, raw_line in enumerate(log_file, 1):
            line = raw_line.strip()
            if not line.startswith("{"):
                continue

            try:
                item = json.loads(line)
            except json.JSONDecodeError:
                continue

            if "heartbeat" in item and "motors" in item:
                snapshots.append((line_no, item))

    return snapshots


def as_int(value, default=-1):
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def check_snapshot(index, line_no, snapshot, warnings, errors):
    motors = snapshot.get("motors")
    heartbeat = as_int(snapshot.get("heartbeat"))
    last_result = as_int(snapshot.get("last_result"))
    last_error = as_int(snapshot.get("last_error"))

    if heartbeat < 0:
        errors.append("line %d: missing or invalid heartbeat" % line_no)
    if last_result != 0:
        errors.append("line %d: top-level last_result=%d" % (line_no, last_result))
    if last_error != 0:
        errors.append("line %d: top-level last_error=%d" % (line_no, last_error))
    if not isinstance(motors, list) or len(motors) < len(EXPECTED_NODES):
        errors.append("line %d: expected at least two motor status entries" % line_no)
        return

    for motor in motors:
        motor_id = as_int(motor.get("motor"))
        node_id = as_int(motor.get("node_id"))
        can_error_count = as_int(motor.get("can_error_count"))
        motor_result = as_int(motor.get("last_result"))
        motor_error = as_int(motor.get("last_error"))
        bitrate = as_int(motor.get("can_bitrate"))
        transport = as_int(motor.get("transport"))
        move_count = as_int(motor.get("move_count"))

        if motor_id in EXPECTED_NODES and node_id != EXPECTED_NODES[motor_id]:
            errors.append(
                "line %d: motor%d node_id=%d, expected %d"
                % (line_no, motor_id, node_id, EXPECTED_NODES[motor_id])
            )
        if bitrate not in (500000, 1000000):
            errors.append("line %d: motor%d invalid can_bitrate=%d" % (line_no, motor_id, bitrate))
        if transport != EXPECTED_TRANSPORT:
            errors.append(
                "line %d: motor%d invalid transport=%d expected=%d"
                % (line_no, motor_id, transport, EXPECTED_TRANSPORT)
            )
        if can_error_count != 0:
            errors.append("line %d: motor%d can_error_count=%d" % (line_no, motor_id, can_error_count))
        if motor_result != 0:
            errors.append("line %d: motor%d last_result=%d" % (line_no, motor_id, motor_result))
        if motor_error != 0:
            errors.append("line %d: motor%d last_error=%d" % (line_no, motor_id, motor_error))
        if move_count < 0:
            warnings.append("line %d: motor%d move_count missing" % (line_no, motor_id))

    if index == 0:
        return


def analyze(path, require_motion=False):
    warnings = []
    errors = []
    snapshots = load_status_snapshots(path)

    if len(snapshots) < 2:
        errors.append("need at least two JSON status snapshots to verify heartbeat")

    last_heartbeat = None
    max_can_error_count = 0
    first_move_counts = {}
    final_move_counts = {}
    final_motor_status = {}

    for index, (line_no, snapshot) in enumerate(snapshots):
        heartbeat = as_int(snapshot.get("heartbeat"))
        if last_heartbeat is not None and heartbeat <= last_heartbeat:
            errors.append(
                "line %d: heartbeat did not increase (%d <= %d)"
                % (line_no, heartbeat, last_heartbeat)
            )
        last_heartbeat = heartbeat

        check_snapshot(index, line_no, snapshot, warnings, errors)

        for motor in snapshot.get("motors", []):
            motor_id = as_int(motor.get("motor"))
            can_error_count = as_int(motor.get("can_error_count"), 0)
            move_count = as_int(motor.get("move_count"), 0)
            if can_error_count > max_can_error_count:
                max_can_error_count = can_error_count
            if motor_id not in first_move_counts:
                first_move_counts[motor_id] = move_count
            final_move_counts[motor_id] = move_count
            final_motor_status[motor_id] = motor

    if require_motion:
        for motor_id in sorted(EXPECTED_NODES):
            start_count = first_move_counts.get(motor_id, -1)
            end_count = final_move_counts.get(motor_id, -1)
            if start_count < 0 or end_count <= start_count:
                errors.append(
                    "motor%d move_count did not increase for motion acceptance (%d -> %d)"
                    % (motor_id, start_count, end_count)
                )

            status = final_motor_status.get(motor_id, {})
            if as_int(status.get("is_moving"), 1) != 0:
                errors.append("motor%d still moving in final status" % motor_id)
            if as_int(status.get("in_position"), 0) != 1:
                errors.append("motor%d not in position in final status" % motor_id)
            if as_int(status.get("zero_valid"), 0) != 1:
                errors.append("motor%d zero is not valid in final status" % motor_id)

    return {
        "require_motion": require_motion,
        "snapshots": len(snapshots),
        "first_heartbeat": as_int(snapshots[0][1].get("heartbeat")) if snapshots else -1,
        "last_heartbeat": last_heartbeat if last_heartbeat is not None else -1,
        "max_can_error_count": max_can_error_count,
        "first_move_counts": first_move_counts,
        "final_move_counts": final_move_counts,
        "warnings": warnings,
        "errors": errors,
    }


def main(argv):
    parser = argparse.ArgumentParser(description="Analyze RK3588 RTPA MKS CAN smoke logs.")
    parser.add_argument("log", help="Path to rtpa_mks_can_smoke_test.sh log")
    parser.add_argument("--json", action="store_true", help="Print machine-readable analysis")
    parser.add_argument("--require-motion", action="store_true",
                        help="Fail unless both motor move counters increased and final status is settled")
    args = parser.parse_args(argv)

    result = analyze(args.log, require_motion=args.require_motion)

    if args.json:
        print(json.dumps(result, sort_keys=True))
    else:
        print("RTPA MKS CAN smoke log analysis")
        print("snapshots=%d" % result["snapshots"])
        print("heartbeat=%d..%d" % (result["first_heartbeat"], result["last_heartbeat"]))
        print("max_can_error_count=%d" % result["max_can_error_count"])
        for motor_id in sorted(result["final_move_counts"]):
            print(
                "motor%d move_count=%d->%d"
                % (
                    motor_id,
                    result["first_move_counts"].get(motor_id, -1),
                    result["final_move_counts"][motor_id],
                )
            )
        for warning in result["warnings"]:
            print("WARN: %s" % warning)
        for error in result["errors"]:
            print("FAIL: %s" % error)
        print("result=%s" % ("FAIL" if result["errors"] else "PASS"))

    return 1 if result["errors"] else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
