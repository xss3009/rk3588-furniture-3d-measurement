#!/usr/bin/env python3
#
# Analyze candump logs for the RK3588 RTPA MKS CAN bring-up path.
#

from __future__ import annotations

import argparse
import json
import re
from collections import Counter, defaultdict
from dataclasses import dataclass
from typing import Dict, List, Optional


EXPECTED_NODES = {1, 2}

MKS_COMMANDS = {
    0x31: "READ_POS",
    0xF3: "ENABLE",
    0xF4: "MOVE_REL",
    0xF5: "MOVE_ABS",
    0xF7: "EMERGENCY_STOP",
    0x91: "HOME",
    0x92: "SET_ZERO",
}


@dataclass
class Frame:
    line_no: int
    interface: str
    node_id: int
    data: List[int]

    @property
    def command(self) -> Optional[int]:
        return self.data[0] if self.data else None


def parse_candump_line(line_no: int, line: str) -> Optional[Frame]:
    text = line.strip()
    if not text:
        return None
    if "ERRORFRAME" in text.upper():
        return Frame(line_no=line_no, interface="can?", node_id=-1, data=[])

    text = re.sub(r"^\([0-9.]+\)\s+", "", text)
    match = re.search(r"\b(can\d+)\s+([0-9A-Fa-f]{1,8})\s+\[(\d+)\]\s*(.*)$", text)
    if not match:
        return None

    interface = match.group(1)
    can_id = int(match.group(2), 16)
    dlc = int(match.group(3))
    data_text = match.group(4).strip()
    data = []
    if data_text:
        for item in data_text.split():
            if re.fullmatch(r"[0-9A-Fa-f]{1,2}", item):
                data.append(int(item, 16))

    if len(data) != dlc:
        data = data[:dlc]
    return Frame(line_no=line_no, interface=interface, node_id=can_id, data=data)


def mks_checksum(node_id: int, payload: List[int]) -> int:
    return (node_id + sum(payload)) & 0xFF


def get_i48(data: List[int]) -> int:
    raw = (
        (data[0] << 40)
        | (data[1] << 32)
        | (data[2] << 24)
        | (data[3] << 16)
        | (data[4] << 8)
        | data[5]
    )
    if raw & 0x800000000000:
        raw -= 0x1000000000000
    return raw


def load_frames(path: str) -> List[Frame]:
    frames = []
    with open(path, "r", encoding="utf-8", errors="replace") as log_file:
        for line_no, line in enumerate(log_file, 1):
            frame = parse_candump_line(line_no, line)
            if frame is not None:
                frames.append(frame)
    return frames


def analyze(path: str, require_motion: bool = False) -> Dict[str, object]:
    frames = load_frames(path)
    errors = []
    warnings = []
    nodes = set()
    command_counter = Counter()
    per_node = defaultdict(Counter)
    read_positions = []
    checksum_failures = []
    error_frame_count = 0

    for frame in frames:
        if frame.node_id < 0:
            error_frame_count += 1
            errors.append("line %d: error_frame detected" % frame.line_no)
            continue

        nodes.add(frame.node_id)
        command = frame.command
        if command is None:
            warnings.append("line %d: empty CAN frame" % frame.line_no)
            continue

        command_name = MKS_COMMANDS.get(command, "UNKNOWN_0x%02X" % command)
        command_counter[command_name] += 1
        per_node[frame.node_id][command_name] += 1

        if command not in MKS_COMMANDS:
            warnings.append("line %d: unknown MKS command 0x%02X" % (frame.line_no, command))

        if len(frame.data) >= 2:
            expected_checksum = mks_checksum(frame.node_id, frame.data[:-1])
            actual_checksum = frame.data[-1]
            if expected_checksum != actual_checksum:
                checksum_failures.append(
                    {
                        "line": frame.line_no,
                        "node_id": frame.node_id,
                        "command": command_name,
                        "expected": expected_checksum,
                        "actual": actual_checksum,
                    }
                )
                errors.append(
                    "line %d: checksum mismatch node_id=%d command=%s expected=0x%02X actual=0x%02X"
                    % (frame.line_no, frame.node_id, command_name, expected_checksum, actual_checksum)
                )
            elif command == 0x31 and len(frame.data) == 8:
                read_positions.append(
                    {
                        "line": frame.line_no,
                        "node_id": frame.node_id,
                        "position_counts": get_i48(frame.data[1:7]),
                        "checksum": actual_checksum,
                    }
                )

    missing_nodes = sorted(EXPECTED_NODES.difference(nodes))
    if missing_nodes:
        errors.append("missing expected node_id(s): %s" % ", ".join(str(item) for item in missing_nodes))

    read_position_nodes = {item["node_id"] for item in read_positions}
    missing_read_position_nodes = sorted(EXPECTED_NODES.difference(read_position_nodes))
    if missing_read_position_nodes:
        errors.append(
            "missing READ_POS decode for expected node_id(s): %s"
            % ", ".join(str(item) for item in missing_read_position_nodes)
        )

    required_commands = {"READ_POS", "ENABLE"}
    if require_motion:
        required_commands.update({"MOVE_REL", "MOVE_ABS", "EMERGENCY_STOP"})
    missing_commands = sorted(required_commands.difference(command_counter))
    if missing_commands:
        message = "missing required bring-up command(s): %s" % ", ".join(missing_commands)
        if require_motion:
            errors.append(message)
        else:
            warnings.append(message)

    return {
        "result": "FAIL" if errors else "PASS",
        "input": path,
        "require_motion": require_motion,
        "frame_count": len(frames),
        "error_frame_count": error_frame_count,
        "nodes": sorted(nodes),
        "commands": dict(sorted(command_counter.items())),
        "per_node": {str(node): dict(sorted(counter.items())) for node, counter in sorted(per_node.items())},
        "read_positions": read_positions,
        "checksum_failures": checksum_failures,
        "warnings": warnings,
        "errors": errors,
    }


def print_markdown(report: Dict[str, object]) -> None:
    print("# RTPA MKS CAN Capture Report")
    print()
    print("Input: `%s`" % report["input"])
    print()
    print("- Frames: %d" % report["frame_count"])
    print("- Error frames: %d" % report["error_frame_count"])
    print("- Nodes: %s" % ", ".join(str(item) for item in report["nodes"]))
    print()
    print("| Command | Count |")
    print("| --- | ---: |")
    for command, count in report["commands"].items():
        print("| %s | %d |" % (command, count))
    print()
    print("| Node ID | Commands |")
    print("| ---: | --- |")
    for node, commands in report["per_node"].items():
        summary = ", ".join("%s=%d" % (cmd, count) for cmd, count in commands.items())
        print("| %s | %s |" % (node, summary))
    if report["read_positions"]:
        print()
        print("| Line | Node ID | Position counts | Checksum |")
        print("| ---: | ---: | ---: | ---: |")
        for item in report["read_positions"]:
            print(
                "| %d | %d | %d | 0x%02X |"
                % (item["line"], item["node_id"], item["position_counts"], item["checksum"])
            )
    for warning in report["warnings"]:
        print("WARN: %s" % warning)
    for error in report["errors"]:
        print("FAIL: %s" % error)
    print("result=%s" % report["result"])


def main(argv: List[str]) -> int:
    parser = argparse.ArgumentParser(description="Analyze RK3588 RTPA MKS CAN candump logs.")
    parser.add_argument("candump", help="candump log file")
    parser.add_argument("--json", action="store_true", help="Print JSON instead of Markdown")
    parser.add_argument("--require-motion", action="store_true",
                        help="Fail unless motion and emergency-stop frames are present")
    args = parser.parse_args(argv)

    report = analyze(args.candump, require_motion=args.require_motion)
    if args.json:
        print(json.dumps(report, sort_keys=True))
    else:
        print_markdown(report)
    return 1 if report["errors"] else 0


if __name__ == "__main__":
    raise SystemExit(main(__import__("sys").argv[1:]))
