#!/usr/bin/env python3
#
# Summarize a complete RK3588 RTPA MKS CAN evidence directory.
#

from __future__ import annotations

import argparse
import json
import os
import sys
from dataclasses import dataclass
from typing import Dict, Iterable, List, Tuple


EXPECTED_NODES = {1, 2}
EXPECTED_CALIBRATION_AXES = {"linear", "turntable"}
EXPECTED_HARDWARE_SIGNOFF = {
    "MUST_FIX_CLEARED": "YES",
    "ADVERSARIAL_REVIEWER_SIGNED": "YES",
    "FINAL_DELIVERY_DECISION": "PASS",
    "STOP_ALL_EVIDENCE": "PASS",
    "CALIBRATION_EVIDENCE": "PASS",
    "CALIBRATION_JSON_LOADED": "PASS",
    "CALIBRATION_RETEST_AFTER_JSON": "PASS",
    "CAN_ERROR_FRAMES": "0",
    "CAN_ERROR_COUNT": "0",
}


@dataclass
class Check:
    name: str
    ok: bool
    detail: str

    def as_dict(self) -> Dict[str, object]:
        return {
            "name": self.name,
            "ok": self.ok,
            "detail": self.detail,
        }


def load_text(path: str) -> str:
    with open(path, "r", encoding="utf-8-sig", errors="replace") as input_file:
        return input_file.read()


def load_manifest(path: str) -> Dict[str, str]:
    values: Dict[str, str] = {}
    if not os.path.exists(path):
        return values

    for raw_line in load_text(path).splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def last_result_line(text: str) -> str:
    result = ""
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("result="):
            result = stripped
    return result


def bool_from_manifest(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def load_signoff_block(text: str) -> Dict[str, str]:
    values: Dict[str, str] = {}
    in_block = False
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if line == "MACHINE_READABLE_SIGNOFF_BEGIN":
            in_block = True
            continue
        if line == "MACHINE_READABLE_SIGNOFF_END":
            break
        if not in_block or not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def add_file_check(checks: List[Check], label: str, path: str) -> bool:
    exists = os.path.isfile(path)
    detail = path if exists else "missing file: %s" % path
    checks.append(Check(label, exists, detail))
    return exists


def int_set(items: Iterable[object]) -> set:
    values = set()
    for item in items:
        try:
            values.add(int(item))
        except (TypeError, ValueError):
            continue
    return values


def float_from_value(value: object, default: float = -1.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def analyze(
    evidence_dir: str,
    require_calibration: bool = False,
    require_hardware_record: bool = False,
) -> Dict[str, object]:
    root = os.path.abspath(evidence_dir)
    checks: List[Check] = []
    errors: List[str] = []
    warnings: List[str] = []

    manifest_path = os.path.join(root, "manifest.txt")
    preflight_report_path = os.path.join(root, "preflight_report.txt")
    daemon_report_path = os.path.join(root, "daemon_report.txt")
    smoke_report_path = os.path.join(root, "smoke_report.txt")
    can_report_path = os.path.join(root, "can_report.txt")
    can_json_path = os.path.join(root, "can_report.json")
    calibration_report_path = os.path.join(root, "calibration_report.txt")
    calibration_json_path = os.path.join(root, "calibration_report.json")
    hardware_record_path = os.path.join(root, "hardware_acceptance_record.md")

    manifest_exists = add_file_check(checks, "manifest exists", manifest_path)
    preflight_exists = os.path.isfile(preflight_report_path)
    daemon_exists = os.path.isfile(daemon_report_path)
    smoke_exists = add_file_check(checks, "smoke report exists", smoke_report_path)
    can_report_exists = add_file_check(checks, "CAN report exists", can_report_path)
    can_json_exists = add_file_check(checks, "CAN JSON report exists", can_json_path)

    manifest = load_manifest(manifest_path) if manifest_exists else {}
    if manifest.get("hardware_record"):
        hardware_record_path = manifest["hardware_record"]
        if not os.path.isabs(hardware_record_path):
            hardware_record_path = os.path.join(root, hardware_record_path)
    move_test = bool_from_manifest(manifest.get("move_test", "0"))
    preflight_requested = bool_from_manifest(manifest.get("preflight", "0"))
    daemon_report_requested = preflight_requested or ("daemon_report" in manifest)
    loaded_calibration_json_path = manifest.get("calibration_json", "")
    if loaded_calibration_json_path and not os.path.isabs(loaded_calibration_json_path):
        loaded_calibration_json_path = os.path.join(root, loaded_calibration_json_path)

    manifest_result = manifest.get("result", "")
    manifest_ok = manifest_result == "PASS"
    detail = "manifest result is %s" % (manifest_result or "missing")
    checks.append(Check("manifest result PASS", manifest_ok, detail))
    if not manifest_ok:
        errors.append(detail)

    for required_key in ("bitrate", "move_test", "dry_run"):
        ok = required_key in manifest
        detail = "%s=%s" % (required_key, manifest.get(required_key, "missing"))
        checks.append(Check("manifest has %s" % required_key, ok, detail))
        if not ok:
            errors.append("manifest missing %s" % required_key)

    if "bitrate" in manifest and manifest["bitrate"] not in ("500000", "1000000"):
        errors.append("invalid bitrate in manifest: %s" % manifest["bitrate"])
        checks.append(Check("manifest bitrate valid", False, "bitrate=%s" % manifest["bitrate"]))
    elif "bitrate" in manifest:
        checks.append(Check("manifest bitrate valid", True, "bitrate=%s" % manifest["bitrate"]))

    if preflight_requested or preflight_exists:
        checks.append(
            Check(
                "preflight report exists",
                preflight_exists,
                preflight_report_path if preflight_exists else "missing file: %s" % preflight_report_path,
            )
        )
        if not preflight_exists:
            errors.append("preflight_report.txt is missing")
        else:
            preflight_text = load_text(preflight_report_path)
            preflight_result = last_result_line(preflight_text)
            preflight_ok = preflight_result == "result=PASS"
            detail = preflight_result or "missing result line"
            checks.append(Check("preflight report PASS", preflight_ok, detail))
            if not preflight_ok:
                errors.append("preflight report is not PASS: %s" % detail)

    if daemon_report_requested or daemon_exists:
        checks.append(
            Check(
                "daemon report exists",
                daemon_exists,
                daemon_report_path if daemon_exists else "missing file: %s" % daemon_report_path,
            )
        )
        if not daemon_exists:
            errors.append("daemon_report.txt is missing")
        else:
            daemon_text = load_text(daemon_report_path)
            daemon_result = last_result_line(daemon_text)
            daemon_ok = daemon_result == "result=PASS"
            detail = daemon_result or "missing result line"
            checks.append(Check("daemon report PASS", daemon_ok, detail))
            if not daemon_ok:
                errors.append("daemon report is not PASS: %s" % detail)

    if smoke_exists:
        smoke_text = load_text(smoke_report_path)
        smoke_result = last_result_line(smoke_text)
        smoke_ok = smoke_result == "result=PASS"
        detail = smoke_result or "missing result line"
        checks.append(Check("smoke report PASS", smoke_ok, detail))
        if not smoke_ok:
            errors.append("smoke report is not PASS: %s" % detail)
    else:
        errors.append("smoke_report.txt is missing")

    if can_report_exists:
        can_text = load_text(can_report_path)
        can_result = last_result_line(can_text)
        can_ok = can_result == "result=PASS"
        detail = can_result or "missing result line"
        checks.append(Check("CAN report PASS", can_ok, detail))
        if not can_ok:
            errors.append("CAN report is not PASS: %s" % detail)
    else:
        errors.append("can_report.txt is missing")

    can_json: Dict[str, object] = {}
    if can_json_exists:
        try:
            can_json = json.loads(load_text(can_json_path))
            checks.append(Check("CAN JSON parses", True, "parsed can_report.json"))
        except json.JSONDecodeError as exc:
            checks.append(Check("CAN JSON parses", False, str(exc)))
            errors.append("can_report.json does not parse: %s" % exc)
    else:
        errors.append("can_report.json is missing")

    if can_json:
        json_errors = can_json.get("errors", [])
        json_errors_ok = isinstance(json_errors, list) and len(json_errors) == 0
        checks.append(Check("CAN JSON has no errors", json_errors_ok, "%d error(s)" % (len(json_errors) if isinstance(json_errors, list) else -1)))
        if not json_errors_ok:
            errors.append("CAN JSON contains errors")

        json_result = can_json.get("result")
        json_result_ok = json_result == "PASS"
        checks.append(Check("CAN JSON result PASS", json_result_ok, "result=%s" % (json_result or "missing")))
        if not json_result_ok:
            errors.append("CAN JSON result is not PASS: %s" % (json_result or "missing"))

        error_frame_count = can_json.get("error_frame_count")
        error_frames_ok = error_frame_count == 0
        checks.append(Check("no CAN error frames", error_frames_ok, "error_frame_count=%s" % error_frame_count))
        if not error_frames_ok:
            errors.append("CAN error frame count is %s" % error_frame_count)

        nodes = int_set(can_json.get("nodes", []))
        missing_nodes = sorted(EXPECTED_NODES.difference(nodes))
        nodes_ok = len(missing_nodes) == 0
        checks.append(Check("expected nodes present", nodes_ok, "nodes=%s" % ",".join(str(item) for item in sorted(nodes))))
        if not nodes_ok:
            errors.append("missing expected node(s): %s" % ",".join(str(item) for item in missing_nodes))

        read_positions = can_json.get("read_positions", [])
        read_nodes = int_set(item.get("node_id") for item in read_positions if isinstance(item, dict))
        missing_read_nodes = sorted(EXPECTED_NODES.difference(read_nodes))
        read_ok = len(missing_read_nodes) == 0
        checks.append(Check("read positions cover nodes", read_ok, "read_position_nodes=%s" % ",".join(str(item) for item in sorted(read_nodes))))
        if not read_ok:
            errors.append("missing read position evidence for node(s): %s" % ",".join(str(item) for item in missing_read_nodes))

        commands = can_json.get("commands", {})
        command_names = set(commands.keys()) if isinstance(commands, dict) else set()
        if move_test:
            rel_ok = "MOVE_REL" in command_names
            checks.append(Check("relative motion evidence present", rel_ok, "commands=%s" % ",".join(sorted(command_names))))
            if not rel_ok:
                errors.append("motion command evidence missing: expected MOVE_REL")

            abs_ok = "MOVE_ABS" in command_names
            checks.append(Check("absolute motion evidence present", abs_ok, "commands=%s" % ",".join(sorted(command_names))))
            if not abs_ok:
                errors.append("motion command evidence missing: expected MOVE_ABS")

            stop_ok = "EMERGENCY_STOP" in command_names
            checks.append(Check("emergency stop evidence present", stop_ok, "commands=%s" % ",".join(sorted(command_names))))
            if not stop_ok:
                errors.append("emergency stop evidence missing")
        else:
            warnings.append("move_test=0: no-motion evidence does not prove motor movement or emergency stop")

    calibration_text_exists = os.path.isfile(calibration_report_path)
    calibration_json_exists = os.path.isfile(calibration_json_path)
    if require_calibration or calibration_text_exists or calibration_json_exists:
        checks.append(
            Check(
                "calibration report exists",
                calibration_text_exists,
                calibration_report_path if calibration_text_exists else "missing file: %s" % calibration_report_path,
            )
        )
        checks.append(
            Check(
                "calibration JSON report exists",
                calibration_json_exists,
                calibration_json_path if calibration_json_exists else "missing file: %s" % calibration_json_path,
            )
        )

        if not calibration_text_exists:
            errors.append("calibration report is missing")
        if not calibration_json_exists:
            errors.append("calibration_report.json is missing")

    calibration_json: Dict[str, object] = {}
    if calibration_json_exists:
        try:
            calibration_json = json.loads(load_text(calibration_json_path))
            checks.append(Check("calibration JSON parses", True, "parsed calibration_report.json"))
        except json.JSONDecodeError as exc:
            checks.append(Check("calibration JSON parses", False, str(exc)))
            errors.append("calibration_report.json does not parse: %s" % exc)

    if calibration_json:
        axes = calibration_json.get("axes", [])
        if not isinstance(axes, list):
            axes = []

        axis_names = {
            str(axis.get("axis", "")).strip().lower()
            for axis in axes
            if isinstance(axis, dict)
        }
        missing_axes = sorted(EXPECTED_CALIBRATION_AXES.difference(axis_names))
        axes_ok = len(missing_axes) == 0
        checks.append(Check("calibration axes present", axes_ok, "axes=%s" % ",".join(sorted(axis_names))))
        if not axes_ok:
            errors.append("missing calibration axis/axes: %s" % ",".join(missing_axes))

        for axis in axes:
            if not isinstance(axis, dict):
                continue
            axis_name = str(axis.get("axis", "")).strip().lower()
            if axis_name not in EXPECTED_CALIBRATION_AXES:
                continue
            samples = int(float_from_value(axis.get("samples"), 0))
            max_abs_error = float_from_value(axis.get("max_abs_error"))
            repeatability = float_from_value(axis.get("repeatability"))
            sample_ok = samples >= 3
            checks.append(Check("calibration %s samples" % axis_name, sample_ok, "samples=%d" % samples))
            if not sample_ok:
                errors.append("calibration %s has too few samples: %d" % (axis_name, samples))
            metrics_ok = max_abs_error >= 0.0 and repeatability >= 0.0
            checks.append(
                Check(
                    "calibration %s metrics valid" % axis_name,
                    metrics_ok,
                    "max_abs_error=%s repeatability=%s" % (max_abs_error, repeatability),
                )
            )
            if not metrics_ok:
                errors.append("calibration %s metrics are invalid" % axis_name)

    if require_calibration:
        calibration_loaded = bool_from_manifest(manifest.get("calibration_json_loaded", "0"))
        checks.append(
            Check(
                "calibration JSON loaded by command path",
                calibration_loaded,
                "calibration_json_loaded=%s" % manifest.get("calibration_json_loaded", "missing"),
            )
        )
        if not calibration_loaded:
            errors.append("calibration_json_loaded is not 1; calibration report was not proven loaded by the motion command path")

        loaded_json_exists = bool(loaded_calibration_json_path) and os.path.isfile(loaded_calibration_json_path)
        checks.append(
            Check(
                "loaded calibration JSON archived",
                loaded_json_exists,
                loaded_calibration_json_path if loaded_calibration_json_path else "calibration_json missing in manifest",
            )
        )
        if not loaded_json_exists:
            errors.append("calibration_loaded.json is missing or calibration_json manifest path is empty")
        else:
            try:
                json.loads(load_text(loaded_calibration_json_path))
                checks.append(Check("loaded calibration JSON parses", True, "parsed calibration_loaded.json"))
            except json.JSONDecodeError as exc:
                checks.append(Check("loaded calibration JSON parses", False, str(exc)))
                errors.append("calibration_loaded.json does not parse: %s" % exc)

    if not require_calibration and not calibration_json_exists:
        warnings.append("calibration evidence is missing; precision claims remain unverified")

    hardware_record_exists = os.path.isfile(hardware_record_path)
    if require_hardware_record or hardware_record_exists:
        checks.append(
            Check(
                "hardware acceptance record exists",
                hardware_record_exists,
                hardware_record_path if hardware_record_exists else "missing file: %s" % hardware_record_path,
            )
        )
        if not hardware_record_exists:
            errors.append("hardware acceptance record is missing")
        else:
            signoff = load_signoff_block(load_text(hardware_record_path))
            block_ok = len(signoff) > 0
            checks.append(Check("hardware signoff block present", block_ok, "keys=%s" % ",".join(sorted(signoff.keys()))))
            if not block_ok:
                errors.append("hardware signoff block is missing")
            for key, expected in EXPECTED_HARDWARE_SIGNOFF.items():
                actual = signoff.get(key, "")
                ok = actual == expected
                if key == "MUST_FIX_CLEARED":
                    check_name = "hardware MUST_FIX cleared"
                elif key == "FINAL_DELIVERY_DECISION":
                    check_name = "hardware final decision PASS"
                elif key == "ADVERSARIAL_REVIEWER_SIGNED":
                    check_name = "hardware adversarial reviewer signed"
                else:
                    check_name = "hardware %s" % key
                checks.append(Check(check_name, ok, "%s=%s expected=%s" % (key, actual or "missing", expected)))
                if not ok:
                    errors.append("hardware record %s=%s expected %s" % (key, actual or "missing", expected))
    elif not require_hardware_record:
        warnings.append("hardware acceptance record is missing; team sign-off remains unverified")

    result = "FAIL" if errors else "PASS"
    return {
        "result": result,
        "evidence_dir": root,
        "manifest": manifest,
        "move_test": move_test,
        "require_calibration": require_calibration,
        "require_hardware_record": require_hardware_record,
        "checks": [check.as_dict() for check in checks],
        "warnings": warnings,
        "errors": errors,
    }


def print_markdown(report: Dict[str, object]) -> None:
    print("# RTPA MKS CAN Team Acceptance Summary")
    print()
    print("Evidence: `%s`" % report["evidence_dir"])
    print("Move test: `%s`" % ("enabled" if report["move_test"] else "disabled"))
    print()
    print("| Check | Result | Detail |")
    print("| --- | --- | --- |")
    for check in report["checks"]:
        print("| %s | %s | %s |" % (check["name"], "PASS" if check["ok"] else "FAIL", check["detail"]))
    print()
    for warning in report["warnings"]:
        print("WARN: %s" % warning)
    for error in report["errors"]:
        print("FAIL: %s" % error)
    print("result=%s" % report["result"])


def main(argv: List[str]) -> int:
    parser = argparse.ArgumentParser(description="Summarize RK3588 RTPA MKS CAN evidence for team sign-off.")
    parser.add_argument("evidence_dir", help="Evidence directory containing manifest.txt and reports")
    parser.add_argument("--json", action="store_true", help="Print machine-readable JSON")
    parser.add_argument("--require-calibration", action="store_true",
                        help="Fail unless calibration_report.txt/json cover turntable and linear axes")
    parser.add_argument("--require-hardware-record", action="store_true",
                        help="Fail unless hardware_acceptance_record.md has PASS machine-readable team sign-off")
    args = parser.parse_args(argv)

    report = analyze(
        args.evidence_dir,
        require_calibration=args.require_calibration,
        require_hardware_record=args.require_hardware_record,
    )
    if args.json:
        print(json.dumps(report, sort_keys=True))
    else:
        print_markdown(report)
    return 1 if report["errors"] else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
