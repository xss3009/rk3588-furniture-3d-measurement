#!/usr/bin/env python3
#
# Build a precision/calibration report from measured MKS CAN motor moves.
#

from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, Iterable, List


AXIS_UNITS = {
    "turntable": {
        "command_unit": "mdeg",
        "measured_unit": "degree",
        "output_unit": "degree",
        "expected_scale": 0.001,
    },
    "linear": {
        "command_unit": "um",
        "measured_unit": "mm",
        "output_unit": "mm",
        "expected_scale": 0.001,
    },
}


@dataclass
class Record:
    axis: str
    command: str
    expected_raw: float
    measured: float

    @property
    def expected(self) -> float:
        return self.expected_raw * AXIS_UNITS[self.axis]["expected_scale"]

    @property
    def error(self) -> float:
        return self.measured - self.expected


def read_records(path: str) -> List[Record]:
    records: List[Record] = []

    with open(path, "r", encoding="utf-8-sig", newline="") as csv_file:
        reader = csv.DictReader(csv_file)
        required = {"axis", "command", "expected", "measured"}
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise ValueError("missing CSV columns: %s" % ", ".join(sorted(missing)))

        for row_no, row in enumerate(reader, 2):
            axis = (row["axis"] or "").strip().lower()
            if axis not in AXIS_UNITS:
                raise ValueError("line %d: unsupported axis %r" % (row_no, axis))

            records.append(
                Record(
                    axis=axis,
                    command=(row["command"] or "").strip(),
                    expected_raw=float(row["expected"]),
                    measured=float(row["measured"]),
                )
            )

    if not records:
        raise ValueError("no calibration records")
    return records


def mean(values: Iterable[float]) -> float:
    data = list(values)
    return sum(data) / len(data) if data else 0.0


def summarize_axis(records: List[Record]) -> Dict[str, object]:
    errors = [record.error for record in records]
    abs_errors = [abs(value) for value in errors]
    expected_values = [record.expected for record in records]
    measured_values = [record.measured for record in records]
    nonzero_pairs = [
        (record.expected, record.measured)
        for record in records
        if abs(record.expected) > 1e-12
    ]
    expected_span = max(expected_values) - min(expected_values)
    measured_span = max(measured_values) - min(measured_values)
    scale_factor = (expected_span / measured_span) if abs(measured_span) > 1e-12 else 1.0

    if nonzero_pairs:
        ratio_scale_factor = mean(expected / measured for expected, measured in nonzero_pairs if abs(measured) > 1e-12)
    else:
        ratio_scale_factor = scale_factor

    grouped = defaultdict(list)
    for record in records:
        grouped[record.expected].append(record.measured)
    repeatability = max((max(values) - min(values)) for values in grouped.values())

    return {
        "axis": records[0].axis,
        "samples": len(records),
        "unit": AXIS_UNITS[records[0].axis]["output_unit"],
        "max_abs_error": max(abs_errors),
        "mean_abs_error": mean(abs_errors),
        "mean_error": mean(errors),
        "repeatability": repeatability,
        "scale_factor": scale_factor,
        "scale_ppm": int(scale_factor * 1000000.0 + 0.5),
        "ratio_scale_factor": ratio_scale_factor,
        "min_expected": min(expected_values),
        "max_expected": max(expected_values),
        "min_measured": min(measured_values),
        "max_measured": max(measured_values),
    }


def calibration_config(summaries: List[Dict[str, object]]) -> Dict[str, int]:
    config = {
        "turntable_scale_ppm": 1000000,
        "linear_scale_ppm": 1000000,
    }

    for summary in summaries:
        axis = str(summary["axis"])
        key = axis + "_scale_ppm"
        if key in config:
            config[key] = int(summary["scale_ppm"])

    return config


def analyze(path: str) -> Dict[str, object]:
    records = read_records(path)
    axes = defaultdict(list)

    for record in records:
        axes[record.axis].append(record)

    summaries = [summarize_axis(axes[axis]) for axis in sorted(axes)]
    return {
        "input": path,
        "axes": summaries,
        "calibration": calibration_config(summaries),
    }


def print_markdown(report: Dict[str, object]) -> None:
    print("# RTPA MKS CAN Calibration Report")
    print()
    print("Input: `%s`" % report["input"])
    print()
    print("| Axis | Samples | Max abs error | Mean abs error | Mean error | Repeatability | Scale factor | Scale ppm |")
    print("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
    for axis in report["axes"]:
        unit = axis["unit"]
        print(
            "| {axis} | {samples} | {max_abs_error:.6f} {unit} | "
            "{mean_abs_error:.6f} {unit} | {mean_error:.6f} {unit} | "
            "{repeatability:.6f} {unit} | {scale_factor:.9f} | {scale_ppm} |".format(**axis)
        )
    print()
    print("Scale factor is a first-pass command multiplier estimate. Verify it with a fresh measurement run before using it in production.")
    print("Use the JSON output as calibration_report.json for rtpa_motor_load_calibration_json or rtpa_motor_daemon --calibration-json.")


def main(argv: List[str]) -> int:
    parser = argparse.ArgumentParser(description="Generate RK3588 RTPA MKS CAN calibration reports.")
    parser.add_argument("csv", help="CSV with columns: axis,command,expected,measured")
    parser.add_argument("--json", action="store_true", help="Print JSON instead of Markdown")
    args = parser.parse_args(argv)

    report = analyze(args.csv)
    if args.json:
        print(json.dumps(report, sort_keys=True))
    else:
        print_markdown(report)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(__import__("sys").argv[1:]))
