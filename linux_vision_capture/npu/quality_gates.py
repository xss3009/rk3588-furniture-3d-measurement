"""Capture-record quality gates for formal NPU datasets."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence


class QualityGateError(ValueError):
    pass


def _range(value: Sequence[int], name: str) -> tuple[int, int]:
    if len(value) != 2:
        raise ValueError(f"{name} must contain lower and upper bounds")
    lower, upper = value
    if isinstance(lower, bool) or isinstance(upper, bool):
        raise ValueError(f"{name} bounds must be integers")
    lower, upper = int(lower), int(upper)
    if lower < 0 or upper < lower:
        raise ValueError(f"{name} must be a non-negative ordered range")
    return lower, upper


def _finite(value: Any) -> float | None:
    if isinstance(value, bool):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def _nonnegative_int(value: Any) -> int | None:
    if isinstance(value, bool):
        return None
    try:
        result = int(value)
    except (TypeError, ValueError):
        return None
    if result < 0 or isinstance(value, float) and not value.is_integer():
        return None
    return result


def _snapshot_is_stationary(snapshot: Any) -> bool:
    if not isinstance(snapshot, Mapping):
        return False
    motion = snapshot.get("motion")
    if not isinstance(motion, Mapping) or not motion:
        return False
    states = [state for state in motion.values() if isinstance(state, Mapping)]
    return bool(states) and all(
        state.get("moving") is False and state.get("fault") is False
        for state in states
    )


def _artifact_exists(value: Any, base_dir: Path | None) -> bool:
    if not isinstance(value, str) or not value.strip():
        return False
    path = Path(value)
    if not path.is_absolute() and base_dir is not None:
        path = base_dir / path
    return path.is_file()


def validate_capture_records(
    records: Iterable[Mapping[str, Any]],
    *,
    minimum_depth_valid_ratio: float = 0.70,
    formal: bool = True,
    formal_record_count_range: Sequence[int] = (500, 800),
    empty_turntable_record_count_range: Sequence[int] = (90, 110),
    maximum_sync_delta_ms: float = 40.0,
    base_dir: Path | None = None,
) -> dict[str, int]:
    if not math.isfinite(minimum_depth_valid_ratio) or not 0.0 <= minimum_depth_valid_ratio <= 1.0:
        raise ValueError("minimum_depth_valid_ratio must be finite and between zero and one")
    if not math.isfinite(maximum_sync_delta_ms) or maximum_sync_delta_ms < 0.0:
        raise ValueError("maximum_sync_delta_ms must be finite and non-negative")
    formal_min, formal_max = _range(formal_record_count_range, "formal_record_count_range")
    empty_min, empty_max = _range(
        empty_turntable_record_count_range,
        "empty_turntable_record_count_range",
    )
    root = Path(base_dir) if base_dir is not None else None
    materialized = list(records)
    if not materialized:
        raise QualityGateError("empty capture record set is forbidden")

    sessions: set[str] = set()
    failures: list[str] = []
    empty_count = 0
    for index, record in enumerate(materialized, start=1):
        if not isinstance(record, Mapping):
            failures.append(f"record {index}: capture record must be an object")
            continue

        session_id = record.get("session_id")
        if isinstance(session_id, str) and session_id.strip():
            sessions.add(session_id)
        else:
            failures.append(f"record {index}: missing session_id")

        source = record.get("source")
        if formal and source != "formal_synchronized":
            failures.append(
                f"record {index}: source {source!r} is not formal_synchronized and is forbidden in formal training"
            )

        sample_type = record.get("sample_type")
        if sample_type == "empty_turntable":
            empty_count += 1
        elif formal and sample_type != "object":
            failures.append(f"record {index}: sample_type must be 'object' or 'empty_turntable'")

        violations: list[str] = []
        depth_ratio = _finite(record.get("roi_depth_valid_ratio"))
        if depth_ratio is None:
            violations.append("ROI depth valid ratio must be finite")
        elif not 0.0 <= depth_ratio <= 1.0:
            violations.append("ROI depth valid ratio must be between zero and one")
        elif depth_ratio < minimum_depth_valid_ratio:
            violations.append(
                f"depth valid ratio {depth_ratio:g} is below {minimum_depth_valid_ratio:g}"
            )

        if formal:
            valid_pixels = _nonnegative_int(record.get("roi_depth_valid_pixels"))
            total_pixels = _nonnegative_int(record.get("roi_depth_total_pixels"))
            if valid_pixels is None or total_pixels is None or total_pixels <= 0 or valid_pixels > total_pixels:
                violations.append("ROI depth pixel counts must be finite non-negative capture values")
            elif depth_ratio is not None:
                measured_ratio = valid_pixels / total_pixels
                if not math.isclose(depth_ratio, measured_ratio, rel_tol=0.0, abs_tol=1e-9):
                    violations.append("ROI depth ratio does not match capture pixel counts")

        if record.get("pose_matched") is not True:
            violations.append("pose mismatch")
        if record.get("stationary") is not True:
            violations.append("capture is not stationary")

        if formal:
            if not _snapshot_is_stationary(record.get("motion_before")) or not _snapshot_is_stationary(
                record.get("motion_after")
            ):
                violations.append("stationary capture evidence shows motion or fault")

            pose_error = record.get("pose_error")
            pose_tolerance = record.get("pose_tolerance")
            pose_evidence_valid = isinstance(pose_error, Mapping) and isinstance(pose_tolerance, Mapping)
            pose_exceeded = False
            if pose_evidence_valid:
                for field in ("height_mm", "pan_deg", "tilt_deg"):
                    error = _finite(pose_error.get(field))
                    tolerance = _finite(pose_tolerance.get(field))
                    if error is None or tolerance is None or error < 0.0 or tolerance < 0.0:
                        pose_evidence_valid = False
                        break
                    pose_exceeded |= error > tolerance + 1e-12
            if not pose_evidence_valid:
                violations.append("pose capture evidence must contain finite errors and tolerances")
            elif pose_exceeded:
                violations.append("pose error exceeds capture tolerance")

            for field in ("image_path", "depth_path"):
                if not _artifact_exists(record.get(field), root):
                    violations.append(f"{field} does not exist")

            timestamps = {
                field: _finite(record.get(field))
                for field in (
                    "rgb_hardware_timestamp_us",
                    "depth_hardware_timestamp_us",
                    "sync_delta_ms",
                    "max_sync_delta_ms",
                )
            }
            if any(value is None or value < 0.0 for value in timestamps.values()):
                violations.append("synchronization timestamps and delta must be finite and non-negative")
            else:
                measured_delta = abs(
                    timestamps["rgb_hardware_timestamp_us"] - timestamps["depth_hardware_timestamp_us"]
                ) / 1000.0
                if not math.isclose(timestamps["sync_delta_ms"], measured_delta, rel_tol=0.0, abs_tol=1e-9):
                    violations.append("sync delta does not match hardware timestamps")
                allowed_delta = min(maximum_sync_delta_ms, timestamps["max_sync_delta_ms"])
                if timestamps["sync_delta_ms"] > allowed_delta + 1e-12:
                    violations.append(
                        f"sync delta {timestamps['sync_delta_ms']:g} ms exceeds {allowed_delta:g} ms"
                    )
            if _nonnegative_int(record.get("rgb_frame_index")) is None or _nonnegative_int(
                record.get("depth_frame_index")
            ) is None:
                violations.append("RGB/depth frame numbers must be finite non-negative integers")
            if record.get("synchronized") is not True:
                violations.append("capture is not marked synchronized")
            if record.get("registration") != "depth_to_color_openni":
                violations.append("depth-to-color registration evidence is missing")

        if violations:
            failures.append(f"record {index}: " + "; ".join(violations))

    record_count = len(materialized)
    if formal and not formal_min <= record_count <= formal_max:
        failures.append(
            f"formal dataset record count {record_count} is outside required range {formal_min}..{formal_max}"
        )
    if formal and not empty_min <= empty_count <= empty_max:
        failures.append(
            f"empty_turntable record count {empty_count} is outside required range {empty_min}..{empty_max}"
        )

    if failures:
        raise QualityGateError(" | ".join(failures))
    return {
        "records": record_count,
        "sessions": len(sessions),
        "empty_turntable_records": empty_count,
    }
