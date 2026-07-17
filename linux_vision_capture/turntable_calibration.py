#!/usr/bin/env python3
"""Versioned turntable ROI calibration parsing and validation."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Mapping, Sequence


SCHEMA_NAME = "turntable_roi"
SCHEMA_VERSION = 1
ROI_DIAMETER_MM = 250.0
ROI_RADIUS_MM = 125.0
ROI_EDGE_MARGIN_MM = 3.0
ROI_MIN_HEIGHT_MM = 5.0
ROI_MAX_HEIGHT_MM = 400.0
POSE_HEIGHT_CANDIDATES_MM = (365.0, 375.0, 385.0, 390.0)
POSE_TILT_CANDIDATES_DEG = (45.0, 60.0, 62.0, 65.0, 70.0)
DEFAULT_HEIGHT_TOLERANCE_MM = 0.5
DEFAULT_PAN_TOLERANCE_DEG = 0.5
DEFAULT_TILT_TOLERANCE_DEG = 0.5


class CalibrationError(ValueError):
    """Raised when turntable calibration data is invalid or out of tolerance."""


@dataclass(frozen=True)
class TurntableAxis:
    point_mm: tuple[float, float, float]
    direction: tuple[float, float, float]
    angle_sign: int = 1


@dataclass(frozen=True)
class TurntablePose:
    height_mm: float
    pan_deg: float
    tilt_deg: float


@dataclass(frozen=True)
class CylindricalROI:
    diameter_mm: float
    radius_mm: float
    edge_margin_mm: float
    min_height_mm: float
    max_height_mm: float

    @property
    def effective_radius_mm(self) -> float:
        return self.radius_mm - self.edge_margin_mm


@dataclass(frozen=True)
class PoseTolerance:
    height_mm: float = DEFAULT_HEIGHT_TOLERANCE_MM
    pan_deg: float = DEFAULT_PAN_TOLERANCE_DEG
    tilt_deg: float = DEFAULT_TILT_TOLERANCE_DEG


@dataclass(frozen=True)
class TurntableROI:
    version: int
    axis: TurntableAxis
    pose: TurntablePose
    roi: CylindricalROI
    pose_tolerance: PoseTolerance


@dataclass(frozen=True)
class PoseToleranceResult:
    height_error_mm: float
    pan_error_deg: float
    tilt_error_deg: float
    within_tolerance: bool


def _mapping(value: Any, field: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise CalibrationError(f"{field} must be an object")
    return value


def _reject_unknown(data: Mapping[str, Any], allowed: set[str], field: str) -> None:
    unknown = sorted(set(data) - allowed)
    if unknown:
        raise CalibrationError(f"unknown {field} field(s): {', '.join(unknown)}")


def _finite_number(value: Any, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CalibrationError(f"{field} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise CalibrationError(f"{field} must be a finite number")
    return result


def _vector3(value: Any, field: str) -> tuple[float, float, float]:
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence) or len(value) != 3:
        raise CalibrationError(f"{field} must contain exactly three numbers")
    values = tuple(_finite_number(component, field) for component in value)
    return values[0], values[1], values[2]


def _unit_vector(value: Any, field: str) -> tuple[float, float, float]:
    vector = _vector3(value, field)
    norm = math.sqrt(sum(component * component for component in vector))
    if norm <= 1e-12:
        raise CalibrationError(f"{field} must be non-zero")
    return vector[0] / norm, vector[1] / norm, vector[2] / norm


def _angle_sign(value: Any) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value not in (-1, 1):
        raise CalibrationError("axis.angle_sign must be integer -1 or 1")
    return int(value)


def _required_number(data: Mapping[str, Any], field: str, prefix: str) -> float:
    if field not in data:
        raise CalibrationError(f"missing {prefix}.{field}")
    return _finite_number(data[field], f"{prefix}.{field}")


def _optional_nonnegative_number(
    data: Mapping[str, Any],
    field: str,
    prefix: str,
    default: float,
) -> float:
    value = default if field not in data else _finite_number(data[field], f"{prefix}.{field}")
    if value < 0.0:
        raise CalibrationError(f"{prefix}.{field} must be non-negative")
    return value


def _require_standard_dimension(data: Mapping[str, Any], field: str, expected: float) -> float:
    value = _required_number(data, field, "roi")
    if not math.isclose(value, expected, rel_tol=0.0, abs_tol=1e-9):
        raise CalibrationError(f"roi.{field} must be {expected:g}")
    return value


def _require_candidate(value: float, candidates: tuple[float, ...], field: str) -> float:
    if not any(math.isclose(value, candidate, rel_tol=0.0, abs_tol=1e-9) for candidate in candidates):
        choices = ", ".join(f"{candidate:g}" for candidate in candidates)
        raise CalibrationError(f"pose.{field} must be one of: {choices}")
    return value


def validate_turntable_roi(data: Mapping[str, Any]) -> TurntableROI:
    """Validate a decoded v1 turntable_roi object without mutating it."""
    root = _mapping(data, "turntable_roi")
    _reject_unknown(
        root,
        {"schema", "version", "schema_version", "units", "axis", "pose", "roi", "pose_tolerance"},
        "turntable_roi",
    )
    if root.get("schema") != SCHEMA_NAME:
        raise CalibrationError(f"schema must be {SCHEMA_NAME!r}")

    version_value = root.get("version", root.get("schema_version"))
    if isinstance(version_value, bool) or not isinstance(version_value, int):
        raise CalibrationError("version must be an integer")
    if version_value != SCHEMA_VERSION:
        raise CalibrationError(f"unsupported turntable_roi version: {version_value}")
    if "version" in root and "schema_version" in root and root["version"] != root["schema_version"]:
        raise CalibrationError("version and schema_version disagree")
    if root.get("units") != "mm":
        raise CalibrationError("units must be 'mm'")

    axis_data = _mapping(root.get("axis"), "axis")
    _reject_unknown(axis_data, {"point_mm", "direction", "angle_sign"}, "axis")
    if "point_mm" not in axis_data:
        raise CalibrationError("missing axis.point_mm")
    if "direction" not in axis_data:
        raise CalibrationError("missing axis.direction")
    axis = TurntableAxis(
        point_mm=_vector3(axis_data["point_mm"], "axis.point_mm"),
        direction=_unit_vector(axis_data["direction"], "axis.direction"),
        angle_sign=_angle_sign(axis_data.get("angle_sign", 1)),
    )

    pose_data = _mapping(root.get("pose"), "pose")
    _reject_unknown(pose_data, {"height_mm", "pan_deg", "tilt_deg"}, "pose")
    pose = TurntablePose(
        height_mm=_require_candidate(
            _required_number(pose_data, "height_mm", "pose"),
            POSE_HEIGHT_CANDIDATES_MM,
            "height_mm",
        ),
        pan_deg=_required_number(pose_data, "pan_deg", "pose"),
        tilt_deg=_require_candidate(
            _required_number(pose_data, "tilt_deg", "pose"),
            POSE_TILT_CANDIDATES_DEG,
            "tilt_deg",
        ),
    )

    roi_data = _mapping(root.get("roi"), "roi")
    _reject_unknown(
        roi_data,
        {"diameter_mm", "radius_mm", "edge_margin_mm", "min_height_mm", "max_height_mm"},
        "roi",
    )
    roi = CylindricalROI(
        diameter_mm=_require_standard_dimension(roi_data, "diameter_mm", ROI_DIAMETER_MM),
        radius_mm=_require_standard_dimension(roi_data, "radius_mm", ROI_RADIUS_MM),
        edge_margin_mm=_require_standard_dimension(roi_data, "edge_margin_mm", ROI_EDGE_MARGIN_MM),
        min_height_mm=_require_standard_dimension(roi_data, "min_height_mm", ROI_MIN_HEIGHT_MM),
        max_height_mm=_require_standard_dimension(roi_data, "max_height_mm", ROI_MAX_HEIGHT_MM),
    )

    tolerance_data = _mapping(root.get("pose_tolerance", {}), "pose_tolerance")
    _reject_unknown(tolerance_data, {"height_mm", "pan_deg", "tilt_deg"}, "pose_tolerance")
    tolerance = PoseTolerance(
        height_mm=_optional_nonnegative_number(
            tolerance_data, "height_mm", "pose_tolerance", DEFAULT_HEIGHT_TOLERANCE_MM
        ),
        pan_deg=_optional_nonnegative_number(
            tolerance_data, "pan_deg", "pose_tolerance", DEFAULT_PAN_TOLERANCE_DEG
        ),
        tilt_deg=_optional_nonnegative_number(
            tolerance_data, "tilt_deg", "pose_tolerance", DEFAULT_TILT_TOLERANCE_DEG
        ),
    )

    return TurntableROI(
        version=version_value,
        axis=axis,
        pose=pose,
        roi=roi,
        pose_tolerance=tolerance,
    )


def parse_turntable_roi_json(payload: str | bytes | bytearray) -> TurntableROI:
    """Parse and validate JSON text as a pure transformation."""
    try:
        data = json.loads(payload)
    except (json.JSONDecodeError, TypeError, UnicodeDecodeError) as exc:
        raise CalibrationError(f"invalid turntable_roi JSON: {exc}") from exc
    return validate_turntable_roi(_mapping(data, "turntable_roi"))


def load_turntable_roi(source: str | Path | Mapping[str, Any]) -> TurntableROI:
    """Load a calibration path, or validate an already-decoded mapping."""
    if isinstance(source, Mapping):
        return validate_turntable_roi(source)
    path = Path(source)
    try:
        payload = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise CalibrationError(f"cannot read turntable_roi file {path}: {exc}") from exc
    return parse_turntable_roi_json(payload)


def _angle_error_deg(actual: float, reference: float) -> float:
    return abs((actual - reference + 180.0) % 360.0 - 180.0)


def evaluate_pose_tolerance(
    calibration: TurntableROI | Mapping[str, Any],
    *,
    height_mm: float,
    pan_deg: float,
    tilt_deg: float,
) -> PoseToleranceResult:
    """Return fixed-pose errors without raising for an out-of-tolerance pose."""
    if isinstance(calibration, Mapping):
        calibration = validate_turntable_roi(calibration)
    actual_height = _finite_number(height_mm, "height_mm")
    actual_pan = _finite_number(pan_deg, "pan_deg")
    actual_tilt = _finite_number(tilt_deg, "tilt_deg")
    height_error = abs(actual_height - calibration.pose.height_mm)
    pan_error = _angle_error_deg(actual_pan, calibration.pose.pan_deg)
    tilt_error = _angle_error_deg(actual_tilt, calibration.pose.tilt_deg)
    tolerance = calibration.pose_tolerance
    return PoseToleranceResult(
        height_error_mm=height_error,
        pan_error_deg=pan_error,
        tilt_error_deg=tilt_error,
        within_tolerance=(
            height_error <= tolerance.height_mm + 1e-12
            and pan_error <= tolerance.pan_deg + 1e-12
            and tilt_error <= tolerance.tilt_deg + 1e-12
        ),
    )


def validate_pose_tolerance(
    calibration: TurntableROI | Mapping[str, Any],
    *,
    height_mm: float,
    pan_deg: float,
    tilt_deg: float,
) -> PoseToleranceResult:
    """Validate an observed height/pan/tilt pose and return error metrics."""
    if isinstance(calibration, Mapping):
        calibration = validate_turntable_roi(calibration)
    result = evaluate_pose_tolerance(
        calibration,
        height_mm=height_mm,
        pan_deg=pan_deg,
        tilt_deg=tilt_deg,
    )
    tolerance = calibration.pose_tolerance
    if result.height_error_mm > tolerance.height_mm + 1e-12:
        raise CalibrationError(
            f"pose height error {result.height_error_mm:.6g} mm exceeds {tolerance.height_mm:.6g} mm"
        )
    if result.pan_error_deg > tolerance.pan_deg + 1e-12:
        raise CalibrationError(
            f"pose pan error {result.pan_error_deg:.6g} deg exceeds {tolerance.pan_deg:.6g} deg"
        )
    if result.tilt_error_deg > tolerance.tilt_deg + 1e-12:
        raise CalibrationError(
            f"pose tilt error {result.tilt_error_deg:.6g} deg exceeds {tolerance.tilt_deg:.6g} deg"
        )
    return result
