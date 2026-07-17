"""Formal RGB-D/NPU dataset collection with deterministic turntable scheduling.

The collector is deliberately callback-driven at the hardware boundary.  The
same schedule and file contract can therefore be tested on a host and used on
the board with an OpenNI capture callback plus a dashboard motion client.
"""

from __future__ import annotations

from dataclasses import dataclass
import argparse
import hashlib
from ipaddress import ip_address
import json
import math
from pathlib import Path
import time
from typing import Any, Callable, Mapping, Optional, Sequence, Tuple
from urllib import request
from urllib.parse import urlsplit

import numpy as np

from npu.pseudo_labels import TurntableCalibration, generate_pseudo_labels
from npu.quality_gates import validate_capture_records
from turntable_calibration import TurntableROI, load_turntable_roi


ANGLE_STEP_DEG = 5.0
FRAMES_PER_REVOLUTION = 72
EXPOSURE_GROUP_COUNT = 3
MIN_REVOLUTIONS = 2
MAX_REVOLUTIONS = 3
DEFAULT_EMPTY_FRAME_COUNT = 100
FORMAL_ANGLE_TOLERANCE_DEG = 0.3
FORMAL_MOTION_BACKEND = "rtpa"
FORMAL_RTTHREAD_AMP = "rtpa-live"
FORMAL_STEPPER_ABI = "live"
FORMAL_ACTUAL_ANGLE_SOURCE = "rtpa_stepper_abi_live"
FORMAL_MONOTONIC_CLOCK = "perf_counter"
DASHBOARD_SUCCESS_RESULT_CODES = frozenset({"0", "OK", "SUCCESS", "ACCEPTED", "DONE"})
PROJECT_DASHBOARD_HOST = "192.168.3.156"
TRUSTED_EVIDENCE = "trusted_production"
UNTRUSTED_EVIDENCE = "untrusted"
PRODUCTION_EVIDENCE_SOURCE = "production_cli"
INJECTED_EVIDENCE_SOURCE = "callback_injection"
UNSAFE_DASHBOARD_EVIDENCE_SOURCE = "production_cli_unsafe_dashboard"
TRUSTED_DASHBOARD_SOURCE_MODES = frozenset({"trusted_loopback", "trusted_project_host"})


_CAPABILITY_ISSUER = object()


class _RuntimeOnlyCapability:
    __slots__ = ()

    def __new__(cls, issuer: object):
        if issuer is not _CAPABILITY_ISSUER:
            raise TypeError("runtime evidence capabilities are issued only by the CLI")
        return super().__new__(cls)

    def __reduce__(self):
        raise TypeError("runtime evidence capabilities cannot be serialized")

    def __reduce_ex__(self, _protocol: int):
        raise TypeError("runtime evidence capabilities cannot be serialized")


class _DashboardTrustCapability(_RuntimeOnlyCapability):
    __slots__ = ()


class _EvidenceCapability(_RuntimeOnlyCapability):
    __slots__ = ()


@dataclass(frozen=True)
class _DashboardEndpoint:
    base_url: str
    resolved_host: str
    source_mode: str
    _trust_capability: Optional[_DashboardTrustCapability]


@dataclass(frozen=True)
class _EvidenceProvenance:
    trust: str
    source: str
    dashboard_url: Optional[str]
    dashboard_resolved_host: Optional[str]
    dashboard_source_mode: str


def _resolve_dashboard_endpoint(base_url: str, *, allow_unsafe: bool) -> _DashboardEndpoint:
    try:
        parsed = urlsplit(str(base_url))
        _ = parsed.port
    except ValueError as exc:
        raise ValueError("dashboard URL is invalid") from exc
    if parsed.scheme not in {"http", "https"} or not parsed.netloc:
        raise ValueError("dashboard URL must be an absolute HTTP(S) URL")
    if parsed.username is not None or parsed.password is not None:
        raise ValueError("dashboard URL must not contain credentials")
    if parsed.query or parsed.fragment or parsed.path not in {"", "/"}:
        raise ValueError("dashboard URL must not contain a path, query, or fragment")
    resolved_host = (parsed.hostname or "").rstrip(".").lower()
    if not resolved_host:
        raise ValueError("dashboard URL is missing a host")
    try:
        is_loopback = ip_address(resolved_host).is_loopback
    except ValueError:
        is_loopback = resolved_host == "localhost"

    if is_loopback:
        source_mode = "trusted_loopback"
        trust_capability: Optional[_DashboardTrustCapability] = _DashboardTrustCapability(
            _CAPABILITY_ISSUER
        )
    elif resolved_host == PROJECT_DASHBOARD_HOST:
        source_mode = "trusted_project_host"
        trust_capability = _DashboardTrustCapability(_CAPABILITY_ISSUER)
    else:
        if not allow_unsafe:
            raise ValueError(
                "custom dashboard hosts require --unsafe-dashboard-host and are never formal-training eligible"
            )
        source_mode = "unsafe_custom_host"
        trust_capability = None

    normalized_url = str(base_url).rstrip("/")
    return _DashboardEndpoint(
        base_url=normalized_url,
        resolved_host=resolved_host,
        source_mode=source_mode,
        _trust_capability=trust_capability,
    )


def _injected_provenance() -> _EvidenceProvenance:
    return _EvidenceProvenance(
        trust=UNTRUSTED_EVIDENCE,
        source=INJECTED_EVIDENCE_SOURCE,
        dashboard_url=None,
        dashboard_resolved_host=None,
        dashboard_source_mode="injected_callbacks",
    )


def _eligibility_reason(provenance: _EvidenceProvenance, eligible: bool) -> str:
    if eligible:
        return "trusted production CLI motion and capture adapters"
    if provenance.source == UNSAFE_DASHBOARD_EVIDENCE_SOURCE:
        return "unsafe custom dashboard hosts are test-only and never formal-training eligible"
    return "injected callbacks are untrusted test evidence and cannot produce formal training data"


def _provenance_fields(provenance: _EvidenceProvenance) -> dict[str, Any]:
    return {
        "evidence_trust": provenance.trust,
        "evidence_source": provenance.source,
        "dashboard_url": provenance.dashboard_url,
        "dashboard_resolved_host": provenance.dashboard_resolved_host,
        "dashboard_source_mode": provenance.dashboard_source_mode,
    }


@dataclass(frozen=True)
class FormalCaptureConfig:
    """Fixed formal collection rules and explicitly supplied exposure groups."""

    exposure_groups: Tuple[Any, Any, Any]
    revolutions_per_exposure: int = MIN_REVOLUTIONS
    empty_turntable_frames: int = DEFAULT_EMPTY_FRAME_COUNT

    def __post_init__(self) -> None:
        if len(self.exposure_groups) != EXPOSURE_GROUP_COUNT:
            raise ValueError("formal collection requires exactly three exposure groups")
        if self.revolutions_per_exposure not in (MIN_REVOLUTIONS, MAX_REVOLUTIONS):
            raise ValueError("revolutions_per_exposure must be 2 or 3")
        if self.empty_turntable_frames < 0:
            raise ValueError("empty_turntable_frames must be non-negative")


@dataclass(frozen=True)
class CaptureStep:
    sequence_index: int
    sample_type: str
    exposure_index: int
    exposure: Any
    revolution_index: int
    angle_index: int
    angle_deg: float


@dataclass(frozen=True)
class CapturePaths:
    rgb: Path
    depth_preview: Path
    depth_raw: Path
    ply: Path
    dense_npz: Path
    label_npz: Path


CaptureCallback = Callable[[CaptureStep, CapturePaths], Mapping[str, Any]]
MoveCallback = Callable[[float], Mapping[str, Any]]
SnapshotCallback = Callable[[], Mapping[str, Any]]
PhaseTransitionCallback = Callable[[str], None]


class _ProductionCaptureAdapter:
    __slots__ = ("_calibration_path", "_evidence_capability", "_evidence_provenance")

    def __init__(
        self,
        calibration_path: Path,
        provenance: _EvidenceProvenance,
        capability: Optional[_EvidenceCapability],
        *,
        issuer: object,
    ) -> None:
        if issuer is not _CAPABILITY_ISSUER:
            raise TypeError("production capture adapter is created only by the CLI adapter factory")
        self._calibration_path = calibration_path
        self._evidence_provenance = provenance
        self._evidence_capability = capability

    def __call__(self, step: CaptureStep, paths: CapturePaths) -> Mapping[str, Any]:
        return xtion_capture_callback(
            step,
            paths,
            turntable_roi_path=self._calibration_path,
        )


def _collector_evidence_source(
    capture_func: CaptureCallback,
    move_func: MoveCallback,
    snapshot_func: SnapshotCallback,
) -> tuple[_EvidenceProvenance, Optional[_EvidenceCapability]]:
    if type(capture_func) is not _ProductionCaptureAdapter:
        return _injected_provenance(), None
    motion_client = getattr(move_func, "__self__", None)
    snapshot_client = getattr(snapshot_func, "__self__", None)
    if (
        type(motion_client) is not DashboardMotionClient
        or snapshot_client is not motion_client
        or getattr(move_func, "__func__", None) is not DashboardMotionClient.move_to_angle
        or getattr(snapshot_func, "__func__", None) is not DashboardMotionClient.snapshot
    ):
        return _injected_provenance(), None
    capture_provenance = capture_func._evidence_provenance
    motion_provenance = getattr(motion_client, "_evidence_provenance", None)
    if capture_provenance is not motion_provenance:
        return _injected_provenance(), None
    capture_capability = capture_func._evidence_capability
    motion_capability = getattr(motion_client, "_evidence_capability", None)
    if capture_capability is not motion_capability:
        return _injected_provenance(), None
    if capture_capability is not None and type(capture_capability) is not _EvidenceCapability:
        return _injected_provenance(), None
    return capture_provenance, capture_capability


def build_capture_schedule(config: FormalCaptureConfig) -> list[CaptureStep]:
    """Build empty-frame and object-frame steps in a stable, auditable order."""
    steps: list[CaptureStep] = []
    sequence = 0
    for _ in range(config.empty_turntable_frames):
        steps.append(
            CaptureStep(
                sequence_index=sequence,
                sample_type="empty_turntable",
                exposure_index=0,
                exposure=config.exposure_groups[0],
                revolution_index=0,
                angle_index=0,
                angle_deg=0.0,
            )
        )
        sequence += 1

    for exposure_index, exposure in enumerate(config.exposure_groups):
        for revolution_index in range(config.revolutions_per_exposure):
            for angle_index in range(FRAMES_PER_REVOLUTION):
                steps.append(
                    CaptureStep(
                        sequence_index=sequence,
                        sample_type="object",
                        exposure_index=exposure_index,
                        exposure=exposure,
                        revolution_index=revolution_index,
                        angle_index=angle_index,
                        angle_deg=angle_index * ANGLE_STEP_DEG,
                    )
                )
                sequence += 1
    return steps


def validate_formal_schedule(records: Sequence[Mapping[str, Any]]) -> dict[str, int]:
    """Validate the exact 5-degree/exposure/revolution distribution."""
    object_records = [record for record in records if record.get("sample_type") == "object"]
    if not object_records:
        raise ValueError("formal schedule contains no object records")
    grouped: dict[Tuple[int, int], list[Mapping[str, Any]]] = {}
    exposure_indices: set[int] = set()
    revolutions_by_exposure: dict[int, set[int]] = {}
    for record in object_records:
        try:
            exposure_index = int(record["exposure_index"])
            revolution_index = int(record["revolution_index"])
            angle_index = int(record["angle_index"])
            angle_deg = float(record["angle_deg"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("formal schedule record is missing numeric distribution fields") from exc
        if any(isinstance(record.get(key), bool) for key in ("exposure_index", "revolution_index", "angle_index")):
            raise ValueError("formal schedule indices must be integers")
        if exposure_index < 0 or revolution_index < 0 or not 0 <= angle_index < FRAMES_PER_REVOLUTION:
            raise ValueError("formal schedule index is outside the allowed range")
        expected_angle = angle_index * ANGLE_STEP_DEG
        if not math.isclose(angle_deg, expected_angle, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("formal schedule angle does not match its 5-degree angle_index")
        exposure_indices.add(exposure_index)
        revolutions_by_exposure.setdefault(exposure_index, set()).add(revolution_index)
        grouped.setdefault((exposure_index, revolution_index), []).append(record)

    if exposure_indices != set(range(EXPOSURE_GROUP_COUNT)):
        raise ValueError("formal schedule must contain exactly three exposure groups")
    revolution_counts = {len(values) for values in revolutions_by_exposure.values()}
    if len(revolution_counts) != 1:
        raise ValueError("formal schedule exposure groups must contain the same revolution count")
    revolutions = revolution_counts.pop()
    if revolutions not in (MIN_REVOLUTIONS, MAX_REVOLUTIONS):
        raise ValueError("formal schedule must contain 2 or 3 revolutions per exposure")
    for exposure_index, values in revolutions_by_exposure.items():
        if values != set(range(revolutions)):
            raise ValueError(
                "formal schedule revolution indices must be contiguous for exposure "
                + str(exposure_index)
            )
    expected_angles = set(range(FRAMES_PER_REVOLUTION))
    for key, group in grouped.items():
        angle_indices = [int(record["angle_index"]) for record in group]
        if len(angle_indices) != FRAMES_PER_REVOLUTION or set(angle_indices) != expected_angles:
            raise ValueError(
                "formal schedule revolution must contain 72 unique 5-degree frames: "
                + str(key)
            )
    return {
        "object_records": len(object_records),
        "exposure_groups": EXPOSURE_GROUP_COUNT,
        "revolutions_per_exposure": revolutions,
        "frames_per_revolution": FRAMES_PER_REVOLUTION,
    }


def validate_formal_training_source(
    session: Mapping[str, Any],
    records: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Reject persisted formal data unless its production source fields agree."""
    if session.get("formal_training_eligible") is not True:
        raise RuntimeError("session is not formal-training eligible")
    if session.get("state") != "complete":
        raise RuntimeError("formal-training eligible session is not complete")
    if session.get("evidence_trust") != TRUSTED_EVIDENCE:
        raise RuntimeError("formal-training eligible session is not trusted production evidence")
    if session.get("evidence_source") != PRODUCTION_EVIDENCE_SOURCE:
        raise RuntimeError("formal-training eligible session does not use the production CLI source")
    source_mode = session.get("dashboard_source_mode")
    if source_mode not in TRUSTED_DASHBOARD_SOURCE_MODES:
        raise RuntimeError("formal-training eligible session has an untrusted dashboard source mode")
    dashboard_url = session.get("dashboard_url")
    if not isinstance(dashboard_url, str):
        raise RuntimeError("formal-training eligible session is missing its dashboard URL")
    endpoint = _resolve_dashboard_endpoint(dashboard_url, allow_unsafe=False)
    if endpoint.resolved_host != session.get("dashboard_resolved_host"):
        raise RuntimeError("formal-training dashboard resolved host is inconsistent")
    if endpoint.source_mode != source_mode:
        raise RuntimeError("formal-training dashboard source mode is inconsistent")
    if not records:
        raise RuntimeError("formal-training manifest is empty")
    angle_evidence_quality = validate_formal_angle_evidence(records)

    calibration_sha256 = session.get("calibration_sha256")
    if (
        not isinstance(calibration_sha256, str)
        or len(calibration_sha256) != 64
        or any(character not in "0123456789abcdef" for character in calibration_sha256.lower())
    ):
        raise RuntimeError("formal-training session has invalid calibration_sha256")
    calibration_source_path = session.get("calibration_source_path")
    if not isinstance(calibration_source_path, str) or not calibration_source_path:
        raise RuntimeError("formal-training session is missing calibration_source_path")

    consistency_fields = (
        "formal_training_eligible",
        "formal_training_eligibility_reason",
        "evidence_trust",
        "evidence_source",
        "dashboard_url",
        "dashboard_resolved_host",
        "dashboard_source_mode",
    )
    for index, record in enumerate(records):
        for key in consistency_fields:
            if record.get(key) != session.get(key):
                raise RuntimeError(
                    f"formal-training manifest record {index} has inconsistent {key}"
                )
        calibration_fields = {
            "calibration_path": session.get("calibration_path"),
            "calibration_snapshot_path": session.get("calibration_snapshot_path"),
            "npu_calibration_path": session.get("npu_calibration_path"),
            "calibration_source_path": calibration_source_path,
            "calibration_sha256": calibration_sha256,
            "roi_depth_calibration_source_path": calibration_source_path,
            "roi_depth_calibration_sha256": calibration_sha256,
            "pseudo_label_calibration_source_path": calibration_source_path,
            "pseudo_label_calibration_sha256": calibration_sha256,
        }
        for key, expected in calibration_fields.items():
            if record.get(key) != expected:
                raise RuntimeError(
                    f"formal-training manifest record {index} has inconsistent {key}"
                )
    return {
        "records": len(records),
        "evidence_trust": TRUSTED_EVIDENCE,
        "evidence_source": PRODUCTION_EVIDENCE_SOURCE,
        "dashboard_source_mode": source_mode,
        "angle_evidence_quality": angle_evidence_quality,
        "calibration_sha256": calibration_sha256,
    }


def npu_calibration_from_turntable_roi(
    calibration: TurntableROI | Mapping[str, Any],
) -> dict[str, Any]:
    """Convert turntable ROI calibration to the dense-label calibration contract."""
    roi = load_turntable_roi(calibration) if isinstance(calibration, Mapping) else calibration
    if not isinstance(roi, TurntableROI):
        raise TypeError("calibration must be TurntableROI or a turntable_roi mapping")
    normal = np.asarray(roi.axis.direction, dtype=np.float64)
    normal /= np.linalg.norm(normal)
    return {
        "schema": "npu_turntable_calibration",
        "version": 1,
        "units": "mm",
        "source_schema": "turntable_roi",
        "center_world_mm": [float(value) for value in roi.axis.point_mm],
        "plane_normal_world": [float(value) for value in normal],
        "radius_mm": float(roi.roi.effective_radius_mm),
        "axis_direction_world": [float(value) for value in normal],
        "angle_sign": int(roi.axis.angle_sign),
        "pose": {
            "height_mm": float(roi.pose.height_mm),
            "pan_deg": float(roi.pose.pan_deg),
            "tilt_deg": float(roi.pose.tilt_deg),
        },
        "roi": {
            "diameter_mm": float(roi.roi.diameter_mm),
            "radius_mm": float(roi.roi.radius_mm),
            "edge_margin_mm": float(roi.roi.edge_margin_mm),
            "min_height_mm": float(roi.roi.min_height_mm),
            "max_height_mm": float(roi.roi.max_height_mm),
        },
        "axis_convention": "axis_direction_is_turntable_plane_normal",
    }


def write_npu_calibration(path: Path, calibration: TurntableROI | Mapping[str, Any]) -> dict[str, Any]:
    payload = npu_calibration_from_turntable_roi(calibration)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name("." + path.name + ".tmp")
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)
    return payload


def _relative(path: Path, root: Path) -> str:
    try:
        return str(path.resolve().relative_to(root.resolve()))
    except ValueError:
        return str(path)


def _sha256_bytes(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


def _sha256_file(path: Path) -> str:
    return _sha256_bytes(path.read_bytes())


def _monotonic_observation_after(previous_ns: int, context: str) -> int:
    current_ns = time.perf_counter_ns()
    if current_ns < previous_ns:
        raise RuntimeError(context)
    for _ in range(1000):
        if current_ns > previous_ns:
            return current_ns
        time.sleep(0)
        current_ns = time.perf_counter_ns()
        if current_ns < previous_ns:
            raise RuntimeError(context)
    raise RuntimeError("monotonic clock did not advance for formal capture evidence")


def _capture_calibration_source_path(stats: Mapping[str, Any]) -> Path:
    evidence = stats.get("roi_depth_evidence")
    if not isinstance(evidence, Mapping):
        raise RuntimeError("formal capture is missing ROI depth calibration evidence")
    value = evidence.get("calibration_path")
    if not isinstance(value, (str, Path)) or not str(value):
        raise RuntimeError("formal capture ROI depth evidence is missing calibration_path")
    try:
        return Path(value).expanduser().resolve(strict=True)
    except OSError as exc:
        raise RuntimeError("formal capture ROI depth calibration_path is unavailable") from exc


def _stationary(snapshot: Mapping[str, Any]) -> bool:
    motion = snapshot.get("motion")
    if not isinstance(motion, Mapping) or not motion:
        return False
    states = [value for value in motion.values() if isinstance(value, Mapping)]
    return bool(states) and all(
        value.get("moving") is False and value.get("fault") is False
        for value in states
    )


def _angle_error_deg(actual_angle_deg: float, requested_angle_deg: float) -> float:
    return (actual_angle_deg - requested_angle_deg + 180.0) % 360.0 - 180.0


def _optional_nonnegative_int(mapping: Mapping[str, Any], key: str, context: str) -> Optional[int]:
    if key not in mapping or mapping.get(key) is None:
        return None
    value = mapping.get(key)
    if isinstance(value, bool):
        raise RuntimeError(f"{context} {key} must be a non-negative integer")
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"{context} {key} must be a non-negative integer") from exc
    if result < 0 or isinstance(value, float) and not value.is_integer():
        raise RuntimeError(f"{context} {key} must be a non-negative integer")
    return result


def _command_pair(mapping: Mapping[str, Any], context: str) -> dict[str, int]:
    if "turntable_command_seq" in mapping or "turntable_command_ack" in mapping:
        sequence_key = "turntable_command_seq"
        ack_key = "turntable_command_ack"
    else:
        sequence_key = "command_seq"
        ack_key = "command_ack"
    command_seq = _optional_nonnegative_int(mapping, sequence_key, context)
    command_ack = _optional_nonnegative_int(mapping, ack_key, context)
    if command_seq is None:
        raise RuntimeError(f"{context} is missing {sequence_key}")
    if command_ack is None:
        raise RuntimeError(f"{context} is missing {ack_key}")
    if command_ack != command_seq:
        raise RuntimeError(
            f"{context} command_ack={command_ack} does not match command_seq={command_seq}"
        )
    return {"command_seq": command_seq, "command_ack": command_ack}


def _move_command_evidence(move_result: Mapping[str, Any]) -> dict[str, int]:
    candidates: list[Mapping[str, Any]] = [move_result]
    for key in ("angle_evidence", "turntable"):
        value = move_result.get(key)
        if isinstance(value, Mapping):
            candidates.append(value)
    motion = move_result.get("motion")
    if isinstance(motion, Mapping) and isinstance(motion.get("turntable"), Mapping):
        candidates.append(motion["turntable"])
    results = move_result.get("results")
    if isinstance(results, Mapping) and isinstance(results.get("turntable"), Mapping):
        candidates.append(results["turntable"])
    for candidate in candidates:
        if any(
            key in candidate
            for key in (
                "turntable_command_seq",
                "turntable_command_ack",
                "command_seq",
                "command_ack",
            )
        ):
            return _command_pair(candidate, "turntable move result")
    raise RuntimeError("turntable move result is missing command_seq and command_ack")


def _formal_runtime_evidence(snapshot: Mapping[str, Any]) -> dict[str, str]:
    rtthread = snapshot.get("rtthread")
    if not isinstance(rtthread, Mapping):
        raise RuntimeError("formal capture requires RT runtime evidence with amp=rtpa-live")
    amp = rtthread.get("amp")
    if amp != FORMAL_RTTHREAD_AMP:
        raise RuntimeError(
            f"formal capture requires RT runtime amp={FORMAL_RTTHREAD_AMP}; got {amp!r}"
        )
    stepper_abi = rtthread.get("stepper_abi")
    if stepper_abi != FORMAL_STEPPER_ABI:
        raise RuntimeError(
            f"formal capture requires stepper ABI={FORMAL_STEPPER_ABI}; got {stepper_abi!r}"
        )
    return {"rtthread_amp": str(amp), "stepper_abi": str(stepper_abi)}


def _formal_move_backend(move_result: Mapping[str, Any]) -> str:
    backend = move_result.get("backend")
    if backend != FORMAL_MOTION_BACKEND:
        raise RuntimeError(
            f"formal capture requires motion backend={FORMAL_MOTION_BACKEND}; got {backend!r}"
        )
    return str(backend)


def _move_confirmation_evidence(move_result: Mapping[str, Any]) -> dict[str, Any]:
    command = _move_command_evidence(move_result)
    previous_command_seq = _optional_nonnegative_int(
        move_result,
        "previous_command_seq",
        "turntable move result",
    )
    if previous_command_seq is None:
        raise RuntimeError("turntable move result is missing previous_command_seq")
    if previous_command_seq == command["command_seq"]:
        raise RuntimeError("turntable move result is not associated with a new current command")
    observed_unix_ns = _optional_nonnegative_int(
        move_result,
        "angle_feedback_observed_unix_ns",
        "turntable move result",
    )
    if observed_unix_ns is None or observed_unix_ns <= 0:
        raise RuntimeError("turntable move result is missing confirmation time")
    observed_monotonic_ns = _optional_nonnegative_int(
        move_result,
        "angle_feedback_observed_monotonic_ns",
        "turntable move result",
    )
    if observed_monotonic_ns is None or observed_monotonic_ns <= 0:
        raise RuntimeError("turntable move result is missing monotonic confirmation time")
    monotonic_clock = move_result.get("angle_feedback_monotonic_clock")
    if monotonic_clock != FORMAL_MONOTONIC_CLOCK:
        raise RuntimeError(
            f"turntable move result monotonic clock must be {FORMAL_MONOTONIC_CLOCK}"
        )
    return {
        "backend": _formal_move_backend(move_result),
        **command,
        "previous_command_seq": previous_command_seq,
        "confirmed_unix_ns": observed_unix_ns,
        "confirmed_monotonic_ns": observed_monotonic_ns,
        "monotonic_clock": str(monotonic_clock),
    }


def _turntable_angle_evidence(
    snapshot: Mapping[str, Any],
    requested_angle_deg: float,
    *,
    expected_command_seq: int,
) -> dict[str, Any]:
    motion = snapshot.get("motion")
    if not isinstance(motion, Mapping):
        raise RuntimeError("motion snapshot is missing turntable angle evidence")
    axis = motion.get("turntable")
    if not isinstance(axis, Mapping):
        raise RuntimeError("motion snapshot is missing turntable angle evidence")
    if axis.get("moving") is not False:
        if axis.get("moving") is True:
            raise RuntimeError("turntable is moving; formal capture angle evidence is invalid")
        raise RuntimeError("turntable moving state is missing from formal capture angle evidence")
    if axis.get("fault") is not False:
        raise RuntimeError("turntable is faulted or fault state is missing")
    if any(axis.get(key) is True for key in ("feedback_stale", "position_stale", "status_stale", "stale")):
        raise RuntimeError("turntable actual feedback is stale")
    if axis.get("target_confirm_pending") is True:
        raise RuntimeError("turntable actual feedback is stale: target confirmation is pending")

    actual_value = axis.get("actual")
    if actual_value is None or isinstance(actual_value, bool):
        raise RuntimeError("missing turntable actual feedback")
    try:
        actual_angle_deg = float(actual_value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError("turntable actual feedback must be finite") from exc
    if not math.isfinite(actual_angle_deg):
        raise RuntimeError("turntable actual feedback must be finite")

    command = _command_pair(axis, "turntable angle evidence")
    command_seq = command["command_seq"]
    command_ack = command["command_ack"]
    if command_seq != expected_command_seq:
        raise RuntimeError(
            "turntable actual feedback is stale: "
            f"command_seq={command_seq} expected={expected_command_seq}"
        )

    error_deg = _angle_error_deg(actual_angle_deg, float(requested_angle_deg))
    if abs(error_deg) > FORMAL_ANGLE_TOLERANCE_DEG + 1e-12:
        raise RuntimeError(
            f"turntable angle error {abs(error_deg):g} deg exceeds "
            f"{FORMAL_ANGLE_TOLERANCE_DEG:g} deg tolerance"
        )
    return {
        "actual_angle_deg": actual_angle_deg,
        "error_deg": error_deg,
        "command_seq": command_seq,
        "command_ack": command_ack,
    }


def _record_number(record: Mapping[str, Any], key: str, record_index: int) -> float:
    value = record.get(key)
    if isinstance(value, bool):
        raise RuntimeError(f"formal angle evidence record {record_index} has invalid {key}")
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"formal angle evidence record {record_index} has invalid {key}") from exc
    if not math.isfinite(result):
        raise RuntimeError(f"formal angle evidence record {record_index} has invalid {key}")
    return result


def validate_formal_angle_evidence(records: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    """Revalidate persisted formal records from actual turntable feedback."""
    if not records:
        raise RuntimeError("formal angle evidence contains no capture records")
    maximum_abs_error_deg = 0.0
    for index, record in enumerate(records, start=1):
        requested = _record_number(record, "requested_angle_deg", index)
        before_unix_ns = _optional_nonnegative_int(
            record,
            "angle_feedback_before_unix_ns",
            f"formal angle evidence record {index}",
        )
        after_unix_ns = _optional_nonnegative_int(
            record,
            "angle_feedback_after_unix_ns",
            f"formal angle evidence record {index}",
        )
        if (
            before_unix_ns is None
            or after_unix_ns is None
            or before_unix_ns <= 0
            or after_unix_ns <= 0
        ):
            raise RuntimeError(f"formal angle evidence record {index} is missing feedback observation time")
        confirmed_unix_ns = _optional_nonnegative_int(
            record,
            "turntable_command_confirmed_unix_ns",
            f"formal angle evidence record {index}",
        )
        if confirmed_unix_ns is None or confirmed_unix_ns <= 0:
            raise RuntimeError(f"formal angle evidence record {index} is missing command confirmation time")
        before_monotonic_ns = _optional_nonnegative_int(
            record,
            "angle_feedback_before_monotonic_ns",
            f"formal angle evidence record {index}",
        )
        after_monotonic_ns = _optional_nonnegative_int(
            record,
            "angle_feedback_after_monotonic_ns",
            f"formal angle evidence record {index}",
        )
        confirmed_monotonic_ns = _optional_nonnegative_int(
            record,
            "turntable_command_confirmed_monotonic_ns",
            f"formal angle evidence record {index}",
        )
        if (
            before_monotonic_ns is None
            or after_monotonic_ns is None
            or confirmed_monotonic_ns is None
            or min(before_monotonic_ns, after_monotonic_ns, confirmed_monotonic_ns) <= 0
        ):
            raise RuntimeError(f"formal angle evidence record {index} is missing monotonic time evidence")
        if confirmed_monotonic_ns >= before_monotonic_ns:
            raise RuntimeError(f"formal angle evidence record {index} has inconsistent monotonic confirmation time")
        if after_monotonic_ns <= before_monotonic_ns:
            raise RuntimeError(f"formal angle evidence record {index} has inconsistent monotonic observation time")

        command = _command_pair(record, f"formal angle evidence record {index}")
        command_seq = command["command_seq"]
        previous_command_seq = _optional_nonnegative_int(
            record,
            "turntable_previous_command_seq",
            f"formal angle evidence record {index}",
        )
        if previous_command_seq is None:
            raise RuntimeError(f"formal angle evidence record {index} is missing previous command sequence")
        if previous_command_seq == command_seq:
            raise RuntimeError(f"formal angle evidence record {index} is not associated with a new current command")
        if record.get("motion_backend") != FORMAL_MOTION_BACKEND:
            raise RuntimeError(f"formal angle evidence record {index} has invalid motion backend")
        before_runtime = _formal_runtime_evidence(record.get("motion_before", {}))
        after_runtime = _formal_runtime_evidence(record.get("motion_after", {}))
        if before_runtime != after_runtime:
            raise RuntimeError(f"formal angle evidence record {index} changed RT runtime evidence")
        if record.get("rtthread_amp") != before_runtime["rtthread_amp"]:
            raise RuntimeError(f"formal angle evidence record {index} RT runtime does not match motion snapshot")
        if record.get("stepper_abi") != before_runtime["stepper_abi"]:
            raise RuntimeError(f"formal angle evidence record {index} stepper ABI does not match motion snapshot")
        if record.get("actual_angle_source") != FORMAL_ACTUAL_ANGLE_SOURCE:
            raise RuntimeError(f"formal angle evidence record {index} has invalid actual angle source")
        if record.get("angle_feedback_monotonic_clock") != FORMAL_MONOTONIC_CLOCK:
            raise RuntimeError(f"formal angle evidence record {index} has invalid monotonic clock")
        before = _turntable_angle_evidence(
            record.get("motion_before", {}),
            requested,
            expected_command_seq=command_seq,
        )
        after = _turntable_angle_evidence(
            record.get("motion_after", {}),
            requested,
            expected_command_seq=command_seq,
        )
        actual = _record_number(record, "actual_angle_deg", index)
        error = _record_number(record, "error_deg", index)
        if not math.isclose(actual, before["actual_angle_deg"], rel_tol=0.0, abs_tol=1e-9):
            raise RuntimeError(f"formal angle evidence record {index} actual angle does not match motion_before")
        if not math.isclose(error, before["error_deg"], rel_tol=0.0, abs_tol=1e-9):
            raise RuntimeError(f"formal angle evidence record {index} error does not match actual feedback")
        if command["command_ack"] != before["command_ack"] or command["command_ack"] != after["command_ack"]:
            raise RuntimeError(f"formal angle evidence record {index} command ack does not match motion snapshots")
        if not math.isclose(
            _record_number(record, "actual_angle_after_deg", index),
            after["actual_angle_deg"],
            rel_tol=0.0,
            abs_tol=1e-9,
        ):
            raise RuntimeError(f"formal angle evidence record {index} after angle does not match motion_after")
        if not math.isclose(
            _record_number(record, "error_after_deg", index),
            after["error_deg"],
            rel_tol=0.0,
            abs_tol=1e-9,
        ):
            raise RuntimeError(f"formal angle evidence record {index} after error does not match actual feedback")
        maximum_abs_error_deg = max(
            maximum_abs_error_deg,
            abs(before["error_deg"]),
            abs(after["error_deg"]),
        )
    return {
        "records": len(records),
        "maximum_abs_error_deg": maximum_abs_error_deg,
        "tolerance_deg": FORMAL_ANGLE_TOLERANCE_DEG,
    }


def _pose_evidence(snapshot: Mapping[str, Any], roi: TurntableROI) -> Tuple[bool, dict[str, float], dict[str, float]]:
    motion = snapshot.get("motion")
    if not isinstance(motion, Mapping):
        raise RuntimeError("motion snapshot is missing motion axes")
    try:
        height = float(motion["height"]["actual"])
        pan = float(motion["pan"]["actual"])
        tilt = float(motion["tilt"]["actual"])
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError("motion snapshot is missing height/pan/tilt actual values") from exc
    errors = {
        "height_mm": abs(height - roi.pose.height_mm),
        "pan_deg": abs((pan - roi.pose.pan_deg + 180.0) % 360.0 - 180.0),
        "tilt_deg": abs((tilt - roi.pose.tilt_deg + 180.0) % 360.0 - 180.0),
    }
    tolerances = {
        "height_mm": float(roi.pose_tolerance.height_mm),
        "pan_deg": float(roi.pose_tolerance.pan_deg),
        "tilt_deg": float(roi.pose_tolerance.tilt_deg),
    }
    return all(errors[key] <= tolerances[key] + 1e-12 for key in errors), errors, tolerances


def _validate_dense_npz(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    if not path.is_file() or path.stat().st_size <= 0:
        raise RuntimeError("dense NPZ was not created")
    with np.load(path) as payload:
        if "depth_mm" not in payload or "world_points_mm" not in payload:
            raise RuntimeError("dense NPZ must contain depth_mm and world_points_mm")
        depth = np.asarray(payload["depth_mm"])
        points = np.asarray(payload["world_points_mm"])
    if depth.ndim != 2 or points.shape != depth.shape + (3,):
        raise RuntimeError("dense NPZ depth/world_points shapes do not match")
    if not np.isfinite(depth).all() or np.any(depth < 0.0):
        raise RuntimeError("dense NPZ depth_mm must be finite and non-negative")
    valid = depth > 0.0
    if not np.isfinite(points[valid]).all():
        raise RuntimeError("valid depth pixels must have finite world points")
    return depth, points


def _write_labels(path: Path, dense_npz: Path, calibration: Mapping[str, Any]) -> dict[str, int]:
    with np.load(dense_npz) as payload:
        labels = generate_pseudo_labels(
            payload["depth_mm"],
            payload["world_points_mm"],
            TurntableCalibration.from_mapping(calibration),
        )
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        path,
        background=labels.background,
        foreground=labels.foreground,
        ignore=labels.ignore,
        class_ids=labels.class_ids,
    )
    return {
        "background": int(labels.background.sum()),
        "foreground": int(labels.foreground.sum()),
        "ignore": int(labels.ignore.sum()),
    }


class FormalNpuCollector:
    """Collect and persist a formal dataset through injected hardware callbacks."""

    def __init__(
        self,
        *,
        output_dir: Path,
        calibration: Path | str,
        config: FormalCaptureConfig,
        capture_func: CaptureCallback,
        move_func: MoveCallback,
        snapshot_func: SnapshotCallback,
        phase_transition_func: Optional[PhaseTransitionCallback] = None,
    ) -> None:
        self.output_dir = Path(output_dir)
        if not isinstance(calibration, (str, Path)):
            raise TypeError("formal collection calibration must be a source file path")
        try:
            self.calibration_source_path = Path(calibration).expanduser().resolve(strict=True)
        except OSError as exc:
            raise ValueError("formal collection calibration source file is unavailable") from exc
        if not self.calibration_source_path.is_file():
            raise ValueError("formal collection calibration source must be a file")
        self.calibration_source_bytes = self.calibration_source_path.read_bytes()
        self.calibration_sha256 = _sha256_bytes(self.calibration_source_bytes)
        self.roi = load_turntable_roi(self.calibration_source_path)
        self.config = config
        self.capture_func = capture_func
        self.move_func = move_func
        self.snapshot_func = snapshot_func
        self.phase_transition_func = phase_transition_func
        provenance, capability = _collector_evidence_source(
            capture_func,
            move_func,
            snapshot_func,
        )
        if capability is not None and (
            provenance.trust != TRUSTED_EVIDENCE
            or provenance.source != PRODUCTION_EVIDENCE_SOURCE
            or provenance.dashboard_source_mode not in TRUSTED_DASHBOARD_SOURCE_MODES
        ):
            capability = None
        self._evidence_provenance = provenance
        self._evidence_capability = capability

    def _assert_calibration_unchanged(self) -> None:
        try:
            current_sha256 = _sha256_file(self.calibration_source_path)
        except OSError as exc:
            raise RuntimeError("formal calibration source became unavailable") from exc
        if current_sha256 != self.calibration_sha256:
            raise RuntimeError("formal calibration source changed during collection")

    def _validate_capture_calibration(self, stats: Mapping[str, Any]) -> None:
        roi_source_path = _capture_calibration_source_path(stats)
        if roi_source_path != self.calibration_source_path:
            raise RuntimeError(
                "formal capture ROI depth calibration does not match the formal calibration source"
            )

    def _new_session_dir(self, session_id: Optional[str]) -> Path:
        name = session_id or time.strftime("%Y%m%d_%H%M%S")
        candidate = self.output_dir / name
        suffix = 1
        while candidate.exists():
            candidate = self.output_dir / (name + "_" + str(suffix).zfill(2))
            suffix += 1
        candidate.mkdir(parents=True, exist_ok=False)
        return candidate

    @staticmethod
    def _write_session(session_dir: Path, session: Mapping[str, Any], records: Sequence[Mapping[str, Any]]) -> None:
        (session_dir / "session.json").write_text(
            json.dumps(session, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        (session_dir / "manifest.jsonl").write_text(
            "".join(json.dumps(record, ensure_ascii=False) + "\n" for record in records),
            encoding="utf-8",
        )

    def collect(
        self,
        *,
        session_id: Optional[str] = None,
        schedule: Optional[Sequence[CaptureStep]] = None,
        formal_record_count_range: Optional[Sequence[int]] = None,
        empty_record_count_range: Optional[Sequence[int]] = None,
    ) -> dict[str, Any]:
        steps = list(schedule) if schedule is not None else build_capture_schedule(self.config)
        if not steps:
            raise ValueError("formal capture schedule must not be empty")
        empty_steps = [step for step in steps if step.sample_type == "empty_turntable"]
        if len(empty_steps) != self.config.empty_turntable_frames:
            raise ValueError(
                "formal schedule empty-turntable frame count does not match configuration: "
                f"expected {self.config.empty_turntable_frames}, got {len(empty_steps)}"
            )
        preflight_records = [
            {
                "sample_type": step.sample_type,
                "exposure_index": step.exposure_index,
                "revolution_index": step.revolution_index,
                "angle_index": step.angle_index,
                "angle_deg": step.angle_deg,
            }
            for step in steps
        ]
        validate_formal_schedule(preflight_records)

        session_dir = self._new_session_dir(session_id)
        self._assert_calibration_unchanged()
        calibration_payload = npu_calibration_from_turntable_roi(self.roi)
        calibration_snapshot_path = session_dir / "turntable_roi_snapshot.json"
        calibration_snapshot_temporary = calibration_snapshot_path.with_name(
            "." + calibration_snapshot_path.name + ".tmp"
        )
        calibration_snapshot_temporary.write_bytes(self.calibration_source_bytes)
        calibration_snapshot_temporary.replace(calibration_snapshot_path)
        if _sha256_file(calibration_snapshot_path) != self.calibration_sha256:
            raise RuntimeError("formal calibration snapshot SHA256 does not match its source")
        npu_calibration_path = session_dir / "npu_calibration.json"
        write_npu_calibration(npu_calibration_path, self.roi)

        records: list[dict[str, Any]] = []
        initial_eligibility_reason = _eligibility_reason(self._evidence_provenance, False)
        session: dict[str, Any] = {
            "schema_version": 1,
            "session_id": session_dir.name,
            "source": "formal_synchronized",
            "state": "running",
            "formal_training_eligible": False,
            "formal_training_eligibility_reason": initial_eligibility_reason,
            **_provenance_fields(self._evidence_provenance),
            "calibration_path": _relative(calibration_snapshot_path, session_dir),
            "calibration_snapshot_path": _relative(calibration_snapshot_path, session_dir),
            "npu_calibration_path": _relative(npu_calibration_path, session_dir),
            "calibration_source_path": str(self.calibration_source_path),
            "calibration_sha256": self.calibration_sha256,
            "formal_data_collection": {
                "angle_step_deg": ANGLE_STEP_DEG,
                "frames_per_revolution": FRAMES_PER_REVOLUTION,
                "exposure_groups": list(self.config.exposure_groups),
                "revolutions_per_exposure": self.config.revolutions_per_exposure,
                "empty_turntable_frames": self.config.empty_turntable_frames,
            },
            "captures": records,
        }
        self._write_session(session_dir, session, records)

        def fail_evidence(exc: BaseException) -> None:
            session["state"] = "failed"
            session["formal_training_eligible"] = False
            session["failure_reason"] = str(exc)
            self._write_session(session_dir, session, records)

        last_empty_move = False
        last_move_result: Optional[Mapping[str, Any]] = None
        saw_empty_capture = False
        object_phase_started = False
        for step in steps:
            if step.sample_type not in {"object", "empty_turntable"}:
                raise ValueError("capture step sample_type must be object or empty_turntable")
            if step.sample_type == "empty_turntable":
                saw_empty_capture = True
            elif saw_empty_capture and not object_phase_started:
                if self.phase_transition_func is None:
                    raise RuntimeError(
                        "formal collection requires an explicit place_object phase transition"
                    )
                self.phase_transition_func("place_object")
                object_phase_started = True
            if step.sample_type == "empty_turntable" and last_empty_move:
                if last_move_result is None:
                    raise RuntimeError("formal capture is missing the preceding turntable move result")
                move_result = last_move_result
            else:
                try:
                    move_result = self.move_func(float(step.angle_deg))
                    if not isinstance(move_result, Mapping) or move_result.get("ok") is not True:
                        raise RuntimeError("turntable move failed before formal capture")
                except Exception as exc:
                    fail_evidence(exc)
                    raise
                last_move_result = move_result
                last_empty_move = step.sample_type == "empty_turntable"

            try:
                before = dict(self.snapshot_func())
                before_observed_unix_ns = time.time_ns()
                move_confirmation = _move_confirmation_evidence(move_result)
                before_observed_monotonic_ns = _monotonic_observation_after(
                    move_confirmation["confirmed_monotonic_ns"],
                    "turntable monotonic confirmation time is after the before snapshot",
                )
                before_runtime = _formal_runtime_evidence(before)
                before_angle = _turntable_angle_evidence(
                    before,
                    float(step.angle_deg),
                    expected_command_seq=move_confirmation["command_seq"],
                )
                if not _stationary(before):
                    raise RuntimeError("formal capture started while motion was active or faulted")
                pose_matched, pose_error, pose_tolerance = _pose_evidence(before, self.roi)
                if not pose_matched:
                    raise RuntimeError("formal capture pose is outside calibration tolerance")
            except Exception as exc:
                fail_evidence(exc)
                raise

            stem = "frame_" + str(step.sequence_index).zfill(4)
            paths = CapturePaths(
                rgb=session_dir / (stem + ".png"),
                depth_preview=session_dir / (stem + "_depth.png"),
                depth_raw=session_dir / (stem + "_depth_raw.tiff"),
                ply=session_dir / (stem + ".ply"),
                dense_npz=session_dir / (stem + ".npz"),
                label_npz=session_dir / (stem + "_label.npz"),
            )
            try:
                self._assert_calibration_unchanged()
                stats = dict(self.capture_func(step, paths))
                self._assert_calibration_unchanged()
                self._validate_capture_calibration(stats)
                depth, _points = _validate_dense_npz(paths.dense_npz)
                labels = _write_labels(paths.label_npz, paths.dense_npz, calibration_payload)
                self._assert_calibration_unchanged()
            except Exception as exc:
                fail_evidence(exc)
                raise
            try:
                after = dict(self.snapshot_func())
                after_observed_unix_ns = time.time_ns()
                after_observed_monotonic_ns = _monotonic_observation_after(
                    before_observed_monotonic_ns,
                    "turntable after snapshot monotonic time is before the before snapshot",
                )
                after_runtime = _formal_runtime_evidence(after)
                if after_runtime != before_runtime:
                    raise RuntimeError("formal capture RT runtime evidence changed during capture")
                after_angle = _turntable_angle_evidence(
                    after,
                    float(step.angle_deg),
                    expected_command_seq=move_confirmation["command_seq"],
                )
                if not _stationary(after):
                    raise RuntimeError("formal capture ended while motion was active or faulted")
                after_pose_matched, after_error, _ = _pose_evidence(after, self.roi)
                if not after_pose_matched:
                    raise RuntimeError("formal capture ended outside calibration tolerance")
            except Exception as exc:
                fail_evidence(exc)
                raise

            record: dict[str, Any] = dict(stats)
            record.update(
                {
                    "session_id": session_dir.name,
                    "source": "formal_synchronized",
                    "synchronized": True,
                    "sample_type": step.sample_type,
                    "sequence_index": step.sequence_index,
                    "exposure_index": step.exposure_index,
                    "exposure": step.exposure,
                    "revolution_index": step.revolution_index,
                    "angle_index": step.angle_index,
                    "angle_deg": step.angle_deg,
                    "requested_angle_deg": float(step.angle_deg),
                    "actual_angle_deg": before_angle["actual_angle_deg"],
                    "error_deg": before_angle["error_deg"],
                    "actual_angle_after_deg": after_angle["actual_angle_deg"],
                    "error_after_deg": after_angle["error_deg"],
                    "angle_tolerance_deg": FORMAL_ANGLE_TOLERANCE_DEG,
                    "angle_feedback_before_unix_ns": before_observed_unix_ns,
                    "angle_feedback_after_unix_ns": after_observed_unix_ns,
                    "angle_feedback_before_monotonic_ns": before_observed_monotonic_ns,
                    "angle_feedback_after_monotonic_ns": after_observed_monotonic_ns,
                    "turntable_command_confirmed_unix_ns": move_confirmation["confirmed_unix_ns"],
                    "turntable_command_confirmed_monotonic_ns": move_confirmation["confirmed_monotonic_ns"],
                    "turntable_command_seq": move_confirmation["command_seq"],
                    "turntable_command_ack": move_confirmation["command_ack"],
                    "turntable_previous_command_seq": move_confirmation["previous_command_seq"],
                    "motion_backend": move_confirmation["backend"],
                    "rtthread_amp": before_runtime["rtthread_amp"],
                    "stepper_abi": before_runtime["stepper_abi"],
                    "actual_angle_source": FORMAL_ACTUAL_ANGLE_SOURCE,
                    "angle_feedback_monotonic_clock": move_confirmation["monotonic_clock"],
                    "image_path": _relative(paths.rgb, session_dir),
                    "depth_path": _relative(paths.depth_raw, session_dir),
                    "depth_preview_path": _relative(paths.depth_preview, session_dir),
                    "ply_path": _relative(paths.ply, session_dir),
                    "dense_npz_path": _relative(paths.dense_npz, session_dir),
                    "label_path": _relative(paths.label_npz, session_dir),
                    "calibration_path": _relative(calibration_snapshot_path, session_dir),
                    "calibration_snapshot_path": _relative(calibration_snapshot_path, session_dir),
                    "npu_calibration_path": _relative(npu_calibration_path, session_dir),
                    "calibration_source_path": str(self.calibration_source_path),
                    "calibration_sha256": self.calibration_sha256,
                    "roi_depth_calibration_source_path": str(self.calibration_source_path),
                    "roi_depth_calibration_sha256": self.calibration_sha256,
                    "pseudo_label_calibration_source_path": str(self.calibration_source_path),
                    "pseudo_label_calibration_sha256": self.calibration_sha256,
                    "motion_before": before,
                    "motion_after": after,
                    "stationary": True,
                    "pose_matched": bool(pose_matched and after_pose_matched),
                    "pose_error": {
                        key: max(pose_error[key], after_error[key])
                        for key in pose_error
                    },
                    "pose_tolerance": pose_tolerance,
                    "dense_depth_shape": list(depth.shape),
                     "label_counts": labels,
                    "formal_training_eligible": False,
                    "formal_training_eligibility_reason": initial_eligibility_reason,
                    **_provenance_fields(self._evidence_provenance),
                }
            )
            records.append(record)
            session["captures"] = records
            self._write_session(session_dir, session, records)

        gate_range = formal_record_count_range or (
            len(steps),
            len(steps),
        )
        empty_range = empty_record_count_range or (
            sum(step.sample_type == "empty_turntable" for step in steps),
            sum(step.sample_type == "empty_turntable" for step in steps),
        )
        try:
            angle_evidence_quality = validate_formal_angle_evidence(records)
            quality = validate_capture_records(
                records,
                formal=True,
                formal_record_count_range=gate_range,
                empty_turntable_record_count_range=empty_range,
                base_dir=session_dir,
            )
            schedule_quality = validate_formal_schedule(records)
            self._assert_calibration_unchanged()
        except Exception as exc:
            fail_evidence(exc)
            raise
        formal_training_eligible = self._evidence_capability is not None
        eligibility_reason = _eligibility_reason(
            self._evidence_provenance,
            formal_training_eligible,
        )
        session["state"] = "complete"
        session["formal_training_eligible"] = formal_training_eligible
        session["formal_training_eligibility_reason"] = eligibility_reason
        session["quality"] = quality
        session["angle_evidence_quality"] = angle_evidence_quality
        session["schedule_quality"] = schedule_quality
        session["calibration"] = calibration_payload
        for record in records:
            record["formal_training_eligible"] = formal_training_eligible
            record["formal_training_eligibility_reason"] = eligibility_reason
        if formal_training_eligible:
            session["formal_training_source_quality"] = validate_formal_training_source(
                session,
                records,
            )
        self._write_session(session_dir, session, records)
        return {
            "ok": True,
            "formal_training_eligible": formal_training_eligible,
            "formal_training_eligibility_reason": eligibility_reason,
            **_provenance_fields(self._evidence_provenance),
            "session_dir": str(session_dir),
            "records": len(records),
            "quality": quality,
            "angle_evidence_quality": angle_evidence_quality,
            "schedule_quality": schedule_quality,
            "manifest": str(session_dir / "manifest.jsonl"),
            "calibration": str(calibration_snapshot_path),
            "npu_calibration": str(npu_calibration_path),
            "calibration_source": str(self.calibration_source_path),
            "calibration_sha256": self.calibration_sha256,
        }


def xtion_capture_callback(
    step: CaptureStep,
    paths: CapturePaths,
    *,
    turntable_roi_path: Path,
) -> Mapping[str, Any]:
    """Use the existing synchronized Xtion capture for one formal frame."""
    from xtion_pointcloud_capture import capture_rgb_depth_ply

    try:
        calibration_path = Path(turntable_roi_path).expanduser().resolve(strict=True)
    except OSError as exc:
        raise RuntimeError("formal Xtion capture calibration source is unavailable") from exc
    calibration_sha256 = _sha256_file(calibration_path)
    stats = dict(capture_rgb_depth_ply(
        rgb_path=paths.rgb,
        depth_path=paths.depth_preview,
        depth_raw_path=paths.depth_raw,
        ply_path=paths.ply,
        dense_npz_path=paths.dense_npz,
        exposure=step.exposure,
        turntable_roi_path=calibration_path,
    ))
    if _sha256_file(calibration_path) != calibration_sha256:
        raise RuntimeError("formal Xtion calibration source changed during capture")
    if _capture_calibration_source_path(stats) != calibration_path:
        raise RuntimeError("Xtion ROI depth evidence used a different calibration source")
    stats["roi_depth_calibration_source_path"] = str(calibration_path)
    stats["roi_depth_calibration_sha256"] = calibration_sha256
    return stats


class _RejectDashboardRedirects(request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise RuntimeError("dashboard HTTP redirects are not allowed by the formal collector")


class DashboardMotionClient:
    """Small HTTP adapter for the existing dashboard action/status API."""

    def __init__(self, base_url: str = "http://127.0.0.1:8088", *, timeout_s: float = 30.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout_s = float(timeout_s)
        if self.timeout_s <= 0.0 or not math.isfinite(self.timeout_s):
            raise ValueError("timeout_s must be finite and positive")
        self._opener = request.build_opener(_RejectDashboardRedirects())

    def _request_json(self, path: str, payload: Optional[Mapping[str, Any]] = None) -> Mapping[str, Any]:
        data = None
        headers = {}
        method = "GET"
        if payload is not None:
            data = json.dumps(dict(payload)).encode("utf-8")
            headers["Content-Type"] = "application/json"
            method = "POST"
        req = request.Request(self.base_url + path, data=data, headers=headers, method=method)
        with self._opener.open(req, timeout=self.timeout_s) as response:
            result = json.loads(response.read().decode("utf-8"))
        if not isinstance(result, Mapping):
            raise RuntimeError("dashboard returned a non-object JSON response")
        return result

    def snapshot(self) -> Mapping[str, Any]:
        return self._request_json("/api/status")

    def move_to_angle(self, angle_deg: float) -> Mapping[str, Any]:
        preflight = self.snapshot()
        _formal_runtime_evidence(preflight)
        preflight_motion = preflight.get("motion")
        if not isinstance(preflight_motion, Mapping):
            raise RuntimeError("dashboard preflight is missing turntable command evidence")
        preflight_axis = preflight_motion.get("turntable")
        if not isinstance(preflight_axis, Mapping):
            raise RuntimeError("dashboard preflight is missing turntable command evidence")
        if preflight_axis.get("moving") is not False:
            raise RuntimeError("turntable is moving before formal command dispatch")
        if preflight_axis.get("fault") is not False:
            raise RuntimeError("turntable is faulted before formal command dispatch")
        if any(
            preflight_axis.get(key) is True
            for key in ("feedback_stale", "position_stale", "status_stale", "stale")
        ):
            raise RuntimeError("turntable actual feedback is stale before formal command dispatch")
        previous_command = _command_pair(preflight_axis, "dashboard turntable preflight")
        response = self._request_json(
            "/api/action",
            {"action": "apply-control", "control": {"turntable": float(angle_deg)}},
        )
        if response.get("ok") is False:
            raise RuntimeError(str(response.get("error") or response.get("errors") or "turntable move rejected"))
        result_code = response.get("resultCode")
        if result_code is not None:
            normalized_code = str(result_code).strip().upper()
            if normalized_code not in DASHBOARD_SUCCESS_RESULT_CODES:
                raise RuntimeError(
                    f"dashboard rejected turntable move with resultCode={result_code}: "
                    + str(response.get("error") or response.get("errors") or "unspecified error")
                )
        _formal_move_backend(response)
        command = _move_command_evidence(response)
        if command["command_seq"] == previous_command["command_seq"]:
            raise RuntimeError("dashboard response is not associated with a new current command")
        deadline = time.monotonic() + self.timeout_s
        while time.monotonic() < deadline:
            status = self.snapshot()
            motion = status.get("motion")
            if isinstance(motion, Mapping):
                axis = motion.get("turntable")
                if isinstance(axis, Mapping):
                    if any(
                        axis.get(key) is True
                        for key in ("feedback_stale", "position_stale", "status_stale", "stale")
                    ):
                        raise RuntimeError("turntable actual feedback is stale")
                    if axis.get("fault") is True:
                        raise RuntimeError("turntable faulted while confirming formal capture angle")
                    if axis.get("moving") is False:
                        runtime = _formal_runtime_evidence(status)
                        evidence = _turntable_angle_evidence(
                            status,
                            float(angle_deg),
                            expected_command_seq=command["command_seq"],
                        )
                        confirmed = dict(response)
                        confirmed["motion"] = motion
                        confirmed["angle_feedback_observed_unix_ns"] = time.time_ns()
                        confirmed["angle_feedback_observed_monotonic_ns"] = time.perf_counter_ns()
                        confirmed["angle_feedback_monotonic_clock"] = FORMAL_MONOTONIC_CLOCK
                        confirmed["previous_command_seq"] = previous_command["command_seq"]
                        confirmed["angle_evidence"] = evidence
                        confirmed["rtthread"] = {
                            "amp": runtime["rtthread_amp"],
                            "stepper_abi": runtime["stepper_abi"],
                        }
                        return confirmed
            time.sleep(0.1)
        raise TimeoutError("turntable did not reach the formal capture angle")


def _create_cli_adapters(
    endpoint: _DashboardEndpoint,
    calibration_path: Path,
    *,
    issuer: object,
) -> tuple[DashboardMotionClient, _ProductionCaptureAdapter]:
    if issuer is not _CAPABILITY_ISSUER:
        raise TypeError("production adapters are created only by the formal collector CLI")
    if type(endpoint._trust_capability) is _DashboardTrustCapability:
        validated_endpoint = _resolve_dashboard_endpoint(
            endpoint.base_url,
            allow_unsafe=False,
        )
        if (
            validated_endpoint.resolved_host != endpoint.resolved_host
            or validated_endpoint.source_mode != endpoint.source_mode
        ):
            raise TypeError("dashboard endpoint trust metadata is inconsistent")
        provenance = _EvidenceProvenance(
            trust=TRUSTED_EVIDENCE,
            source=PRODUCTION_EVIDENCE_SOURCE,
            dashboard_url=endpoint.base_url,
            dashboard_resolved_host=endpoint.resolved_host,
            dashboard_source_mode=endpoint.source_mode,
        )
        capability: Optional[_EvidenceCapability] = _EvidenceCapability(issuer)
    else:
        if endpoint._trust_capability is not None or endpoint.source_mode != "unsafe_custom_host":
            raise TypeError("dashboard endpoint does not carry a valid CLI trust capability")
        provenance = _EvidenceProvenance(
            trust=UNTRUSTED_EVIDENCE,
            source=UNSAFE_DASHBOARD_EVIDENCE_SOURCE,
            dashboard_url=endpoint.base_url,
            dashboard_resolved_host=endpoint.resolved_host,
            dashboard_source_mode=endpoint.source_mode,
        )
        capability = None
    motion = DashboardMotionClient(endpoint.base_url)
    motion._evidence_provenance = provenance
    motion._evidence_capability = capability
    capture = _ProductionCaptureAdapter(
        calibration_path,
        provenance,
        capability,
        issuer=issuer,
    )
    return motion, capture


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Collect the formal 5-degree RGB-D/NPU training dataset."
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument(
        "--exposure",
        nargs=3,
        required=True,
        metavar=("LOW", "MID", "HIGH"),
        help="Three OpenNI exposure values or 'auto'; numeric values are manual exposure steps.",
    )
    parser.add_argument("--revolutions", type=int, choices=(2, 3), default=2)
    parser.add_argument("--empty-frames", type=int, default=DEFAULT_EMPTY_FRAME_COUNT)
    parser.add_argument("--session-id", default=None)
    parser.add_argument("--dashboard-url", default="http://127.0.0.1:8088")
    parser.add_argument(
        "--unsafe-dashboard-host",
        action="store_true",
        help="Allow a custom dashboard host for test collection; output is never training eligible.",
    )
    parser.add_argument(
        "--object-ready-file",
        type=Path,
        default=None,
        help="Marker created only after the object is placed following empty-turntable capture.",
    )
    parser.add_argument("--object-ready-timeout", type=float, default=3600.0)
    return parser


def _parse_exposure(value: str) -> Any:
    if value.strip().lower() == "auto":
        return "auto"
    try:
        parsed = json.loads(value)
    except json.JSONDecodeError:
        parsed = value
    if isinstance(parsed, bool) or not isinstance(parsed, (int, float, dict, str)):
        raise ValueError("exposure must be numeric, 'auto', or a JSON object")
    return parsed


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    config = FormalCaptureConfig(
        exposure_groups=tuple(_parse_exposure(value) for value in args.exposure),
        revolutions_per_exposure=args.revolutions,
        empty_turntable_frames=args.empty_frames,
    )
    calibration_path = args.calibration.expanduser().resolve(strict=True)
    load_turntable_roi(calibration_path)
    endpoint = _resolve_dashboard_endpoint(
        args.dashboard_url,
        allow_unsafe=args.unsafe_dashboard_host,
    )
    motion, capture_adapter = _create_cli_adapters(
        endpoint,
        calibration_path,
        issuer=_CAPABILITY_ISSUER,
    )
    transition = None
    if config.empty_turntable_frames:
        if args.object_ready_file is None:
            raise ValueError("--object-ready-file is required when --empty-frames is greater than zero")
        marker = Path(args.object_ready_file)
        if marker.exists():
            raise ValueError("object-ready marker already exists; remove the stale marker before collection")
        if not math.isfinite(args.object_ready_timeout) or args.object_ready_timeout <= 0.0:
            raise ValueError("--object-ready-timeout must be finite and positive")

        def wait_for_object(phase: str) -> None:
            if phase != "place_object":
                raise RuntimeError("unknown formal collection phase transition")
            deadline = time.monotonic() + args.object_ready_timeout
            while time.monotonic() < deadline:
                if marker.is_file():
                    marker.unlink()
                    return
                time.sleep(0.5)
            raise TimeoutError("object-ready marker was not created before timeout")

        transition = wait_for_object
    collector = FormalNpuCollector(
        output_dir=args.output_dir,
        calibration=calibration_path,
        config=config,
        capture_func=capture_adapter,
        move_func=motion.move_to_angle,
        snapshot_func=motion.snapshot,
        phase_transition_func=transition,
    )
    result = collector.collect(session_id=args.session_id)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))
    return 0


__all__ = [
    "ANGLE_STEP_DEG",
    "FORMAL_ANGLE_TOLERANCE_DEG",
    "FRAMES_PER_REVOLUTION",
    "EXPOSURE_GROUP_COUNT",
    "FormalCaptureConfig",
    "CaptureStep",
    "CapturePaths",
    "FormalNpuCollector",
    "DashboardMotionClient",
    "build_capture_schedule",
    "validate_formal_schedule",
    "validate_formal_angle_evidence",
    "validate_formal_training_source",
    "npu_calibration_from_turntable_roi",
    "write_npu_calibration",
    "xtion_capture_callback",
    "build_arg_parser",
    "main",
]


if __name__ == "__main__":
    raise SystemExit(main())
