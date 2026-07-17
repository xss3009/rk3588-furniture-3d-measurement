"""Capture-record quality gates for formal NPU datasets."""

from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
from typing import Any, Callable, Iterable, Mapping, Sequence
from urllib.parse import urlsplit


class QualityGateError(ValueError):
    pass


FORMAL_ARTIFACT_PATH_FIELDS = (
    "image_path",
    "depth_path",
    "depth_preview_path",
    "ply_path",
    "dense_npz_path",
    "label_path",
    "calibration_path",
)

FORMAL_PER_FRAME_PATH_FIELDS = FORMAL_ARTIFACT_PATH_FIELDS[:-1]
FORMAL_CONTENT_HASH_FIELDS = ("image_path", "depth_path", "dense_npz_path")
FORMAL_FRAME_INDEX_FIELDS = ("sequence_index", "rgb_frame_index", "depth_frame_index")
FORMAL_TRAINING_PROVENANCE_FIELDS = (
    "formal_training_eligible",
    "formal_training_eligibility_reason",
    "evidence_trust",
    "evidence_source",
    "dashboard_url",
    "dashboard_resolved_host",
    "dashboard_source_mode",
)
TRUSTED_DASHBOARD_SOURCE_MODES = ("trusted_loopback", "trusted_project_host")
TRUSTED_FORMAL_TRAINING_REASON = "trusted production CLI motion and capture adapters"
TRUSTED_EVIDENCE = "trusted_production"
PRODUCTION_EVIDENCE_SOURCE = "production_cli"
PROJECT_DASHBOARD_HOST = "192.168.3.156"
TRUSTED_LOOPBACK_DASHBOARD_URL = "http://127.0.0.1:8080"
SESSION_CONTRACT_PATH_FIELD = "session_contract_path"

_MISSING = object()


def _format_actual(value: Any) -> str:
    return "<missing>" if value is _MISSING else repr(value)


def load_formal_session_contract(path: Path, *, session_id: Any) -> Mapping[str, Any]:
    contract_path = Path(path).resolve()
    context = f"session_id={_format_actual(session_id)} field=session_contract"
    if not contract_path.is_file():
        raise QualityGateError(
            f"{context} actual=<missing>: required session contract {contract_path} does not exist"
        )
    try:
        contract = json.loads(contract_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise QualityGateError(
            f"{context} actual={str(exc)!r}: cannot read session contract {contract_path}"
        ) from exc
    if not isinstance(contract, Mapping):
        raise QualityGateError(
            f"{context} actual={contract!r}: session contract must be a JSON object"
        )
    return contract


def _trusted_dashboard_endpoint(value: Any) -> Any:
    if not isinstance(value, str) or not value:
        return None
    if value == TRUSTED_LOOPBACK_DASHBOARD_URL:
        return "127.0.0.1", "trusted_loopback"
    try:
        parsed = urlsplit(value)
        _ = parsed.port
    except ValueError:
        return None
    if (
        parsed.scheme not in ("http", "https")
        or not parsed.netloc
        or parsed.username is not None
        or parsed.password is not None
        or parsed.query
        or parsed.fragment
        or parsed.path not in ("", "/")
    ):
        return None
    resolved_host = (parsed.hostname or "").rstrip(".").lower()
    if resolved_host != PROJECT_DASHBOARD_HOST:
        return None
    return resolved_host, "trusted_project_host"


def validate_formal_training_provenance(
    record_contract_bindings: Iterable[Any],
) -> None:
    """Cross-check each record against its canonical production session contract."""
    failures = []
    reported = set()
    contract_path_by_session = {}

    def fail_once(key: Any, message: str) -> None:
        if key not in reported:
            failures.append(message)
            reported.add(key)

    def validate_values(values: Mapping[str, Any], *, scope: str, session_id: Any) -> None:
        expected_values = {
            "formal_training_eligible": True,
            "formal_training_eligibility_reason": TRUSTED_FORMAL_TRAINING_REASON,
            "evidence_trust": TRUSTED_EVIDENCE,
            "evidence_source": PRODUCTION_EVIDENCE_SOURCE,
        }
        session_key = session_id if isinstance(session_id, str) else _format_actual(session_id)
        for field, expected in expected_values.items():
            actual = values.get(field, _MISSING)
            valid = actual is True if field == "formal_training_eligible" else actual == expected
            if not valid:
                fail_once(
                    (scope, session_key, field, "expected"),
                    f"{scope} session_id={_format_actual(session_id)} field={field} "
                    f"actual={_format_actual(actual)}: expected {expected!r}",
                )

        dashboard_url = values.get("dashboard_url", _MISSING)
        endpoint = _trusted_dashboard_endpoint(dashboard_url)
        if endpoint is None:
            fail_once(
                (scope, session_key, "dashboard_url", "trusted-endpoint"),
                f"{scope} session_id={_format_actual(session_id)} field=dashboard_url "
                f"actual={_format_actual(dashboard_url)}: expected the trusted loopback URL or "
                f"project host {PROJECT_DASHBOARD_HOST!r}",
            )
            return

        expected_host, expected_mode = endpoint
        for field, expected in (
            ("dashboard_resolved_host", expected_host),
            ("dashboard_source_mode", expected_mode),
        ):
            actual = values.get(field, _MISSING)
            if actual != expected:
                fail_once(
                    (scope, session_key, field, "endpoint"),
                    f"{scope} session_id={_format_actual(session_id)} field={field} "
                    f"actual={_format_actual(actual)}: expected {expected!r} from dashboard_url",
                )

    for index, binding in enumerate(record_contract_bindings, start=1):
        record, contract, canonical_contract_path = binding
        canonical_contract_path = Path(canonical_contract_path).resolve()
        if not isinstance(contract, Mapping):
            fail_once(
                ("session-contract", index, "record"),
                f"session contract {index} session_id=<missing> field=session_contract "
                f"actual={contract!r}: session contract must be an object",
            )
            continue
        if not isinstance(record, Mapping):
            fail_once(
                ("record", index, "record"),
                f"record {index} session_id=<missing> field=record actual={record!r}: "
                "formal training record must be an object",
            )
            continue

        session_id = record.get("session_id", _MISSING)
        session_key = session_id if isinstance(session_id, str) else _format_actual(session_id)
        contract_session_id = contract.get("session_id", _MISSING)
        validate_values(
            contract,
            scope=f"session contract {canonical_contract_path}",
            session_id=contract_session_id,
        )
        validate_values(record, scope=f"record {index}", session_id=session_id)

        if contract_session_id != session_id:
            fail_once(
                ("record", index, "session_contract.session_id"),
                f"record {index} session_id={_format_actual(session_id)} "
                f"field=session_contract.session_id actual={_format_actual(contract_session_id)} "
                f"expected={_format_actual(session_id)}: contract must belong to this record",
            )
        existing_path = contract_path_by_session.get(session_key)
        if existing_path is None:
            contract_path_by_session[session_key] = canonical_contract_path
        elif existing_path != canonical_contract_path:
            fail_once(
                ("record", session_key, "session_contract_path"),
                f"record {index} session_id={_format_actual(session_id)} "
                f"field=session_contract_path actual={str(canonical_contract_path)!r} "
                f"expected={str(existing_path)!r}: all records in the same session must use "
                "the same canonical contract",
            )

        for field in FORMAL_TRAINING_PROVENANCE_FIELDS:
            actual = record.get(field, _MISSING)
            expected = contract.get(field, _MISSING)
            if actual != expected:
                fail_once(
                    ("record", session_key, field, "session-consistency"),
                    f"record {index} session_id={_format_actual(session_id)} field={field} "
                    f"actual={_format_actual(actual)} expected={_format_actual(expected)}: "
                    "record must match its session contract",
                )

    if failures:
        raise QualityGateError(" | ".join(failures))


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


def _resolve_artifact(value: Any, base_dir: Path | None) -> Path | None:
    if not isinstance(value, str) or not value.strip():
        return None
    path = Path(value)
    if not path.is_absolute() and base_dir is not None:
        path = base_dir / path
    resolved = path.resolve()
    return resolved if resolved.is_file() else None


def _path_identity(path: Path) -> str:
    return os.path.normcase(str(path.resolve()))


def cached_file_sha256(path: Path, cache: dict[str, str]) -> str:
    identity = _path_identity(path)
    digest = cache.get(identity)
    if digest is not None:
        return digest
    hasher = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            hasher.update(chunk)
    digest = hasher.hexdigest()
    cache[identity] = digest
    return digest


def _angle_error_deg(actual_angle_deg: float, requested_angle_deg: float) -> float:
    return (actual_angle_deg - requested_angle_deg + 180.0) % 360.0 - 180.0


def _record_context(
    index: int,
    record: Mapping[str, Any],
    *,
    field: str,
    manifest_path: Path | None,
    line_numbers: Sequence[int],
) -> str:
    if manifest_path is None:
        location = f"record {index}"
    else:
        location = f"manifest {manifest_path} line {line_numbers[index - 1]}"
    session_id = record.get("session_id")
    session = repr(session_id) if isinstance(session_id, str) and session_id.strip() else "<missing>"
    return f"{location} session {session} field {field}"


def _validate_formal_session_schedule(
    session_id: str,
    indexed_records: Sequence[tuple[int, Mapping[str, Any]]],
    *,
    angle_step_deg: float,
    frames_per_revolution: int,
    exposure_group_count: int,
    revolutions_per_exposure: tuple[int, int],
    maximum_angle_error_deg: float,
    manifest_path: Path | None,
    line_numbers: Sequence[int],
    fail: Callable[[str], None],
) -> None:
    object_groups: dict[tuple[int, int], list[tuple[int, Mapping[str, Any], int]]] = {}
    revolutions_by_exposure: dict[int, set[int]] = {}
    exposure_values: dict[int, Any] = {}

    for index, record in indexed_records:
        sample_type = record.get("sample_type")
        requested = _finite(record.get("requested_angle_deg"))
        actual_angles = {
            "actual_angle_deg": _finite(record.get("actual_angle_deg")),
            "actual_angle_after_deg": _finite(record.get("actual_angle_after_deg")),
        }
        angle = _finite(record.get("angle_deg"))
        for field, value in (
            ("requested_angle_deg", requested),
            *actual_angles.items(),
            ("angle_deg", angle),
        ):
            if value is None:
                fail(
                    _record_context(
                        index,
                        record,
                        field=field,
                        manifest_path=manifest_path,
                        line_numbers=line_numbers,
                    )
                    + ": must be finite"
                )
        for actual_field, error_field in (
            ("actual_angle_deg", "error_deg"),
            ("actual_angle_after_deg", "error_after_deg"),
        ):
            actual = actual_angles[actual_field]
            if requested is None or actual is None:
                continue
            signed_angle_error = _angle_error_deg(actual, requested)
            angle_error = abs(signed_angle_error)
            if angle_error > maximum_angle_error_deg + 1e-12:
                fail(
                    _record_context(
                        index,
                        record,
                        field=actual_field,
                        manifest_path=manifest_path,
                        line_numbers=line_numbers,
                    )
                    + f": actual/requested angle error {angle_error:g} deg exceeds "
                    f"{maximum_angle_error_deg:g} deg"
                )
            persisted_error = _finite(record.get(error_field))
            if persisted_error is None or not math.isclose(
                persisted_error,
                signed_angle_error,
                rel_tol=0.0,
                abs_tol=1e-9,
            ):
                fail(
                    _record_context(
                        index,
                        record,
                        field=error_field,
                        manifest_path=manifest_path,
                        line_numbers=line_numbers,
                    )
                    + f": does not match {actual_field} and requested_angle_deg"
                )

        exposure_index = _nonnegative_int(record.get("exposure_index"))
        revolution_index = _nonnegative_int(record.get("revolution_index"))
        angle_index = _nonnegative_int(record.get("angle_index"))
        for field, value in (
            ("exposure_index", exposure_index),
            ("revolution_index", revolution_index),
            ("angle_index", angle_index),
        ):
            if value is None:
                fail(
                    _record_context(
                        index,
                        record,
                        field=field,
                        manifest_path=manifest_path,
                        line_numbers=line_numbers,
                    )
                    + ": must be a non-negative integer"
                )

        if sample_type == "empty_turntable":
            for field, value in (
                ("exposure_index", exposure_index),
                ("revolution_index", revolution_index),
                ("angle_index", angle_index),
            ):
                if value is not None and value != 0:
                    fail(
                        _record_context(
                            index,
                            record,
                            field=field,
                            manifest_path=manifest_path,
                            line_numbers=line_numbers,
                        )
                        + ": empty_turntable records must use index zero"
                    )
            if angle is not None and not math.isclose(angle, 0.0, rel_tol=0.0, abs_tol=1e-9):
                fail(
                    _record_context(
                        index,
                        record,
                        field="angle_deg",
                        manifest_path=manifest_path,
                        line_numbers=line_numbers,
                    )
                    + ": empty_turntable records must request zero degrees"
                )
            continue

        if sample_type != "object" or None in (exposure_index, revolution_index, angle_index):
            continue
        if exposure_index >= exposure_group_count:
            fail(
                _record_context(
                    index,
                    record,
                    field="exposure_index",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + f": must be below {exposure_group_count}"
            )
            continue
        if angle_index >= frames_per_revolution:
            fail(
                _record_context(
                    index,
                    record,
                    field="angle_index",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + f": must be below {frames_per_revolution}"
            )
            continue
        expected_angle = angle_index * angle_step_deg
        if angle is not None and not math.isclose(angle, expected_angle, rel_tol=0.0, abs_tol=1e-9):
            fail(
                _record_context(
                    index,
                    record,
                    field="angle_deg",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + f": expected {expected_angle:g} for angle_index {angle_index}"
            )
        if requested is not None and not math.isclose(requested, expected_angle, rel_tol=0.0, abs_tol=1e-9):
            fail(
                _record_context(
                    index,
                    record,
                    field="requested_angle_deg",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + f": expected {expected_angle:g} for angle_index {angle_index}"
            )
        if "exposure" not in record:
            fail(
                _record_context(
                    index,
                    record,
                    field="exposure",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + ": is required"
            )
        elif exposure_index in exposure_values and record["exposure"] != exposure_values[exposure_index]:
            fail(
                _record_context(
                    index,
                    record,
                    field="exposure",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + f": is inconsistent within exposure_index {exposure_index}"
            )
        else:
            exposure_values.setdefault(exposure_index, record["exposure"])
        revolutions_by_exposure.setdefault(exposure_index, set()).add(revolution_index)
        object_groups.setdefault((exposure_index, revolution_index), []).append(
            (index, record, angle_index)
        )

    first_index, first_record = indexed_records[0]
    expected_exposures = set(range(exposure_group_count))
    if set(revolutions_by_exposure) != expected_exposures:
        fail(
            _record_context(
                first_index,
                first_record,
                field="exposure_index",
                manifest_path=manifest_path,
                line_numbers=line_numbers,
            )
            + f": session {session_id!r} must contain exposure groups {sorted(expected_exposures)}"
        )
        return

    revolution_counts = {len(values) for values in revolutions_by_exposure.values()}
    minimum_revolutions, maximum_revolutions = revolutions_per_exposure
    if len(revolution_counts) != 1 or next(iter(revolution_counts)) not in range(
        minimum_revolutions, maximum_revolutions + 1
    ):
        fail(
            _record_context(
                first_index,
                first_record,
                field="revolution_index",
                manifest_path=manifest_path,
                line_numbers=line_numbers,
            )
            + f": every exposure must contain {minimum_revolutions}..{maximum_revolutions} revolutions"
        )
        return
    revolution_count = next(iter(revolution_counts))
    expected_revolutions = set(range(revolution_count))
    expected_angles = set(range(frames_per_revolution))
    for exposure_index, revolutions in sorted(revolutions_by_exposure.items()):
        if revolutions != expected_revolutions:
            fail(
                _record_context(
                    first_index,
                    first_record,
                    field="revolution_index",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + f": exposure {exposure_index} must use contiguous revolutions "
                f"{sorted(expected_revolutions)}"
            )
    for key, group in sorted(object_groups.items()):
        angle_indices = [item[2] for item in group]
        if len(angle_indices) != frames_per_revolution or set(angle_indices) != expected_angles:
            index, record, _ = group[0]
            fail(
                _record_context(
                    index,
                    record,
                    field="angle_index",
                    manifest_path=manifest_path,
                    line_numbers=line_numbers,
                )
                + f": exposure/revolution {key} must contain {frames_per_revolution} unique "
                f"{angle_step_deg:g}-degree frames"
            )


def validate_capture_records(
    records: Iterable[Mapping[str, Any]],
    *,
    minimum_depth_valid_ratio: float = 0.70,
    formal: bool = True,
    formal_record_count_range: Sequence[int] = (500, 800),
    empty_turntable_record_count_range: Sequence[int] = (90, 110),
    maximum_sync_delta_ms: float = 40.0,
    base_dir: Path | None = None,
    manifest_path: Path | None = None,
    line_numbers: Sequence[int] | None = None,
    angle_step_deg: float = 5.0,
    frames_per_revolution: int = 72,
    exposure_group_count: int = 3,
    revolutions_per_exposure: Sequence[int] = (2, 3),
    maximum_angle_error_deg: float = 0.3,
    enforce_formal_schedule: bool | None = None,
    hash_cache: dict[str, str] | None = None,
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
    if not math.isfinite(angle_step_deg) or angle_step_deg <= 0.0:
        raise ValueError("angle_step_deg must be finite and positive")
    if isinstance(frames_per_revolution, bool) or int(frames_per_revolution) <= 0:
        raise ValueError("frames_per_revolution must be a positive integer")
    if isinstance(exposure_group_count, bool) or int(exposure_group_count) <= 0:
        raise ValueError("exposure_group_count must be a positive integer")
    revolution_range = _range(revolutions_per_exposure, "revolutions_per_exposure")
    if revolution_range[0] <= 0:
        raise ValueError("revolutions_per_exposure must be positive")
    if not math.isfinite(maximum_angle_error_deg) or maximum_angle_error_deg < 0.0:
        raise ValueError("maximum_angle_error_deg must be finite and non-negative")
    frames_per_revolution = int(frames_per_revolution)
    exposure_group_count = int(exposure_group_count)
    root = Path(base_dir).resolve() if base_dir is not None else None
    manifest = Path(manifest_path) if manifest_path is not None else None
    materialized = list(records)
    if not materialized:
        raise QualityGateError("empty capture record set is forbidden")
    record_lines = tuple(line_numbers) if line_numbers is not None else tuple(range(1, len(materialized) + 1))
    if len(record_lines) != len(materialized):
        raise ValueError("line_numbers must contain one entry per capture record")

    sessions: set[str] = set()
    session_record_counts: dict[str, int] = {}
    session_empty_counts: dict[str, int] = {}
    session_records: dict[str, list[tuple[int, Mapping[str, Any]]]] = {}
    session_frame_values: dict[str, dict[str, dict[int, tuple[int, Mapping[str, Any]]]]] = {}
    session_path_values: dict[str, dict[str, dict[str, tuple[int, Mapping[str, Any]]]]] = {}
    session_content_values: dict[
        str,
        dict[str, dict[str, tuple[int, Mapping[str, Any], Path]]],
    ] = {}
    session_content_combinations: dict[
        str,
        dict[tuple[str, ...], tuple[int, Mapping[str, Any], tuple[Path, ...]]],
    ] = {}
    duplicate_content_stats: dict[str, dict[str, int]] = {}
    duplicate_content_conflicts: dict[
        str,
        tuple[
            str,
            int,
            Mapping[str, Any],
            Path,
            int,
            Mapping[str, Any],
            Path,
            str,
        ],
    ] = {}
    content_hash_cache = hash_cache if hash_cache is not None else {}
    duplicate_frame_fields: set[tuple[str, str]] = set()
    duplicate_path_fields: set[tuple[str, str]] = set()
    failures: list[str] = []
    empty_count = 0
    for index, record in enumerate(materialized, start=1):
        if not isinstance(record, Mapping):
            location = (
                f"record {index}"
                if manifest is None
                else f"manifest {manifest} line {record_lines[index - 1]}"
            )
            failures.append(
                f"{location} session <missing> field record: capture record must be an object"
            )
            continue

        session_id = record.get("session_id")
        if isinstance(session_id, str) and session_id.strip():
            sessions.add(session_id)
            session_record_counts[session_id] = session_record_counts.get(session_id, 0) + 1
            session_records.setdefault(session_id, []).append((index, record))
        else:
            session_id = None
            failures.append(
                _record_context(
                    index,
                    record,
                    field="session_id",
                    manifest_path=manifest,
                    line_numbers=record_lines,
                )
                + ": must be a non-empty string"
            )

        source = record.get("source")
        if formal and source != "formal_synchronized":
            failures.append(
                _record_context(
                    index,
                    record,
                    field="source",
                    manifest_path=manifest,
                    line_numbers=record_lines,
                )
                + f": {source!r} is not formal_synchronized and is forbidden in formal training"
            )

        sample_type = record.get("sample_type")
        if sample_type == "empty_turntable":
            empty_count += 1
            if session_id is not None:
                session_empty_counts[session_id] = session_empty_counts.get(session_id, 0) + 1
        elif formal and sample_type != "object":
            failures.append(
                _record_context(
                    index,
                    record,
                    field="sample_type",
                    manifest_path=manifest,
                    line_numbers=record_lines,
                )
                + ": must be 'object' or 'empty_turntable'"
            )

        violations: list[tuple[str, str]] = []
        depth_ratio = _finite(record.get("roi_depth_valid_ratio"))
        if depth_ratio is None:
            violations.append(("roi_depth_valid_ratio", "ROI depth valid ratio must be finite"))
        elif not 0.0 <= depth_ratio <= 1.0:
            violations.append(
                ("roi_depth_valid_ratio", "ROI depth valid ratio must be between zero and one")
            )
        elif depth_ratio < minimum_depth_valid_ratio:
            violations.append(
                (
                    "roi_depth_valid_ratio",
                    f"depth valid ratio {depth_ratio:g} is below {minimum_depth_valid_ratio:g}",
                )
            )

        if formal:
            valid_pixels = _nonnegative_int(record.get("roi_depth_valid_pixels"))
            total_pixels = _nonnegative_int(record.get("roi_depth_total_pixels"))
            if valid_pixels is None or total_pixels is None or total_pixels <= 0 or valid_pixels > total_pixels:
                violations.append(
                    (
                        "roi_depth_valid_pixels",
                        "ROI depth pixel counts must be finite non-negative capture values",
                    )
                )
            elif depth_ratio is not None:
                measured_ratio = valid_pixels / total_pixels
                if not math.isclose(depth_ratio, measured_ratio, rel_tol=0.0, abs_tol=1e-9):
                    violations.append(
                        ("roi_depth_valid_ratio", "ROI depth ratio does not match capture pixel counts")
                    )

        if record.get("pose_matched") is not True:
            violations.append(("pose_matched", "pose mismatch"))
        if record.get("stationary") is not True:
            violations.append(("stationary", "capture is not stationary"))

        if formal:
            if not _snapshot_is_stationary(record.get("motion_before")) or not _snapshot_is_stationary(
                record.get("motion_after")
            ):
                violations.append(
                    ("motion_before", "stationary capture evidence shows motion or fault")
                )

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
                violations.append(
                    ("pose_error", "pose capture evidence must contain finite errors and tolerances")
                )
            elif pose_exceeded:
                violations.append(("pose_error", "pose error exceeds capture tolerance"))

            content_paths: dict[str, Path] = {}
            for field in FORMAL_ARTIFACT_PATH_FIELDS:
                artifact_path = _resolve_artifact(record.get(field), root)
                if artifact_path is None:
                    violations.append((field, f"{field} does not exist"))
                else:
                    if field in FORMAL_CONTENT_HASH_FIELDS:
                        content_paths[field] = artifact_path
                    if session_id is not None and field in FORMAL_PER_FRAME_PATH_FIELDS:
                        seen_paths = session_path_values.setdefault(session_id, {}).setdefault(field, {})
                        identity = _path_identity(artifact_path)
                        if identity in seen_paths and (session_id, field) not in duplicate_path_fields:
                            first_index, first_record = seen_paths[identity]
                            failures.append(
                                _record_context(
                                    index,
                                    record,
                                    field=field,
                                    manifest_path=manifest,
                                    line_numbers=record_lines,
                                )
                                + ": duplicates resolved artifact from "
                                + _record_context(
                                    first_index,
                                    first_record,
                                    field=field,
                                    manifest_path=manifest,
                                    line_numbers=record_lines,
                                )
                            )
                            duplicate_path_fields.add((session_id, field))
                        else:
                            seen_paths.setdefault(identity, (index, record))

            if session_id is not None and len(content_paths) == len(FORMAL_CONTENT_HASH_FIELDS):
                digests = tuple(
                    cached_file_sha256(content_paths[field], content_hash_cache)
                    for field in FORMAL_CONTENT_HASH_FIELDS
                )
                paths = tuple(content_paths[field] for field in FORMAL_CONTENT_HASH_FIELDS)
                stats = duplicate_content_stats.setdefault(
                    session_id,
                    {**{field: 0 for field in FORMAL_CONTENT_HASH_FIELDS}, "combinations": 0},
                )
                field_values = session_content_values.setdefault(session_id, {})
                for field, digest, artifact_path in zip(
                    FORMAL_CONTENT_HASH_FIELDS,
                    digests,
                    paths,
                ):
                    seen_hashes = field_values.setdefault(field, {})
                    owner = seen_hashes.get(digest)
                    if owner is not None:
                        stats[field] += 1
                        duplicate_content_conflicts.setdefault(
                            session_id,
                            (
                                field,
                                index,
                                record,
                                artifact_path,
                                owner[0],
                                owner[1],
                                owner[2],
                                digest,
                            ),
                        )
                    else:
                        seen_hashes[digest] = (index, record, artifact_path)

                seen_combinations = session_content_combinations.setdefault(session_id, {})
                owner = seen_combinations.get(digests)
                if owner is not None:
                    stats["combinations"] += 1
                else:
                    seen_combinations[digests] = (index, record, paths)

            for field in FORMAL_FRAME_INDEX_FIELDS:
                frame_value = _nonnegative_int(record.get(field))
                if frame_value is None:
                    violations.append((field, f"{field} must be a finite non-negative integer"))
                elif session_id is not None:
                    seen_values = session_frame_values.setdefault(session_id, {}).setdefault(field, {})
                    if frame_value in seen_values and (session_id, field) not in duplicate_frame_fields:
                        first_index, first_record = seen_values[frame_value]
                        failures.append(
                            _record_context(
                                index,
                                record,
                                field=field,
                                manifest_path=manifest,
                                line_numbers=record_lines,
                            )
                            + f": duplicate value {frame_value} also used by "
                            + _record_context(
                                first_index,
                                first_record,
                                field=field,
                                manifest_path=manifest,
                                line_numbers=record_lines,
                            )
                        )
                        duplicate_frame_fields.add((session_id, field))
                    else:
                        seen_values.setdefault(frame_value, (index, record))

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
                violations.append(
                    (
                        "sync_delta_ms",
                        "synchronization timestamps and delta must be finite and non-negative",
                    )
                )
            else:
                measured_delta = abs(
                    timestamps["rgb_hardware_timestamp_us"] - timestamps["depth_hardware_timestamp_us"]
                ) / 1000.0
                if not math.isclose(timestamps["sync_delta_ms"], measured_delta, rel_tol=0.0, abs_tol=1e-9):
                    violations.append(
                        ("sync_delta_ms", "sync delta does not match hardware timestamps")
                    )
                allowed_delta = min(maximum_sync_delta_ms, timestamps["max_sync_delta_ms"])
                if timestamps["sync_delta_ms"] > allowed_delta + 1e-12:
                    violations.append(
                        (
                            "sync_delta_ms",
                            f"sync delta {timestamps['sync_delta_ms']:g} ms exceeds {allowed_delta:g} ms",
                        )
                    )
            if record.get("synchronized") is not True:
                violations.append(("synchronized", "capture is not marked synchronized"))
            if record.get("registration") != "depth_to_color_openni":
                violations.append(
                    ("registration", "depth-to-color registration evidence is missing")
                )

        for field, violation in violations:
            failures.append(
                _record_context(
                    index,
                    record,
                    field=field,
                    manifest_path=manifest,
                    line_numbers=record_lines,
                )
                + ": "
                + violation
            )

    record_count = len(materialized)
    if formal:
        for session_id in sorted(duplicate_content_conflicts):
            (
                field,
                index,
                record,
                path,
                owner_index,
                owner_record,
                owner_path,
                digest,
            ) = duplicate_content_conflicts[session_id]
            stats = duplicate_content_stats[session_id]
            stats_text = ", ".join(
                f"{field}={stats[field]}" for field in FORMAL_CONTENT_HASH_FIELDS
            ) + f", combinations={stats['combinations']}"
            failures.append(
                _record_context(
                    index,
                    record,
                    field=field,
                    manifest_path=manifest,
                    line_numbers=record_lines,
                )
                + f": duplicate RGB+depth+dense SHA256 content for {field} at {path}"
                + "; conflict owner "
                + _record_context(
                    owner_index,
                    owner_record,
                    field=field,
                    manifest_path=manifest,
                    line_numbers=record_lines,
                )
                + f" at {owner_path}; sha256={digest}; duplicate_stats={{{stats_text}}}"
            )

        for session_id in sorted(sessions):
            session_record_count = session_record_counts[session_id]
            first_index, first_record = session_records[session_id][0]
            if not formal_min <= session_record_count <= formal_max:
                failures.append(
                    _record_context(
                        first_index,
                        first_record,
                        field="session_id",
                        manifest_path=manifest,
                        line_numbers=record_lines,
                    )
                    + f": formal record count {session_record_count} is outside required range "
                    f"{formal_min}..{formal_max}"
                )
            session_empty_count = session_empty_counts.get(session_id, 0)
            if not empty_min <= session_empty_count <= empty_max:
                failures.append(
                    _record_context(
                        first_index,
                        first_record,
                        field="sample_type",
                        manifest_path=manifest,
                        line_numbers=record_lines,
                    )
                    + f": empty_turntable record count {session_empty_count} is outside required "
                    f"range {empty_min}..{empty_max}"
                )
            sequence_values = session_frame_values.get(session_id, {}).get("sequence_index", {})
            expected_sequences = set(range(session_record_count))
            if set(sequence_values) != expected_sequences:
                failures.append(
                    _record_context(
                        first_index,
                        first_record,
                        field="sequence_index",
                        manifest_path=manifest,
                        line_numbers=record_lines,
                    )
                    + f": session {session_id!r} sequence must be contiguous 0..{session_record_count - 1}"
                )

        minimum_complete_object_records = (
            exposure_group_count * revolution_range[0] * frames_per_revolution
        )
        schedule_required = (
            formal_max >= minimum_complete_object_records
            if enforce_formal_schedule is None
            else enforce_formal_schedule
        )
        if schedule_required:
            for session_id in sorted(sessions):
                _validate_formal_session_schedule(
                    session_id,
                    session_records[session_id],
                    angle_step_deg=angle_step_deg,
                    frames_per_revolution=frames_per_revolution,
                    exposure_group_count=exposure_group_count,
                    revolutions_per_exposure=revolution_range,
                    maximum_angle_error_deg=maximum_angle_error_deg,
                    manifest_path=manifest,
                    line_numbers=record_lines,
                    fail=failures.append,
                )

    if failures:
        raise QualityGateError(" | ".join(failures))
    return {
        "records": record_count,
        "sessions": len(sessions),
        "empty_turntable_records": empty_count,
    }
