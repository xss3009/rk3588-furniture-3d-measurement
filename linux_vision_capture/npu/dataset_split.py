"""Deterministic dataset splitting with session-level grouping."""

from __future__ import annotations

from collections import defaultdict
import hashlib
import math
from typing import Any, Iterable, Mapping


SPLIT_RATIOS = {"train": 0.70, "val": 0.15, "test": 0.15}


def _session_counts(session_count: int) -> dict[str, int]:
    raw = {name: session_count * ratio for name, ratio in SPLIT_RATIOS.items()}
    counts = {name: math.floor(value) for name, value in raw.items()}
    remaining = session_count - sum(counts.values())
    order = sorted(SPLIT_RATIOS, key=lambda name: (-(raw[name] - counts[name]), list(SPLIT_RATIOS).index(name)))
    for name in order[:remaining]:
        counts[name] += 1
    return counts


def split_records_by_session(
    records: Iterable[Mapping[str, Any]],
    *,
    seed: str = "2026",
) -> dict[str, list[dict[str, Any]]]:
    """Split records 70/15/15 while keeping every session in one split."""
    grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for index, record in enumerate(records):
        session_id = record.get("session_id")
        if not isinstance(session_id, str) or not session_id.strip():
            raise ValueError(f"record {index} has no non-empty session_id")
        grouped[session_id].append(dict(record))

    ranked_sessions = sorted(
        grouped,
        key=lambda session_id: hashlib.sha256(f"{seed}\0{session_id}".encode("utf-8")).digest(),
    )
    if len(ranked_sessions) < 4:
        raise ValueError("at least 4 sessions are required for non-empty train/val/test splits")
    counts = _session_counts(len(ranked_sessions))
    if any(counts[name] <= 0 for name in SPLIT_RATIOS):
        raise ValueError("session count cannot produce non-empty train/val/test splits")
    session_split: dict[str, str] = {}
    offset = 0
    for split_name in SPLIT_RATIOS:
        next_offset = offset + counts[split_name]
        for session_id in ranked_sessions[offset:next_offset]:
            session_split[session_id] = split_name
        offset = next_offset

    result = {name: [] for name in SPLIT_RATIOS}
    for session_id, session_records in grouped.items():
        result[session_split[session_id]].extend(session_records)
    return result
