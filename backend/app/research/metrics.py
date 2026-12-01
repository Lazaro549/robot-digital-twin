"""Task-level evaluation metrics; no opaque aggregate score is produced."""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping

MetricValue = float | int | bool
EpisodeMetrics = dict[str, MetricValue]


def validate_episode_metrics(metrics: Mapping[str, MetricValue]) -> EpisodeMetrics:
    result = dict(metrics)
    required = {"success", "collision"}
    if not required.issubset(result):
        raise ValueError("episode metrics must include success and collision")
    for key in required:
        if not isinstance(result[key], bool):
            raise ValueError(f"{key} must be boolean")
    for key, value in result.items():
        if key in required:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} must be numeric")
        if not math.isfinite(float(value)) or value < 0:
            raise ValueError(f"{key} must be finite and >= 0")
    return result


def summarize(records: Iterable[Mapping[str, MetricValue]]) -> dict[str, float | int]:
    rows = [validate_episode_metrics(row) for row in records]
    if not rows:
        return {"episodes": 0}

    expected_keys = set(rows[0])
    if any(set(row) != expected_keys for row in rows[1:]):
        raise ValueError("all successful episodes must report the same metric keys")

    summary: dict[str, float | int] = {"episodes": len(rows)}
    for key in sorted(expected_keys):
        values = [row[key] for row in rows]
        if key in {"success", "collision"}:
            summary[f"{key}_rate"] = sum(bool(value) for value in values) / len(values)
        else:
            summary[f"{key}_mean"] = sum(float(value) for value in values) / len(values)
    return summary
