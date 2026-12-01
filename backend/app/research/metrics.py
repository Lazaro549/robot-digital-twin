"""Task-level evaluation metrics; no opaque aggregate score is produced."""
from __future__ import annotations
import math
from collections.abc import Iterable, Mapping

def validate_episode_metrics(metrics: Mapping[str, float | int | bool]) -> dict[str, float | int | bool]:
    result = dict(metrics)
    for key in ("success", "collision"):
        if key in result and not isinstance(result[key], bool):
            raise ValueError(f"{key} must be boolean")
    for key, value in result.items():
        if key in {"success", "collision"}:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} must be numeric")
        if not math.isfinite(float(value)) or value < 0:
            raise ValueError(f"{key} must be finite and >= 0")
    return result

def summarize(records: Iterable[Mapping[str, float | int | bool]]) -> dict[str, float | int]:
    rows = [validate_episode_metrics(row) for row in records]
    if not rows:
        return {"episodes": 0}
    summary: dict[str, float | int] = {"episodes": len(rows)}
    keys = sorted(set.intersection(*(set(row) for row in rows)))
    for key in keys:
        values = [row[key] for row in rows]
        if key in {"success", "collision"}:
            summary[f"{key}_rate"] = sum(bool(value) for value in values) / len(values)
        else:
            summary[f"{key}_mean"] = sum(float(value) for value in values) / len(values)
    return summary
