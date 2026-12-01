"""Statistical summaries for episode-level research results.

Continuous metrics use sample standard deviation and a two-sided Student-t
confidence interval. Binary outcomes use Wilson score intervals, which remain
well-behaved for small samples and rates near zero or one.
"""
from __future__ import annotations

import math
from collections.abc import Iterable, Mapping

from app.research.metrics import MetricValue, validate_episode_metrics

# 97.5th percentile of Student's t for df=1..30; normal approximation thereafter.
_T975 = (
    12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228,
    2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086,
    2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042,
)


def _mean_interval(values: list[float], confidence: float = 0.95) -> tuple[float, float]:
    if not values:
        raise ValueError("at least one value is required")
    mean = math.fsum(values) / len(values)
    if len(values) < 2:
        return mean, mean
    if confidence != 0.95:
        raise ValueError("only 95% confidence intervals are currently supported")
    variance = math.fsum((value - mean) ** 2 for value in values) / (len(values) - 1)
    standard_error = math.sqrt(variance / len(values))
    critical_value = (
        _T975[len(values) - 2] if len(values) <= 31 else 1.96
    )
    margin = critical_value * standard_error
    return mean - margin, mean + margin


def _wilson_interval(successes: int, count: int, z: float = 1.96) -> tuple[float, float]:
    if count == 0:
        raise ValueError("count must be positive")
    p = successes / count
    denominator = 1 + z * z / count
    center = (p + z * z / (2 * count)) / denominator
    half = z * math.sqrt(p * (1 - p) / count + z * z / (4 * count * count)) / denominator
    return max(0.0, center - half), min(1.0, center + half)


def summarize_statistics(
    records: Iterable[Mapping[str, MetricValue]],
) -> dict[str, dict[str, float | int]]:
    """Return n/mean/sample_std/95% CI or rate/Wilson CI for each metric."""
    rows = [validate_episode_metrics(row) for row in records]
    if not rows:
        return {}
    keys = set(rows[0])
    if any(set(row) != keys for row in rows[1:]):
        raise ValueError("all episodes must report the same metric keys")
    output: dict[str, dict[str, float | int]] = {}
    for key in sorted(keys):
        values = [row[key] for row in rows]
        if key in {"success", "collision"}:
            successes = sum(bool(value) for value in values)
            low, high = _wilson_interval(successes, len(values))
            output[key] = {
                "n": len(values),
                "count": successes,
                "rate": successes / len(values),
                "ci95_low": low,
                "ci95_high": high,
            }
        else:
            numeric = [float(value) for value in values]
            mean = math.fsum(numeric) / len(numeric)
            if len(numeric) > 1:
                squared_deviations = math.fsum(
                    (value - mean) ** 2 for value in numeric
                )
                std = math.sqrt(squared_deviations / (len(numeric) - 1))
            else:
                std = 0.0
            low, high = _mean_interval(numeric)
            output[key] = {
                "n": len(numeric),
                "mean": mean,
                "sample_std": std,
                "ci95_low": low,
                "ci95_high": high,
            }
    return output
