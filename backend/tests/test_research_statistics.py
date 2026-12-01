from __future__ import annotations

import pytest

from app.research.statistics import summarize_statistics


def test_statistics_reports_wilson_and_student_t_intervals() -> None:
    result = summarize_statistics([
        {"success": True, "collision": False, "duration_s": 2.0},
        {"success": True, "collision": False, "duration_s": 4.0},
        {"success": False, "collision": True, "duration_s": 6.0},
    ])
    assert result["success"]["rate"] == pytest.approx(2 / 3)
    assert result["success"]["ci95_low"] < 2 / 3 < result["success"]["ci95_high"]
    assert result["duration_s"]["mean"] == pytest.approx(4.0)
    assert result["duration_s"]["sample_std"] == pytest.approx(2.0)
    assert result["duration_s"]["ci95_low"] < 4.0 < result["duration_s"]["ci95_high"]


def test_statistics_single_sample_has_zero_width_mean_interval() -> None:
    result = summarize_statistics([{"success": True, "collision": False, "steps": 8}])
    assert result["steps"]["sample_std"] == 0.0
    assert result["steps"]["ci95_low"] == 8.0
    assert result["steps"]["ci95_high"] == 8.0


def test_statistics_rejects_inconsistent_metric_keys() -> None:
    with pytest.raises(ValueError, match="same metric keys"):
        summarize_statistics([
            {"success": True, "collision": False},
            {"success": False, "collision": False, "steps": 3},
        ])
