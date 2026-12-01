from __future__ import annotations
import json
import pytest
from app.research.config import ExperimentConfig
from app.research.metrics import summarize, validate_episode_metrics
from app.research.recorder import DatasetRecorder
from app.research.runner import ExperimentRunner

def test_config_fingerprint_and_episode_seeds_are_stable() -> None:
    config = ExperimentConfig(episodes=3, seed=17)
    assert config.fingerprint() == ExperimentConfig(episodes=3, seed=17).fingerprint()
    assert [config.episode_seed(i) for i in range(3)] == [17, 18, 19]
    with pytest.raises(IndexError):
        config.episode_seed(3)

def test_config_rejects_invalid_episode_count() -> None:
    with pytest.raises(ValueError):
        ExperimentConfig(episodes=0)

def test_metrics_reject_nan_and_invalid_boolean() -> None:
    with pytest.raises(ValueError):
        validate_episode_metrics({"path_length_m": float("nan")})
    with pytest.raises(ValueError):
        validate_episode_metrics({"success": 1})

def test_summary_keeps_rates_and_individual_metrics() -> None:
    result = summarize([
        {"success": True, "collision": False, "path_length_m": 4.0},
        {"success": False, "collision": True, "path_length_m": 6.0},
    ])
    assert result == {"episodes": 2, "success_rate": 0.5, "collision_rate": 0.5, "path_length_m_mean": 5.0}

def test_runner_records_reproducible_episode_metadata(tmp_path) -> None:
    dataset = tmp_path / "runs" / "episodes.jsonl"
    config = ExperimentConfig(episodes=2, seed=9)
    runner = ExperimentRunner(DatasetRecorder(dataset))
    def fake_episode(seed: int, _: ExperimentConfig) -> dict[str, float | bool]:
        return {"success": seed == 9, "collision": False, "duration_s": 2.5}
    result = runner.run(config, fake_episode)
    rows = [json.loads(line) for line in dataset.read_text().splitlines()]
    assert len(rows) == 2
    assert [row["seed"] for row in rows] == [9, 10]
    assert result.summary["success_rate"] == 0.5
    assert rows[0]["config_fingerprint"] == config.fingerprint()
