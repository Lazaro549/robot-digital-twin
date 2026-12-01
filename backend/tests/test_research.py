from __future__ import annotations

import json

import pytest

from app.research.config import ExperimentConfig
from app.research.metrics import summarize, validate_episode_metrics
from app.research.python_episode import run_python_episode
from app.research.recorder import DatasetRecorder
from app.research.runner import ExperimentRunner
from app.research.runtime import collect_runtime_metadata


def test_config_fingerprint_and_episode_seeds_are_stable() -> None:
    config = ExperimentConfig(episodes=3, seed=17)
    assert config.fingerprint() == ExperimentConfig(episodes=3, seed=17).fingerprint()
    assert [config.episode_seed(i) for i in range(3)] == [17, 18, 19]
    with pytest.raises(IndexError):
        config.episode_seed(3)


def test_config_rejects_invalid_values() -> None:
    with pytest.raises(ValueError):
        ExperimentConfig(episodes=0)
    with pytest.raises(ValueError):
        ExperimentConfig(goal=(float("nan"), 1.0))
    with pytest.raises(ValueError):
        ExperimentConfig(metadata=(("source", "a"), ("source", "b")))
    with pytest.raises(ValueError):
        ExperimentConfig(sensor_noise="false")  # type: ignore[arg-type]


def test_metrics_reject_nan_and_invalid_boolean() -> None:
    with pytest.raises(ValueError):
        validate_episode_metrics(
            {"success": True, "collision": False, "path_length_m": float("nan")}
        )
    with pytest.raises(ValueError):
        validate_episode_metrics({"success": 1, "collision": False})
    with pytest.raises(ValueError, match="include success and collision"):
        validate_episode_metrics({"path_length_m": 1.0})


def test_summary_keeps_rates_and_individual_metrics() -> None:
    result = summarize(
        [
            {"success": True, "collision": False, "path_length_m": 4.0},
            {"success": False, "collision": True, "path_length_m": 6.0},
        ]
    )
    assert result == {
        "episodes": 2,
        "success_rate": 0.5,
        "collision_rate": 0.5,
        "path_length_m_mean": 5.0,
    }


def test_summary_rejects_inconsistent_metric_schemas() -> None:
    with pytest.raises(ValueError, match="same metric keys"):
        summarize(
            [
                {"success": True, "collision": False},
                {"success": False, "collision": False, "path_length_m": 2.0},
            ]
        )


def test_runtime_metadata_prefers_explicit_revision(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("ROBOT_GIT_REVISION", "test-revision")
    monkeypatch.setenv("GITHUB_SHA", "ci-revision")
    metadata = collect_runtime_metadata()
    assert metadata["source_revision"] == "test-revision"
    assert metadata["python_version"]
    assert metadata["platform"]
    assert set(metadata["packages"]) == {"numpy", "fastapi", "pydantic", "uvicorn"}


def test_runtime_metadata_uses_ci_revision_when_no_override(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.delenv("ROBOT_GIT_REVISION", raising=False)
    monkeypatch.setenv("GITHUB_SHA", "ci-revision")
    assert collect_runtime_metadata()["source_revision"] == "ci-revision"


def test_runner_records_reproducible_episode_metadata(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv("ROBOT_GIT_REVISION", "test-commit")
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
    assert all(row["status"] == "completed" for row in rows)
    assert all(row["source_revision"] == "test-commit" for row in rows)
    assert all(row["runtime"]["working_tree_dirty"] is not None for row in rows)
    assert rows[0]["runtime"] == rows[1]["runtime"]


def test_runner_preserves_failed_episodes_and_continues(tmp_path) -> None:
    dataset = tmp_path / "episodes.jsonl"
    config = ExperimentConfig(episodes=3)
    runner = ExperimentRunner(DatasetRecorder(dataset))

    def episode(seed: int, _: ExperimentConfig) -> dict[str, float | bool]:
        if seed == 43:
            raise RuntimeError("synthetic simulator failure")
        return {"success": True, "collision": False}

    result = runner.run(config, episode)
    rows = [json.loads(line) for line in dataset.read_text().splitlines()]
    assert result.failed_episodes == 1
    assert result.summary["episodes"] == 2
    assert rows[1]["status"] == "failed"
    assert rows[1]["error"]["type"] == "RuntimeError"


def test_python_episode_uses_existing_engine_reproducibly() -> None:
    config = ExperimentConfig(
        episodes=1, seed=7, scenario="obstacle_course", max_episode_steps=6_000
    )
    first = run_python_episode(config.seed, config)
    second = run_python_episode(config.seed, config)
    assert first == second
    assert first["success"] is True
    assert first["collision"] is False
    assert first["steps"] <= config.max_episode_steps


def test_python_episode_does_not_mislabel_other_algorithms() -> None:
    config = ExperimentConfig(episodes=1, algorithm="ppo")
    with pytest.raises(ValueError, match="only A"):
        run_python_episode(config.seed, config)
