"""Experiment runner decoupled from the simulator implementation."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

from app.research.config import ExperimentConfig
from app.research.metrics import (
    EpisodeMetrics,
    MetricValue,
    summarize,
    validate_episode_metrics,
)
from app.research.recorder import DatasetRecorder

EpisodeFunction = Callable[[int, ExperimentConfig], Mapping[str, MetricValue]]


@dataclass(frozen=True, slots=True)
class ExperimentResult:
    config_fingerprint: str
    episodes: tuple[EpisodeMetrics, ...]
    summary: dict[str, float | int]
    failed_episodes: int = 0


class ExperimentRunner:
    """Run seeded episodes and preserve failed attempts in the append-only dataset."""

    def __init__(self, recorder: DatasetRecorder | None = None) -> None:
        self.recorder = recorder

    def run(self, config: ExperimentConfig, episode_fn: EpisodeFunction) -> ExperimentResult:
        records: list[EpisodeMetrics] = []
        failed_episodes = 0
        fingerprint = config.fingerprint()

        for index in range(config.episodes):
            seed = config.episode_seed(index)
            row: dict[str, Any] = {
                "experiment": config.name,
                "algorithm": config.algorithm,
                "scenario": config.scenario,
                "config_fingerprint": fingerprint,
                "episode": index,
                "seed": seed,
            }
            try:
                metrics = validate_episode_metrics(episode_fn(seed, config))
            except Exception as exc:
                failed_episodes += 1
                row.update(
                    {
                        "status": "failed",
                        "error": {"type": type(exc).__name__, "message": str(exc)},
                    }
                )
            else:
                records.append(metrics)
                row.update({"status": "completed", "metrics": metrics})

            if self.recorder is not None:
                self.recorder.record(row)

        return ExperimentResult(
            fingerprint, tuple(records), summarize(records), failed_episodes
        )
