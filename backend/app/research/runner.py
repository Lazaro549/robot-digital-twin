"""Experiment runner decoupled from the simulator implementation."""
from __future__ import annotations
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any
from app.research.config import ExperimentConfig
from app.research.metrics import summarize, validate_episode_metrics
from app.research.recorder import DatasetRecorder

EpisodeFunction = Callable[[int, ExperimentConfig], Mapping[str, float | int | bool]]

@dataclass(frozen=True, slots=True)
class ExperimentResult:
    config_fingerprint: str
    episodes: tuple[dict[str, float | int | bool], ...]
    summary: dict[str, float | int]

class ExperimentRunner:
    """Run seeded episodes through an injected simulator adapter."""
    def __init__(self, recorder: DatasetRecorder | None = None) -> None:
        self.recorder = recorder

    def run(self, config: ExperimentConfig, episode_fn: EpisodeFunction) -> ExperimentResult:
        records: list[dict[str, float | int | bool]] = []
        fingerprint = config.fingerprint()
        for index in range(config.episodes):
            seed = config.episode_seed(index)
            metrics = validate_episode_metrics(episode_fn(seed, config))
            row: dict[str, Any] = {
                "experiment": config.name, "algorithm": config.algorithm,
                "scenario": config.scenario, "config_fingerprint": fingerprint,
                "episode": index, "seed": seed, "metrics": metrics,
            }
            records.append(metrics)
            if self.recorder is not None:
                self.recorder.record(row)
        return ExperimentResult(fingerprint, tuple(records), summarize(records))
