"""Validated, immutable configuration for reproducible simulation experiments."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass


@dataclass(frozen=True, slots=True)
class ExperimentConfig:
    name: str = "navigation_baseline"
    algorithm: str = "astar"
    scenario: str = "obstacle_course"
    episodes: int = 100
    seed: int = 42
    sensor_noise: bool = True
    max_episode_steps: int = 2_000
    goal: tuple[float, float] | None = None
    metadata: tuple[tuple[str, str], ...] = ()

    def __post_init__(self) -> None:
        for field_name in ("name", "algorithm", "scenario"):
            value = getattr(self, field_name)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"{field_name} must not be empty")
        if (
            isinstance(self.episodes, bool)
            or not isinstance(self.episodes, int)
            or self.episodes < 1
        ):
            raise ValueError("episodes must be a positive integer")
        if (
            isinstance(self.max_episode_steps, bool)
            or not isinstance(self.max_episode_steps, int)
            or self.max_episode_steps < 1
        ):
            raise ValueError("max_episode_steps must be a positive integer")
        if isinstance(self.seed, bool) or not isinstance(self.seed, int) or self.seed < 0:
            raise ValueError("seed must be a non-negative integer")
        if not isinstance(self.sensor_noise, bool):
            raise ValueError("sensor_noise must be boolean")
        if self.goal is not None and (
            len(self.goal) != 2
            or any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0
                for value in self.goal
            )
        ):
            raise ValueError("goal must contain two finite, non-negative coordinates")
        metadata_keys = [key for key, _ in self.metadata]
        if len(metadata_keys) != len(set(metadata_keys)):
            raise ValueError("metadata keys must be unique")

    def to_dict(self) -> dict[str, object]:
        return asdict(self)

    def fingerprint(self) -> str:
        payload = json.dumps(
            self.to_dict(), sort_keys=True, separators=(",", ":"), allow_nan=False
        )
        return hashlib.sha256(payload.encode("utf-8")).hexdigest()

    def episode_seed(self, episode_index: int) -> int:
        if (
            isinstance(episode_index, bool)
            or not isinstance(episode_index, int)
            or not 0 <= episode_index < self.episodes
        ):
            raise IndexError("episode_index is outside the configured experiment")
        return self.seed + episode_index
