"""Validated, immutable configuration for reproducible simulation experiments."""
from __future__ import annotations
import hashlib
import json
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
    metadata: tuple[tuple[str, str], ...] = ()

    def __post_init__(self) -> None:
        for field_name in ("name", "algorithm", "scenario"):
            if not getattr(self, field_name).strip():
                raise ValueError(f"{field_name} must not be empty")
        if self.episodes < 1 or self.max_episode_steps < 1 or self.seed < 0:
            raise ValueError("episodes/max_episode_steps must be positive and seed non-negative")

    def to_dict(self) -> dict[str, object]:
        return asdict(self)

    def fingerprint(self) -> str:
        payload = json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(payload.encode("utf-8")).hexdigest()

    def episode_seed(self, episode_index: int) -> int:
        if not 0 <= episode_index < self.episodes:
            raise IndexError("episode_index is outside the configured experiment")
        return self.seed + episode_index
