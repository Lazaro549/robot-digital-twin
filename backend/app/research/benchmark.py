"""Command-line baseline benchmark for the built-in Python A* simulator."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from app.research.config import ExperimentConfig
from app.research.python_episode import run_python_episode
from app.research.recorder import DatasetRecorder
from app.research.runner import ExperimentRunner
from app.research.statistics import summarize_statistics
from app.simulation.world import World


def run_benchmark(
    output: Path, episodes: int = 100, seed: int = 42, max_steps: int = 2000
) -> dict[str, object]:
    """Run every built-in scenario, retaining episode-level JSONL records."""
    results: dict[str, object] = {}
    for scenario in World.scenarios():
        config = ExperimentConfig(
            name=f"astar_{scenario}",
            algorithm="astar",
            scenario=scenario,
            episodes=episodes,
            seed=seed,
            max_episode_steps=max_steps,
        )
        dataset = output / f"{scenario}.jsonl"
        result = ExperimentRunner(DatasetRecorder(dataset)).run(
            config, run_python_episode
        )
        results[scenario] = {
            "config": config.to_dict(),
            "fingerprint": result.config_fingerprint,
            "completed_episodes": len(result.episodes),
            "failed_episodes": result.failed_episodes,
            "summary": result.summary,
            "statistics": summarize_statistics(result.episodes),
            "dataset": str(dataset),
        }
    report = {"benchmark": "python_astar_baseline", "scenarios": results}
    output.mkdir(parents=True, exist_ok=True)
    (output / "report.json").write_text(
        json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("artifacts/astar-benchmark"))
    parser.add_argument("--episodes", type=int, default=100)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--max-steps", type=int, default=2000)
    args = parser.parse_args()
    if args.episodes < 1 or args.max_steps < 1 or args.seed < 0:
        parser.error("episodes/max-steps must be positive and seed non-negative")
    report = run_benchmark(args.output, args.episodes, args.seed, args.max_steps)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
