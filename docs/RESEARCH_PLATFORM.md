# Research platform: technical direction

## Objective

Evolve Robot Digital Twin into a reproducible research environment for studying
how a mobile robot perceives, plans, decides and acts. Claims about algorithms
must be supported by repeatable experiments and explicit metrics.

## Decisions

- **Navigation:** classical A* remains the reference planner and the existing
  path follower remains the baseline controller.
- **Perception:** camera/vision is the selected direction for future learning
  experiments. The current simulator does not produce camera frames; camera
  simulation and its observation contract are not implemented yet.
- **Simulation:** preserve the Python engine as the fast deterministic baseline
  and add Gazebo/ROS 2 progressively behind adapters. Avoid a big-bang rewrite.
- **Safety:** the existing deterministic speed regulation and collision arbiter
  remain authoritative. Learned components must not bypass this boundary.

## Implemented research foundation

The research package currently provides:

- immutable experiment configuration and SHA-256 configuration fingerprints;
- deterministic per-episode seed derivation;
- metric validation and aggregation with consistent metric schemas;
- append-only JSONL episode records, including failed attempts;
- an experiment runner that continues after an individual episode failure;
- an A* episode adapter connected to the existing SimulationEngine;
- runtime provenance: Git revision (explicit override, GitHub Actions SHA, then
  local Git HEAD), dirty-worktree indicator, Python version, OS/platform,
  machine architecture and versions of NumPy, FastAPI, Pydantic and Uvicorn.

Set `ROBOT_GIT_REVISION` to override revision detection in custom build systems.
GitHub Actions' `GITHUB_SHA` is used automatically. If neither is available,
the runner tries local Git metadata and records `unknown` only as a last resort.
A missing package version is recorded as null rather than guessed.

Run a small baseline from the backend directory:

```python
from pathlib import Path

from app.research.config import ExperimentConfig
from app.research.python_episode import run_python_episode
from app.research.recorder import DatasetRecorder
from app.research.runner import ExperimentRunner

config = ExperimentConfig(episodes=5, seed=42, scenario="obstacle_course")
runner = ExperimentRunner(DatasetRecorder(Path("artifacts/episodes.jsonl")))
result = runner.run(config, run_python_episode)
print(result.summary)
print("failed episodes:", result.failed_episodes)
```

The adapter reports success, collision, travelled path length, simulated duration,
battery percentage consumed, recovery count, steps and final goal error. It does
not claim to measure safety interventions that the engine does not expose.

**Important sensor limitation:** the current path follower consumes the simulator's
ground-truth robot pose. Enabling `sensor_noise` changes IMU/odometry telemetry,
but those noisy measurements are not yet inputs to navigation decisions. These
experiments therefore do not evaluate localization or sensor-noise robustness.

## Experiment protocol

- Store config fingerprint, source revision, runtime provenance, scenario,
  algorithm, seed and per-episode metrics with every run.
- Keep training and held-out scenarios separate; never tune on test data.
- Compare algorithms under identical scenarios and seed sets.
- Report sample count, mean, standard deviation and confidence intervals
  before making comparative claims.
- Preserve failed and incomplete episodes; do not silently discard collisions.
- Treat the Python engine as a kinematic simulation, not physical validation.

## Milestones

1. **Research foundation:** configuration, seeds, metrics, JSONL persistence,
   failure preservation, runtime provenance and Python A* episode adapter
   (implemented).
2. **Baseline evaluation:** run A* across fixed scenarios and at least five
   seeds; preserve raw data and publish statistical uncertainty.
3. **Vision simulation:** add camera intrinsics, field of view, resolution,
   timestamps, noise/occlusion assumptions and deterministic seed behavior.
4. **Perception research:** establish image-processing baselines, then evaluate
   detection/segmentation models on held-out scenarios. Track precision,
   recall, latency and calibration.
5. **Hybrid navigation and RL:** introduce Gymnasium only after camera
   observations, action semantics, reward design and held-out evaluation are
   specified. Keep A* as a transparent reference and fallback.
6. **ROS 2 / Gazebo:** implement optional adapters; validate units, timestamps,
   TF frames, sensor rates and command limits before hardware-in-loop work.

## Explicitly deferred

Camera model, neural network, reinforcement learning, database, MLflow, Gazebo
runtime, ROS 2 runtime, physical hardware, asynchronous experiment API and
frontend experiment UI. Add these after baseline experiments are measured and
reviewed.
