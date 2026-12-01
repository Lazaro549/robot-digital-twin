# Research platform: technical direction

## Objective

Evolve Robot Digital Twin into a reproducible research environment for studying
how a mobile robot perceives, plans, decides and acts. Claims about algorithms
must be supported by repeatable experiments and explicit metrics.

## Decisions

- **Navigation:** classical navigation remains the reference controller. AI is
  introduced first in perception and state estimation, not as an unrestricted
  motor-command source.
- **Perception:** camera/vision is the selected direction. The current simulator
  does not yet produce camera frames; camera simulation must be implemented
  before vision models can be evaluated end-to-end.
- **Simulation:** preserve the Python engine as the fast deterministic baseline
  and add Gazebo/ROS 2 progressively behind adapters. Avoid a big-bang rewrite.
- **Safety:** a deterministic supervisor owns speed, acceleration, collision,
  emergency-stop and command-validity constraints. Learned components cannot
  bypass this boundary.

## Architecture boundaries

The experiment runner owns episode sequencing and reproducibility. An episode
adapter owns simulator setup/reset/stepping. The dataset recorder stores
append-only per-episode records. Evaluation reports success, collision, path
length, time, energy, recoveries, safety violations and inference latency
independently.

This first foundation uses the standard library and existing dependencies. It
does not claim to simulate a camera, train a model, run ROS 2 or launch Gazebo.

## Milestones

1. **Experiment foundation:** immutable configs, stable hashes, per-episode
   seeds, metric validation/aggregation, JSONL records and unit tests. Next,
   bind an adapter to SimulationEngine and expose experiment APIs.
2. **Baseline evaluation:** run A* across fixed scenarios and at least five
   seeds; preserve raw data and publish confidence intervals.
3. **Vision simulation:** add camera intrinsics, field of view, resolution,
   timestamps, noise/occlusion assumptions and deterministic seed behavior.
4. **Perception research:** establish image-processing baselines, then evaluate
   detection/segmentation models on held-out scenarios. Track precision,
   recall, latency and calibration.
5. **Hybrid navigation:** perception updates a world model; A* remains a
   transparent fallback. Put uncertainty thresholds and a safety supervisor
   between learned outputs and the actuator interface.
6. **ROS 2 / Gazebo:** implement optional adapters; validate units, timestamps,
   TF frames, sensor rates and command limits before hardware-in-loop work.

## Experiment protocol

- Store config fingerprint, source revision, scenario, algorithm, seed and
  per-episode metrics with every run.
- Keep training and held-out scenarios separate; never tune on test data.
- Compare algorithms under identical scenarios and seed sets.
- Report sample count, mean, standard deviation and confidence intervals.
  Never collapse safety and task performance into one weighted score.
- Preserve failed and incomplete episodes; do not silently discard collisions.

## Initial acceptance criteria

- Identical configuration yields identical config fingerprints and seed lists.
- Partial runs leave valid JSONL records that can be inspected.
- Invalid, non-finite or negative metric values fail fast.
- Existing simulator and API remain unchanged by this research package.
- No AI component can command motors without deterministic safety checks.

## Explicitly deferred

Camera model, neural network, reinforcement learning, database, MLflow, Gazebo
runtime, ROS 2 runtime, physical hardware and frontend experiment UI. Add these
after the baseline adapter and metrics are validated against the current engine.
