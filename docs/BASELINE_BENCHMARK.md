# Reproducible A* baseline benchmark

This benchmark exercises the existing Python kinematic simulator and its A*
planner/path follower. It is a software baseline, **not** a physical-robot or
sensor-localization evaluation.

## Run locally

From `backend/` with the project environment installed:

```bash
python -m app.research.benchmark --episodes 100 --seed 42
```

Optional arguments: `--output artifacts/astar-benchmark`, `--max-steps 2000`.
Each built-in scenario gets an append-only JSONL episode dataset and a JSON
report. Failed episodes remain in JSONL and are counted separately; they are
not silently converted into successful measurements.

## Run on GitHub Actions

Use **Actions → Research benchmark → Run workflow** on the
`feat/research-foundation` branch. The workflow accepts episodes per scenario,
the first seed and the maximum steps per episode. It uploads raw JSONL episodes
and the statistical report as a 30-day artifact, including when the benchmark
fails after producing partial output.

Each episode records execution provenance: resolved Git revision, whether the
working tree was dirty when the run began, Python interpreter, operating
system/platform, CPU architecture and key dependency versions. GitHub Actions'
`GITHUB_SHA` is detected automatically. For local runs, the runner resolves
the current Git HEAD; set `ROBOT_GIT_REVISION` to provide an explicit revision
in custom environments. The runner never invents a revision and records
`unknown` only if all detection methods fail.

## Interpretation

- Success and collision are reported as rates with 95% Wilson score intervals.
- Continuous metrics report sample mean, sample standard deviation and a 95%
  confidence interval for the mean (Student-t critical values for up to 31
  samples; normal approximation for larger samples).
- A single successful episode has a zero-width interval as a descriptive
  placeholder, not evidence of low uncertainty.
- Compare algorithms only on matching scenarios and seed sets. This runner
  currently implements A* only; it does not claim a comparison with RL.
- A run with failed episodes is incomplete. Inspect its JSONL error records
  before drawing conclusions; the statistical summary covers completed episodes.

The Python navigation controller uses ground-truth pose. Sensor noise affects
sensor telemetry but is not currently fed into the navigation controller.
Therefore this benchmark does not measure localization robustness, camera
perception, dynamic-obstacle handling, sim-to-real transfer, or physical safety.
