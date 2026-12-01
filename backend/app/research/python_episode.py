"""A* episode adapter for the existing deterministic Python simulator."""

from __future__ import annotations

import math

from app.core.config import Settings
from app.navigation.path_executor import NavState
from app.research.config import ExperimentConfig
from app.simulation.engine import SimulationEngine

DEFAULT_GOALS: dict[str, tuple[float, float]] = {
    "empty_room": (8.0, 4.0),
    "obstacle_course": (11.0, 7.0),
    "warehouse": (15.0, 9.0),
    "navigation_challenge": (11.0, 11.0),
}


def run_python_episode(seed: int, config: ExperimentConfig) -> dict[str, float | int | bool]:
    """Run one A* mission and return only metrics measured by the simulator."""
    if config.algorithm != "astar":
        raise ValueError("the Python simulator adapter currently supports only A*")
    goal = config.goal or DEFAULT_GOALS.get(config.scenario)
    if goal is None:
        raise ValueError(
            f"scenario {config.scenario!r} has no default research goal; configure goal explicitly"
        )

    noise = config.sensor_noise
    settings = Settings(
        scenario=config.scenario,
        seed=seed,
        imu_noise=0.01 if noise else 0.0,
        odom_bias=0.01 if noise else 0.0,
        odom_noise=0.001 if noise else 0.0,
    )
    engine = SimulationEngine(settings)
    engine.set_goal(*goal)

    previous_x, previous_y = engine.state.x, engine.state.y
    path_length_m = 0.0
    steps = 0
    collision_detected = False

    for _ in range(config.max_episode_steps):
        steps += 1
        engine.step()
        current_x, current_y = engine.state.x, engine.state.y
        path_length_m += math.hypot(current_x - previous_x, current_y - previous_y)
        previous_x, previous_y = current_x, current_y
        collision_detected = collision_detected or engine.collided
        if engine.nav.state != NavState.ACTIVE:
            break

    return {
        "success": engine.nav.state == NavState.REACHED,
        "collision": collision_detected,
        "path_length_m": path_length_m,
        "duration_s": engine.state.time,
        "energy_used_pct": 100.0 - engine.state.battery,
        "recoveries": engine.replans,
        "steps": steps,
        "final_goal_error_m": math.hypot(
            goal[0] - engine.state.x, goal[1] - engine.state.y
        ),
    }
