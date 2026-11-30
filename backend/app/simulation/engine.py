"""Simulation engine: owns world + robot + sensors + navigation. No I/O, no browser dependency."""
from __future__ import annotations

import math
import time
from collections import deque

import numpy as np

from app.core.config import Settings
from app.navigation.path_executor import NavState, PathExecutor
from app.navigation.planner import astar
from app.robot.differential_drive import (
    RobotParams,
    RobotState,
    apply_command,
    battery_drain,
    integrate_pose,
)
from app.schemas.telemetry import TelemetryMessage
from app.sensors.imu import Imu
from app.sensors.lidar import cast_scan
from app.sensors.odometry import Odometry
from app.simulation.world import World

GRID_RES, NAV_MARGIN, STOP_DIST, LIDAR_PERIOD = 0.2, 0.15, 0.25, 0.1


class SimulationEngine:
    def __init__(self, settings: Settings, params: RobotParams | None = None):
        self.cfg, self.params = settings, params or RobotParams()
        self.world: World
        self.running = False
        self.events: deque[dict] = deque(maxlen=200)
        self._pending: list[dict] = []
        self.sim_rate_hz = 0.0
        self.reset(settings.scenario)

    # --- lifecycle -------------------------------------------------
    def reset(self, scenario: str | None = None) -> None:
        self.world = World.load(scenario or getattr(self, "world", None) and self.world.name or self.cfg.scenario)
        x, y, th = self.world.start
        self.state = RobotState(x=x, y=y, theta=th)
        self.rng = np.random.default_rng(self.cfg.seed)
        self.imu = Imu(self.cfg.imu_noise, self.rng)
        self.odom = Odometry(self.params.wheel_base, x, y, th)
        self.nav = PathExecutor()
        self.cmd = (0.0, 0.0)
        self.status, self.collided = "idle", False
        self.scan = cast_scan(self.world, x, y, th, self.cfg.lidar_rays, self.cfg.lidar_range)
        self._lidar_t = 0.0
        self.events.clear(); self._pending.clear()
        self.running = False

    def _event(self, kind: str, msg: str) -> None:
        e = {"time": round(self.state.time, 3), "kind": kind, "message": msg}
        self.events.append(e); self._pending.append(e)

    # --- inputs ----------------------------------------------------
    def set_command(self, v: float, omega: float) -> None:
        if self.nav.state == NavState.ACTIVE:
            self.nav.cancel(); self._event("navigation", "cancelled by manual command")
        self.cmd = (v, omega)

    def set_goal(self, x: float, y: float) -> None:
        inflation = self.params.radius + NAV_MARGIN
        path = astar(self.world.occupancy_grid(GRID_RES, inflation), GRID_RES,
                     (self.state.x, self.state.y), (x, y))
        if path is None:
            self.nav.fail("no path to goal")
            self._event("navigation", "goal rejected: no path")
            raise ValueError("no path to goal (blocked or outside the world)")
        self.cmd = (0.0, 0.0)
        self.nav.start(path, (x, y))
        self._event("navigation", f"goal set ({x:.2f}, {y:.2f}), {len(path)} waypoints")

    def cancel_goal(self) -> None:
        self.nav.cancel(); self._event("navigation", "cancelled")

    # --- stepping --------------------------------------------------
    def step(self, dt: float | None = None) -> None:
        dt = dt or self.cfg.dt
        s, p = self.state, self.params
        if self._lidar_t >= LIDAR_PERIOD:
            self.scan, self._lidar_t = cast_scan(self.world, s.x, s.y, s.theta,
                                                 self.cfg.lidar_rays, self.cfg.lidar_range), 0.0
        self._lidar_t += dt
        n = len(self.scan)
        front = min(self.scan[k] for k in range(n) if abs(math.remainder(2 * math.pi * k / n, 2 * math.pi)) < 0.5) if n else math.inf
        blocked = front < STOP_DIST

        nav_was = self.nav.state
        if self.nav.state == NavState.ACTIVE:
            cv, cw = self.nav.command(s, p, blocked, dt)
        else:
            cv, cw = self.cmd
        if s.battery <= 0:
            cv = cw = 0.0
        elif blocked and cv > 0:
            cv = 0.0  # safe stop: refuse forward motion toward a close obstacle
        apply_command(s, p, cv, cw, dt)

        nx, ny, nth = integrate_pose(s.x, s.y, s.theta, s.v, s.omega, dt)
        if self.world.collides(nx, ny, p.radius):
            s.theta = nth
            s.v = s.v_left = s.v_right = 0.0
            if not self.collided:
                self._event("collision", f"collision at ({s.x:.2f}, {s.y:.2f})")
            self.collided = True
            if self.nav.state == NavState.ACTIVE:
                self.nav.fail("collision")
        else:
            s.x, s.y, s.theta = nx, ny, nth
            self.collided = False
        s.battery = max(0.0, s.battery - battery_drain(p, s.v, s.omega, dt))
        s.time += dt
        self.odom.update(s.v_left, s.v_right, dt, s.time)

        if self.nav.state != nav_was:
            self._event("navigation", f"{self.nav.state.value} {self.nav.reason}".strip())
        self.status = ("depleted" if s.battery <= 0 else "collision" if self.collided
                       else "navigating" if self.nav.state == NavState.ACTIVE
                       else "moving" if abs(s.v) > 1e-3 or abs(s.omega) > 1e-3 else "idle")

    # --- output ----------------------------------------------------
    def snapshot(self) -> TelemetryMessage:
        s, n = self.state, len(self.scan)
        events, self._pending = self._pending, []
        return TelemetryMessage.model_validate({
            "timestamp": time.time(), "sim_time": s.time, "scenario": self.world.name,
            "simulation": "running" if self.running else "paused", "sim_rate_hz": self.sim_rate_hz,
            "robot": {**vars(s), "status": self.status},
            "lidar": {"angle_min": 0.0, "angle_increment": 2 * math.pi / max(n, 1),
                      "max_range": self.cfg.lidar_range, "ranges": self.scan},
            "imu": self.imu.read(s), "odometry": self.odom.read(),
            "navigation": {"state": self.nav.state.value, "goal": self.nav.goal,
                           "path": self.nav.path, "waypoint_index": self.nav.idx,
                           "reason": self.nav.reason},
            "events": events})
