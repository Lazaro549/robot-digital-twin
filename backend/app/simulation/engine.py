"""Simulation engine: owns world + robot + sensors + navigation. No I/O, no browser dependency.

Physical model notes
--------------------
* **Safety layer (NAV2-style speed regulation).** The commanded speed toward an
  obstacle is capped by what can still be braked::

      v_allowed = sqrt(2 * max_decel * (clearance - radius - SAFETY_CLEARANCE - v * LIDAR_PERIOD))

  where ``clearance`` is the distance from the robot *centre* along the front
  (or rear) cone.  The ``v * LIDAR_PERIOD`` term pays for scan staleness, so a
  100 ms-old sweep can never invalidate the guarantee.  A hard ``blocked`` flag
  additionally zeroes forward commands once the obstacle enters
  ``radius + BLOCKED_BAND``; that flag is what the navigation layer watches for
  its "path blocked" timeout.  Final arbiter remains the geometric collision test.
* **LiDAR.** Refreshed every ``LIDAR_PERIOD``; rays are carried in world frame so
  the safety cones can be evaluated against the *current* heading.
* **Sensors** are sampled on the simulation clock, never by telemetry readers, so
  seeded noise is a function of simulated time only (deterministic).
* **Recovery.** A failed navigation due to collision or blockage is replanned at
  most ``MAX_REPLANS`` times from the current pose.
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import replace

import numpy as np

from app.contracts.messages import LaserScan2D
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
from app.sensors import lidar
from app.sensors.imu import Imu
from app.sensors.odometry import Odometry
from app.simulation.world import Circle, Rect, World

GRID_RES = 0.2  # occupancy grid resolution [m]
NAV_MARGIN = 0.25  # extra clearance [m] kept while planning (radius is added on top)
SAFETY_CLEARANCE = 0.05  # minimum gap [m] kept between robot surface and obstacle
BLOCKED_BAND = 0.10  # band [m] beyond the footprint inside which motion counts as blocked
LIDAR_PERIOD = 0.1  # sweep period [s]
FRONT_HALF_ANGLE = 0.5  # half-angle [rad] of the forward/rear safety cones
IMU_PERIOD = 0.02  # IMU sample period [s]
MAX_REPLANS = 2  # automatic replans per goal
REPLAN_COOLDOWN = 0.5  # [s] between replan attempts
REPLAN_REASONS = frozenset({"collision", "path blocked"})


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
        name = (
            scenario or (self.world.name if hasattr(self, "world") else None) or self.cfg.scenario
        )
        self.world = World.load(name)
        x, y, th = self.world.start
        self.state = RobotState(x=x, y=y, theta=th)
        self.rng = np.random.default_rng(self.cfg.seed)
        self.imu = Imu(self.cfg.imu_noise, self.rng)
        # wheel scale error is drawn ONCE per reset (a radius mismatch is systematic),
        # so odometry drifts with distance travelled instead of averaging out.
        if self.cfg.odom_bias > 0.0:
            s1, s2 = self.rng.normal(0.0, self.cfg.odom_bias, 2)
            self._wheel_scale = (1.0 + float(s1), 1.0 + float(s2))
        else:
            self._wheel_scale = (1.0, 1.0)
        self.odom = Odometry(self.params.wheel_base, x, y, th)
        self.nav = PathExecutor()
        self.cmd = (0.0, 0.0)
        self.status, self.collided = "idle", False
        self._scan_stamp = 0.0
        self.scan = self._capture_scan()
        self._imu_t = 0.0
        self._replans = 0
        self._last_replan = -math.inf
        self._recovering = False
        self.events.clear()
        self._pending.clear()
        self.running = False

    def add_obstacle(self, kind: str, values: dict[str, float]) -> None:
        """Add a validated static obstacle and invalidate cached occupancy grids."""
        if kind == "rect":
            obstacle = Rect(**values)
            if obstacle.w <= 0 or obstacle.h <= 0:
                raise ValueError("rectangle width and height must be positive")
            if (
                obstacle.x < 0
                or obstacle.y < 0
                or obstacle.x + obstacle.w > self.world.width
                or obstacle.y + obstacle.h > self.world.height
            ):
                raise ValueError("obstacle must fit inside world bounds")
            self.world.rects.append(obstacle)
            if self.world.collides(self.state.x, self.state.y, self.params.radius):
                self.world.rects.pop()
                raise ValueError("obstacle overlaps the robot")
        elif kind == "circle":
            obstacle = Circle(**values)
            if (
                obstacle.r <= 0
                or obstacle.x - obstacle.r < 0
                or obstacle.y - obstacle.r < 0
                or obstacle.x + obstacle.r > self.world.width
                or obstacle.y + obstacle.r > self.world.height
            ):
                raise ValueError("circle must fit inside world bounds")
            self.world.circles.append(obstacle)
            if self.world.collides(self.state.x, self.state.y, self.params.radius):
                self.world.circles.pop()
                raise ValueError("obstacle overlaps the robot")
        else:
            raise ValueError("kind must be 'rect' or 'circle'")
        self.world._grid_cache.clear()
        self._event("world", f"added {kind} obstacle")
        if self.nav.state == NavState.ACTIVE and self.nav.goal is not None:
            path = self._plan(*self.nav.goal)
            if path:
                self.nav.start(path, self.nav.goal)
                self._event("navigation", "replanned after world update")
            else:
                self.nav.fail("world changed: goal unreachable")
                self.cmd = (0.0, 0.0)

    def _capture_scan(self) -> LaserScan2D:
        s = self.state
        return lidar.scan(
            self.world, s.x, s.y, s.theta, s.time, self.cfg.lidar_rays, self.cfg.lidar_range
        )

    def _event(self, kind: str, msg: str) -> None:
        e = {"time": round(self.state.time, 3), "kind": kind, "message": msg}
        self.events.append(e)
        self._pending.append(e)

    def set_speed(self, speed: float) -> None:
        """Runtime speed multiplier (0.1 .. 10).  The scheduler reads cfg each tick."""
        self.cfg = replace(self.cfg, speed=speed)

    @property
    def replans(self) -> int:
        """Automatic replans used for the current goal (0 before any recovery)."""
        return self._replans

    # --- inputs ----------------------------------------------------
    def set_command(self, v: float, omega: float) -> None:
        if self.nav.state == NavState.ACTIVE:
            self.nav.cancel()
            self._event("navigation", "cancelled by manual command")
        self.cmd = (v, omega)

    def _plan(self, x: float, y: float) -> list[tuple[float, float]] | None:
        inflation = self.params.radius + NAV_MARGIN
        return astar(
            self.world.occupancy_grid(GRID_RES, inflation),
            GRID_RES,
            (self.state.x, self.state.y),
            (x, y),
        )

    def set_goal(self, x: float, y: float) -> None:
        path = self._plan(x, y)
        if path is None:
            self.nav.fail("no path to goal")
            self._event("navigation", "goal rejected: no path")
            raise ValueError("no path to goal (blocked or outside the world)")
        self.cmd = (0.0, 0.0)
        self.nav.start(path, (x, y))
        self._replans, self._last_replan, self._recovering = 0, -math.inf, False
        self._event("navigation", f"goal set ({x:.2f}, {y:.2f}), {len(path)} waypoints")

    def cancel_goal(self) -> None:
        self.nav.cancel()
        self.cmd = (0.0, 0.0)
        self._event("navigation", "cancelled; zero velocity command applied")

    def _maybe_replan(self) -> None:
        """Recover a failed mission by planning again from the current pose."""
        goal, failure = self.nav.goal, self.nav.reason
        if goal is None or self._replans >= MAX_REPLANS:
            self._recovering = False
            return
        if self.state.time - self._last_replan < REPLAN_COOLDOWN:
            return
        self._replans += 1
        self._last_replan = self.state.time
        path = self._plan(*goal)
        if path:
            self.nav.start(path, goal)
            self._event(
                "navigation",
                f"replanned after '{failure}' "
                f"({self._replans}/{MAX_REPLANS}), {len(path)} waypoints",
            )
        else:
            self.nav.fail(f"no path after replan ({self._replans}/{MAX_REPLANS})")
            self._event("navigation", self.nav.reason)

    # --- safety ----------------------------------------------------
    def _cone_clearance(self, heading: float) -> float:
        """Distance to the nearest hit inside the cone centred on ``heading`` (inf = clear)."""
        ranges = self.scan.ranges
        if not ranges:
            return math.inf
        best = math.inf
        step = self.scan.angle_increment
        for k, r in enumerate(ranges):
            ray = self.scan.angle_min + k * step
            if abs(math.remainder(ray - heading, 2 * math.pi)) < FRONT_HALF_ANGLE:
                best = min(best, r)
        return best

    def _v_allowed(self, clearance: float, speed: float, p: RobotParams) -> float:
        """Max forward/reverse speed [m/s] that can still be braked to a stop."""
        if not math.isfinite(clearance):
            return p.max_v
        usable = clearance - p.radius - SAFETY_CLEARANCE - max(speed, 0.0) * LIDAR_PERIOD
        if usable <= 0.0:
            return 0.0
        return min(p.max_v, math.sqrt(2.0 * p.max_decel * usable))

    # --- stepping --------------------------------------------------
    def step(self, dt: float | None = None) -> None:
        dt = dt or self.cfg.dt
        s, p = self.state, self.params

        # sensors (simulation clock)
        if s.time - self._scan_stamp >= LIDAR_PERIOD - 1e-9:
            self.scan, self._scan_stamp = self._capture_scan(), s.time
        self._imu_t += dt
        if self._imu_t >= IMU_PERIOD - 1e-9:
            self.imu.sample(s, s.time)
            self._imu_t = 0.0

        front = self._cone_clearance(s.theta)
        rear = self._cone_clearance(s.theta + math.pi)
        blocked = front < p.radius + BLOCKED_BAND

        nav_was = self.nav.state
        if self.nav.state == NavState.ACTIVE:
            cv, cw = self.nav.command(s, p, blocked, dt)
        else:
            cv, cw = self.cmd
        if s.battery <= 0:
            cv = cw = 0.0
        if cv > 0.0:
            # safety layer: never aim faster than the available stopping distance allows
            cv = min(cv, self._v_allowed(front, max(s.v, 0.0), p))
            if blocked:
                cv = 0.0
        elif cv < 0.0:
            cv = max(cv, -self._v_allowed(rear, max(-s.v, 0.0), p))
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

        # odometry: wheel scale error + jitter, so it drifts away from the ground truth
        vl, vr = s.v_left, s.v_right
        if self.cfg.odom_bias > 0.0 or self.cfg.odom_noise > 0.0:
            k = (
                (1.0, 1.0)
                if self.cfg.odom_noise <= 0.0
                else tuple(1.0 + float(x) for x in self.rng.normal(0.0, self.cfg.odom_noise, 2))
            )
            vl = vl * self._wheel_scale[0] * k[0]
            vr = vr * self._wheel_scale[1] * k[1]
        self.odom.update(vl, vr, dt, s.time)

        if self.nav.state != nav_was:
            self._event("navigation", f"{self.nav.state.value} {self.nav.reason}".strip())
        if self.nav.state == NavState.FAILED and self.nav.reason in REPLAN_REASONS:
            self._recovering = True
        if self._recovering and self.nav.state == NavState.FAILED:
            # no-op while in cooldown; clears the flag once recovery is exhausted
            self._maybe_replan()
        self.status = (
            "depleted"
            if s.battery <= 0
            else "collision"
            if self.collided
            else "navigating"
            if self.nav.state == NavState.ACTIVE
            else "moving"
            if abs(s.v) > 1e-3 or abs(s.omega) > 1e-3
            else "idle"
        )

    # --- output ----------------------------------------------------
    def snapshot(self, include_events: bool = True) -> TelemetryMessage:
        """Serialise current state.

        ``include_events=False`` gives a *pure read*: only the telemetry channel
        (WebSocket / history) drains the pending-event buffer, so polling REST
        endpoints can never steal events from streaming clients.
        """
        s, scan = self.state, self.scan
        events: list[dict] = []
        if include_events:
            events, self._pending = self._pending, []
        odom, imu = self.odom.read(), self.imu.read()
        return TelemetryMessage.model_validate(
            {
                "timestamp": time.time(),
                "sim_time": s.time,
                "scenario": self.world.name,
                "simulation": "running" if self.running else "paused",
                "sim_rate_hz": self.sim_rate_hz,
                "robot": {**vars(s), "status": self.status},
                "lidar": {
                    "frame_id": scan.frame_id,
                    "stamp_sim": scan.stamp_sim,
                    "angle_min": scan.angle_min,
                    "angle_max": scan.angle_max,
                    "angle_increment": scan.angle_increment,
                    "range_min": scan.range_min,
                    "range_max": scan.range_max,
                    "ranges": scan.ranges,
                },
                "imu": vars(imu),
                "odometry": {
                    "stamp_sim": odom.stamp_sim,
                    "frame_id": odom.frame_id,
                    "child_frame_id": odom.child_frame_id,
                    "x": odom.pose.x,
                    "y": odom.pose.y,
                    "theta": odom.pose.theta,
                    "v": odom.twist.linear,
                    "omega": odom.twist.angular,
                },
                "navigation": {
                    "state": self.nav.state.value,
                    "goal": self.nav.goal,
                    "path": self.nav.path,
                    "waypoint_index": self.nav.idx,
                    "reason": self.nav.reason,
                    "replans": self._replans,
                },
                "events": events,
            }
        )
