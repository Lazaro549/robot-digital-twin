"""Waypoint follower with adaptive lookahead (pure-pursuit style).

Controller, per cycle:

1. consume every waypoint already within ``wp_tol`` (never gets stuck on a pass-through);
2. pick the lookahead target: first waypoint at ``Ld`` ahead of the robot, or the
   goal when nothing is that far (so the robot decelerates into the goal);
3. ``omega = clamp(k_omega * heading_error)``, ``v = min(max_v, d + 0.05) * cos(err)^3``
   so it rotates in place when badly misaligned and slows for tight turns.

``blocked`` (obstacle inside the footprint+band, see the engine) starts a timer:
if the path stays blocked for ``blocked_timeout`` seconds the mission fails and
the engine may replan it (``reason`` in {"collision", "path blocked"}).
"""

from __future__ import annotations

import math
from enum import StrEnum

from app.robot.differential_drive import RobotParams, RobotState, wrap_angle


class NavState(StrEnum):
    IDLE = "idle"
    ACTIVE = "active"
    REACHED = "reached"
    FAILED = "failed"
    CANCELLED = "cancelled"


class PathExecutor:
    def __init__(
        self,
        goal_tol: float = 0.15,
        wp_tol: float = 0.25,
        blocked_timeout: float = 5.0,
        lookahead_min: float = 0.5,
        lookahead_max: float = 1.5,
        lookahead_k: float = 0.8,
    ):
        self.goal_tol, self.wp_tol, self.blocked_timeout = goal_tol, wp_tol, blocked_timeout
        self.lookahead_min, self.lookahead_max = lookahead_min, lookahead_max
        self.lookahead_k = lookahead_k
        self.k_omega = 3.0
        self.state: NavState = NavState.IDLE
        self.goal: tuple[float, float] | None = None
        self.idx: int = 0
        self.reason: str = ""
        self.path: list[tuple[float, float]] = []
        self._blocked = 0.0

    def start(
        self, path: list[tuple[float, float]], goal: tuple[float, float] | None
    ) -> None:
        self.path, self.goal, self.idx, self._blocked = path, goal, 0, 0.0
        self.state, self.reason = NavState.ACTIVE, ""

    def fail(self, reason: str) -> None:
        self.state, self.reason = NavState.FAILED, reason

    def cancel(self) -> None:
        if self.state == NavState.ACTIVE:
            self.state = NavState.CANCELLED

    def _distance(self, s: RobotState, pt: tuple[float, float]) -> float:
        return math.hypot(pt[0] - s.x, pt[1] - s.y)

    def _advance(self, s: RobotState) -> bool:
        """Consume waypoints; returns True when the goal has been reached.

        A waypoint is consumed when the robot is inside ``wp_tol`` **or** when it
        has crossed the plane perpendicular to the segment at that waypoint.  The
        second rule is what keeps an adaptive-lookahead controller from deadlocking
        (spinning in place) when it cuts a corner and ends up just past a waypoint
        it never actually touched.
        """
        while True:
            last = self.idx == len(self.path) - 1
            wx, wy = self.path[self.idx]
            dist = math.hypot(wx - s.x, wy - s.y)
            if last:
                if dist < self.goal_tol:
                    self.state = NavState.REACHED
                    return True
                return False
            nx, ny = self.path[self.idx + 1]
            passed = (s.x - wx) * (nx - wx) + (s.y - wy) * (ny - wy) > 0.0
            if dist < self.wp_tol or passed:
                self.idx += 1
                continue
            return False

    def _target(self, s: RobotState) -> tuple[float, float]:
        """First waypoint at lookahead distance ahead, else the final goal."""
        ld = min(self.lookahead_max, max(self.lookahead_min, self.lookahead_k * abs(s.v)))
        for pt in self.path[self.idx :]:
            if self._distance(s, pt) >= ld:
                return pt
        return self.path[-1]

    def command(
        self, s: RobotState, p: RobotParams, blocked: bool, dt: float
    ) -> tuple[float, float]:
        if self.state != NavState.ACTIVE:
            return 0.0, 0.0
        self._blocked = self._blocked + dt if blocked else 0.0
        if self._blocked > self.blocked_timeout:
            self.fail("path blocked")
            return 0.0, 0.0
        if self._advance(s):
            return 0.0, 0.0
        tx, ty = self._target(s)
        dist = math.hypot(tx - s.x, ty - s.y)
        err = wrap_angle(math.atan2(ty - s.y, tx - s.x) - s.theta)
        omega = max(-p.max_omega, min(p.max_omega, self.k_omega * err))
        v = min(p.max_v, 1.0 * dist + 0.05) * max(0.0, math.cos(err)) ** 3
        return v, omega
