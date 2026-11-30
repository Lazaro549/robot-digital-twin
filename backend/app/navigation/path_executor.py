"""Waypoint follower: heading-error P-control; outputs (v, omega) commands."""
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
    def __init__(self, goal_tol: float = 0.15, wp_tol: float = 0.25, blocked_timeout: float = 5.0):
        self.goal_tol, self.wp_tol, self.blocked_timeout = goal_tol, wp_tol, blocked_timeout
        self.state, self.goal, self.idx, self.reason = NavState.IDLE, None, 0, ""
        self.path: list[tuple[float, float]] = []
        self._blocked = 0.0

    def start(self, path, goal) -> None:
        self.path, self.goal, self.idx, self._blocked = path, goal, 0, 0.0
        self.state, self.reason = NavState.ACTIVE, ""

    def fail(self, reason: str) -> None:
        self.state, self.reason = NavState.FAILED, reason

    def cancel(self) -> None:
        if self.state == NavState.ACTIVE:
            self.state = NavState.CANCELLED

    def command(self, s: RobotState, p: RobotParams, blocked: bool, dt: float) -> tuple[float, float]:
        if self.state != NavState.ACTIVE:
            return 0.0, 0.0
        self._blocked = self._blocked + dt if blocked else 0.0
        if self._blocked > self.blocked_timeout:
            self.fail("path blocked")
            return 0.0, 0.0
        last = self.idx == len(self.path) - 1
        tx, ty = self.path[self.idx]
        dist = math.hypot(tx - s.x, ty - s.y)
        if dist < (self.goal_tol if last else self.wp_tol):
            if last:
                self.state = NavState.REACHED
                return 0.0, 0.0
            self.idx += 1
            return self.command(s, p, blocked, 0.0)
        err = wrap_angle(math.atan2(ty - s.y, tx - s.x) - s.theta)
        omega = max(-p.max_omega, min(p.max_omega, 3.0 * err))
        v = min(p.max_v, 1.0 * dist + 0.05) * max(0.0, math.cos(err)) ** 3
        return v, omega
