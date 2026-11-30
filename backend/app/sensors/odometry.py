"""Wheel odometry: dead-reckoning from wheel speeds only (drifts if wheel data is noisy)."""
from __future__ import annotations

from collections import deque

from app.robot.differential_drive import body_speeds, integrate_pose


class Odometry:
    def __init__(self, wheel_base: float, x=0.0, y=0.0, theta=0.0, history=300):
        self.base = wheel_base
        self.x, self.y, self.theta, self.v, self.omega = x, y, theta, 0.0, 0.0
        self.history: deque[tuple[float, float, float, float]] = deque(maxlen=history)

    def reset(self, x: float, y: float, theta: float) -> None:
        self.x, self.y, self.theta, self.v, self.omega = x, y, theta, 0.0, 0.0
        self.history.clear()

    def update(self, v_left: float, v_right: float, dt: float, t: float) -> None:
        self.v, self.omega = body_speeds(v_left, v_right, self.base)
        self.x, self.y, self.theta = integrate_pose(self.x, self.y, self.theta, self.v, self.omega, dt)
        self.history.append((t, self.x, self.y, self.theta))

    def read(self) -> dict[str, float]:
        return {"x": self.x, "y": self.y, "theta": self.theta, "v": self.v, "omega": self.omega}
