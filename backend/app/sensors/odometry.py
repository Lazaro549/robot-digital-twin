"""Wheel odometry: dead-reckoning from wheel speeds only.

Wheel speeds are *inputs*, so any encoder error injected by the caller (see
``SimulationEngine.step``) makes the odometry drift away from the ground truth,
which is what makes it a useful sensor instead of a copy of the truth.
"""

from __future__ import annotations

from collections import deque

from app.contracts.messages import FRAME_BASE_LINK, FRAME_ODOM, OdometrySample, Pose2D, Twist2D
from app.robot.differential_drive import body_speeds, integrate_pose


class Odometry:
    def __init__(
        self,
        wheel_base: float,
        x: float = 0.0,
        y: float = 0.0,
        theta: float = 0.0,
        history: int = 300,
    ) -> None:
        self.base = wheel_base
        self.x, self.y, self.theta, self.v, self.omega = x, y, theta, 0.0, 0.0
        self.stamp = 0.0
        self.history: deque[tuple[float, float, float, float]] = deque(maxlen=history)

    def reset(self, x: float, y: float, theta: float) -> None:
        self.x, self.y, self.theta, self.v, self.omega = x, y, theta, 0.0, 0.0
        self.stamp = 0.0
        self.history.clear()

    def update(self, v_left: float, v_right: float, dt: float, t: float) -> None:
        self.v, self.omega = body_speeds(v_left, v_right, self.base)
        self.x, self.y, self.theta = integrate_pose(
            self.x, self.y, self.theta, self.v, self.omega, dt
        )
        self.stamp = t
        self.history.append((t, self.x, self.y, self.theta))

    def read(self) -> OdometrySample:
        return OdometrySample(
            stamp_sim=self.stamp,
            frame_id=FRAME_ODOM,
            child_frame_id=FRAME_BASE_LINK,
            pose=Pose2D(self.x, self.y, self.theta, FRAME_ODOM),
            twist=Twist2D(self.v, self.omega),
        )
