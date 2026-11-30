"""Simulated IMU: true yaw / yaw-rate plus seeded Gaussian noise."""
from __future__ import annotations

import numpy as np

from app.robot.differential_drive import RobotState, wrap_angle


class Imu:
    def __init__(self, noise_std: float, rng: np.random.Generator):
        self.noise_std, self.rng = noise_std, rng

    def read(self, s: RobotState) -> dict[str, float]:
        n = self.rng.normal(0.0, self.noise_std, 2) if self.noise_std > 0 else (0.0, 0.0)
        return {"yaw": wrap_angle(s.theta + float(n[0])), "angular_velocity": s.omega + float(n[1])}
