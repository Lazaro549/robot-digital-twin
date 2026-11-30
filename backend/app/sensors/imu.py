"""Simulated IMU: true yaw / yaw-rate plus seeded Gaussian noise.

Sampling is driven by the simulation clock (``sample`` is called from the engine
step), **never** by telemetry readers, so the noise sequence is a pure function
of the seed and the number of simulated steps — independent of how many clients
are connected or how often they poll the API.
"""

from __future__ import annotations

import numpy as np

from app.contracts.messages import FRAME_IMU, ImuSample
from app.robot.differential_drive import RobotState, wrap_angle


class Imu:
    def __init__(self, noise_std: float, rng: np.random.Generator):
        self.noise_std, self.rng = noise_std, rng
        self._last: ImuSample = ImuSample(0.0, FRAME_IMU, 0.0, 0.0)

    def sample(self, s: RobotState, stamp_sim: float) -> ImuSample:
        """Draw one noisy sample of (yaw, yaw-rate) for the given robot state."""
        n = self.rng.normal(0.0, self.noise_std, 2) if self.noise_std > 0 else (0.0, 0.0)
        self._last = ImuSample(
            stamp_sim=stamp_sim,
            frame_id=FRAME_IMU,
            yaw=wrap_angle(s.theta + float(n[0])),
            angular_velocity=s.omega + float(n[1]),
        )
        return self._last

    def read(self) -> ImuSample:
        """Last simulated sample; does **not** consume the random generator."""
        return self._last
