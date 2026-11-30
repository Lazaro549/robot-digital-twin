"""Environment-driven configuration (see .env.example)."""

from __future__ import annotations

import os
from dataclasses import dataclass


@dataclass(frozen=True)
class Settings:
    dt: float = 0.02  # fixed simulation timestep [s]
    speed: float = 1.0  # simulation speed multiplier
    telemetry_hz: float = 20.0
    history_size: int = 600
    scenario: str = "obstacle_course"
    seed: int = 42
    lidar_rays: int = 72
    lidar_range: float = 6.0
    imu_noise: float = 0.01
    odom_bias: float = 0.01  # systematic per-wheel scale error (e.g. radius mismatch) [%]
    odom_noise: float = 0.001  # per-step multiplicative jitter on wheel speeds
    cors_origins: tuple[str, ...] = ("http://localhost:5173",)

    @classmethod
    def from_env(cls) -> Settings:
        e = os.environ.get
        return cls(
            dt=float(e("SIM_DT", 0.02)),
            speed=float(e("SIM_SPEED", 1.0)),
            telemetry_hz=float(e("TELEMETRY_HZ", 20)),
            history_size=int(e("HISTORY_SIZE", 600)),
            scenario=e("SIM_SCENARIO", "obstacle_course"),
            seed=int(e("SIM_SEED", 42)),
            lidar_rays=int(e("LIDAR_RAYS", 72)),
            lidar_range=float(e("LIDAR_RANGE", 6.0)),
            imu_noise=float(e("IMU_NOISE", 0.01)),
            odom_bias=float(e("ODOM_BIAS", 0.01)),
            odom_noise=float(e("ODOM_NOISE", 0.001)),
            cors_origins=tuple(e("CORS_ORIGINS", "http://localhost:5173").split(",")),
        )
