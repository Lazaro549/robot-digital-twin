"""Typed domain contracts shared by sensors, engine and the ROS 2 bridge.

These are *domain* messages (SI units, explicit frames, simulation stamps), not
wire formats.  The wire format is the Pydantic schema in ``app.schemas``; the
ROS 2 mapping table lives in ``docs/ROS2-MAPPING.md``.
"""

from __future__ import annotations

from app.contracts.messages import (
    FRAME_BASE_LINK,
    FRAME_IMU,
    FRAME_LASER,
    FRAME_MAP,
    FRAME_ODOM,
    ImuSample,
    LaserScan2D,
    OdometrySample,
    Pose2D,
    Twist2D,
)

__all__ = [
    "FRAME_BASE_LINK",
    "FRAME_IMU",
    "FRAME_LASER",
    "FRAME_MAP",
    "FRAME_ODOM",
    "ImuSample",
    "LaserScan2D",
    "OdometrySample",
    "Pose2D",
    "Twist2D",
]
