"""Domain-level message contracts (SI units, explicit frames, simulation time).

Frames follow the ROS 2 REP-105 convention so a future ``rclpy`` bridge is a
mechanical translation and never a redesign::

    map -> odom -> base_link -> laser
                          `-> imu

``stamp_sim`` is simulation time (seconds since the last reset), **not** wall
clock: ROS 2 consumers publish on ``/clock``-derived time, and only sim time is
deterministic across runs.
"""

from __future__ import annotations

from dataclasses import dataclass

FRAME_MAP = "map"
FRAME_ODOM = "odom"
FRAME_BASE_LINK = "base_link"
FRAME_LASER = "laser"
FRAME_IMU = "imu"


@dataclass(frozen=True)
class Pose2D:
    """2D pose. ``x``/``y`` in metres, ``theta`` in radians in [-pi, pi]."""

    x: float
    y: float
    theta: float
    frame_id: str = FRAME_ODOM


@dataclass(frozen=True)
class Twist2D:
    """Body twist. ``linear`` in m/s (forward positive), ``angular`` in rad/s (CCW positive)."""

    linear: float
    angular: float


@dataclass(frozen=True)
class LaserScan2D:
    """Single 360 deg planar sweep.

    Ray ``k`` points at absolute world heading ``angle_min + k * angle_increment``
    (i.e. the scan already carries the robot heading it was captured with), and
    ``ranges[k]`` is the distance from the *robot centre* to the first hit.
    Values outside ``[range_min, range_max]`` are clamped to ``range_max``.
    """

    stamp_sim: float
    frame_id: str
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: list[float]


@dataclass(frozen=True)
class ImuSample:
    """IMU sample in the ``imu`` frame: yaw and yaw-rate plus sensor noise."""

    stamp_sim: float
    frame_id: str
    yaw: float
    angular_velocity: float


@dataclass(frozen=True)
class OdometrySample:
    """Dead-reckoned odometry: ``pose`` in the ``odom`` frame, ``twist`` in ``base_link``."""

    stamp_sim: float
    frame_id: str
    child_frame_id: str
    pose: Pose2D
    twist: Twist2D
