"""Differential-drive kinematics (simulated; not a rigid-body dynamics model).

    v = (vr + vl)/2        omega = (vr - vl)/L
    x' = v cos(th)         y' = v sin(th)        th' = omega

Integration uses the midpoint heading (th + omega*dt/2), exact for constant (v, omega)
over a step. Wheel velocities are linear ground speeds [m/s]. Acceleration and
braking are separate rates (``max_accel`` vs ``max_decel``): real platforms brake
at least as hard as they accelerate, and the safety layer in the engine relies on
``max_decel`` to guarantee it can still stop. Wheel slip, inertia and motor
dynamics are NOT modelled.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RobotParams:
    wheel_base: float = 0.4
    radius: float = 0.2  # collision circle
    max_v: float = 1.0
    max_omega: float = 2.0
    max_accel: float = 1.0
    max_decel: float = 2.0
    max_alpha: float = 3.0
    battery_idle: float = 0.02  # %/s
    battery_v: float = 0.15  # %/(m/s)/s
    battery_w: float = 0.05  # %/(rad/s)/s


@dataclass
class RobotState:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    v: float = 0.0
    omega: float = 0.0
    v_left: float = 0.0
    v_right: float = 0.0
    battery: float = 100.0
    time: float = 0.0


def wheel_speeds(v: float, omega: float, base: float) -> tuple[float, float]:
    return v - omega * base / 2, v + omega * base / 2


def body_speeds(vl: float, vr: float, base: float) -> tuple[float, float]:
    return (vr + vl) / 2, (vr - vl) / base


def _slew(cur: float, target: float, rate: float, dt: float) -> float:
    d = rate * dt
    return cur + max(-d, min(d, target - cur))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def apply_command(s: RobotState, p: RobotParams, cmd_v: float, cmd_w: float, dt: float) -> None:
    """Clamp command to limits, slew toward it, update wheel speeds (in place).

    Longitudinal commands accelerate at ``max_accel`` and brake at ``max_decel``;
    yaw is slewed at ``max_alpha`` in both directions.
    """
    cmd_v = max(-p.max_v, min(p.max_v, cmd_v))
    cmd_w = max(-p.max_omega, min(p.max_omega, cmd_w))
    rate_v = p.max_decel if cmd_v < s.v else p.max_accel
    s.v = _slew(s.v, cmd_v, rate_v, dt)
    s.omega = _slew(s.omega, cmd_w, p.max_alpha, dt)
    s.v_left, s.v_right = wheel_speeds(s.v, s.omega, p.wheel_base)


def integrate_pose(
    x: float, y: float, th: float, v: float, w: float, dt: float
) -> tuple[float, float, float]:
    mid = th + w * dt / 2
    return x + v * math.cos(mid) * dt, y + v * math.sin(mid) * dt, wrap_angle(th + w * dt)


def battery_drain(p: RobotParams, v: float, w: float, dt: float) -> float:
    return (p.battery_idle + p.battery_v * abs(v) + p.battery_w * abs(w)) * dt
