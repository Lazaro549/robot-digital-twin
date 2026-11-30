"""Simulated 2D LiDAR: exact ray casting against bounds, rects (slab test) and circles.

A full sweep covers ``[-pi, pi)`` starting at the robot heading, matching the
convention used by ``sensor_msgs/LaserScan`` for a 360 deg scanner, so ray index
``k`` maps to heading ``theta - pi + k * 2*pi/n``.
"""

from __future__ import annotations

import math

from app.contracts.messages import FRAME_LASER, LaserScan2D
from app.simulation.world import Circle, Rect, World

TWO_PI = 2.0 * math.pi


def _ray_rect(ox: float, oy: float, dx: float, dy: float, r: Rect) -> float | None:
    tmin, tmax = -math.inf, math.inf
    for o, d, lo, hi in ((ox, dx, r.x, r.x + r.w), (oy, dy, r.y, r.y + r.h)):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
        else:
            t1, t2 = (lo - o) / d, (hi - o) / d
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    if tmax < max(tmin, 0.0):
        return None
    return max(tmin, 0.0)


def _ray_circle(ox: float, oy: float, dx: float, dy: float, c: Circle) -> float | None:
    fx, fy = ox - c.x, oy - c.y
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - c.r * c.r)
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t >= 0 else (0.0 if -b + math.sqrt(disc) >= 0 else None)


def _ray_bounds(ox: float, oy: float, dx: float, dy: float, w: World) -> float:
    ts: list[float] = []
    if dx > 1e-12:
        ts.append((w.width - ox) / dx)
    elif dx < -1e-12:
        ts.append(-ox / dx)
    if dy > 1e-12:
        ts.append((w.height - oy) / dy)
    elif dy < -1e-12:
        ts.append(-oy / dy)
    return min(ts) if ts else math.inf


def cast_scan(
    world: World,
    x: float,
    y: float,
    theta: float,
    n_rays: int = 72,
    max_range: float = 6.0,
    fov: float = TWO_PI,
) -> list[float]:
    """Distances [m] per ray, headings ``theta - fov/2 + k*step`` (full circle: [-pi, pi))."""
    if n_rays <= 0:
        return []
    if fov >= TWO_PI - 1e-9:
        step, start = TWO_PI / n_rays, -math.pi
    else:
        step, start = fov / max(n_rays - 1, 1), -fov / 2
    out: list[float] = []
    for k in range(n_rays):
        a = theta + start + k * step
        dx, dy = math.cos(a), math.sin(a)
        best = _ray_bounds(x, y, dx, dy, world)
        for r in world.rects:
            t = _ray_rect(x, y, dx, dy, r)
            if t is not None and t < best:
                best = t
        for c in world.circles:
            t = _ray_circle(x, y, dx, dy, c)
            if t is not None and t < best:
                best = t
        out.append(min(best, max_range))
    return out


def scan(
    world: World,
    x: float,
    y: float,
    theta: float,
    stamp_sim: float,
    n_rays: int = 72,
    max_range: float = 6.0,
    fov: float = TWO_PI,
) -> LaserScan2D:
    """Capture a contract-valued sweep (same geometry as :func:`cast_scan`)."""
    n_rays = max(n_rays, 1)
    step = TWO_PI / n_rays if fov >= TWO_PI - 1e-9 else fov / max(n_rays - 1, 1)
    angle_min = theta - math.pi if fov >= TWO_PI - 1e-9 else theta - fov / 2
    return LaserScan2D(
        stamp_sim=stamp_sim,
        frame_id=FRAME_LASER,
        angle_min=angle_min,
        angle_max=angle_min + step * n_rays,
        angle_increment=step,
        range_min=0.0,
        range_max=max_range,
        ranges=cast_scan(world, x, y, theta, n_rays, max_range, fov),
    )
