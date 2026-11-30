"""Simulated 2D LiDAR: exact ray casting against bounds, rects (slab test) and circles."""
from __future__ import annotations

import math

from app.simulation.world import World


def _ray_rect(ox, oy, dx, dy, r) -> float | None:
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


def _ray_circle(ox, oy, dx, dy, c) -> float | None:
    fx, fy = ox - c.x, oy - c.y
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - c.r * c.r)
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t >= 0 else (0.0 if -b + math.sqrt(disc) >= 0 else None)


def _ray_bounds(ox, oy, dx, dy, w: World) -> float:
    ts = []
    if dx > 1e-12: ts.append((w.width - ox) / dx)
    elif dx < -1e-12: ts.append(-ox / dx)
    if dy > 1e-12: ts.append((w.height - oy) / dy)
    elif dy < -1e-12: ts.append(-oy / dy)
    return min(ts) if ts else math.inf


def cast_scan(world: World, x: float, y: float, theta: float, n_rays: int = 72,
              max_range: float = 6.0, fov: float = 2 * math.pi) -> list[float]:
    """Distances [m] per ray, angles theta + k*step (k=0..n-1); max_range when nothing is hit."""
    step = fov / n_rays if fov >= 2 * math.pi - 1e-9 else fov / max(n_rays - 1, 1)
    start = 0.0 if fov >= 2 * math.pi - 1e-9 else -fov / 2
    out = []
    for k in range(n_rays):
        a = theta + start + k * step
        dx, dy = math.cos(a), math.sin(a)
        best = _ray_bounds(x, y, dx, dy, world)
        for r in world.rects:
            t = _ray_rect(x, y, dx, dy, r)
            if t is not None and t < best: best = t
        for c in world.circles:
            t = _ray_circle(x, y, dx, dy, c)
            if t is not None and t < best: best = t
        out.append(min(best, max_range))
    return out
