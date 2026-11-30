"""A* on an inflated occupancy grid (8-connected, no corner cutting)."""

from __future__ import annotations

import heapq
import math

import numpy as np
import numpy.typing as npt


def astar(
    grid: npt.NDArray[np.bool_],
    res: float,
    start: tuple[float, float],
    goal: tuple[float, float],
) -> list[tuple[float, float]] | None:
    rows, cols = grid.shape

    def cell(p: tuple[float, float]) -> tuple[int, int]:
        return (int(p[1] // res), int(p[0] // res))

    s, g = cell(start), cell(goal)
    if not (0 <= g[0] < rows and 0 <= g[1] < cols and 0 <= s[0] < rows and 0 <= s[1] < cols):
        return None
    if grid[g]:
        return None

    def blocked(i: int, j: int) -> bool:
        return not (0 <= i < rows and 0 <= j < cols) or (bool(grid[i, j]) and (i, j) != s)

    def h(c: tuple[int, int]) -> float:
        return math.hypot(c[0] - g[0], c[1] - g[1])
    open_, best, came = [(h(s), 0.0, s)], {s: 0.0}, {}
    while open_:
        _, cost, cur = heapq.heappop(open_)
        if cur == g:
            break
        if cost > best.get(cur, math.inf):
            continue
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if (di, dj) == (0, 0):
                    continue
                n = (cur[0] + di, cur[1] + dj)
                if blocked(*n) or (
                    di and dj and (blocked(cur[0] + di, cur[1]) or blocked(cur[0], cur[1] + dj))
                ):
                    continue
                c = cost + math.hypot(di, dj)
                if c < best.get(n, math.inf):
                    best[n], came[n] = c, cur
                    heapq.heappush(open_, (c + h(n), c, n))
    if g not in best:
        return None
    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    cells.reverse()
    pts = [((j + 0.5) * res, (i + 0.5) * res) for i, j in cells]
    pts[-1] = goal
    # drop collinear intermediate points
    out = [pts[0]]
    for k in range(1, len(pts) - 1):
        p0, p1, p2 = out[-1], pts[k], pts[k + 1]
        if abs((p1[0] - p0[0]) * (p2[1] - p1[1]) - (p1[1] - p0[1]) * (p2[0] - p1[0])) > 1e-9:
            out.append(p1)
    out.append(pts[-1])
    return out[1:] if len(out) > 1 else out
