"""2D world: bounds + axis-aligned rectangles + circles, loadable from JSON."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import numpy.typing as npt

SCENARIO_DIR = Path(__file__).parent / "scenarios"


@dataclass(frozen=True)
class Rect:
    x: float
    y: float
    w: float
    h: float  # min corner + size


@dataclass(frozen=True)
class Circle:
    x: float
    y: float
    r: float


@dataclass
class World:
    name: str
    width: float
    height: float
    start: tuple[float, float, float]
    rects: list[Rect] = field(default_factory=list)
    circles: list[Circle] = field(default_factory=list)
    _grid_cache: dict[tuple[float, float], npt.NDArray[np.bool_]] = field(
        default_factory=dict, repr=False
    )

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> World:
        return cls(
            d["name"],
            float(d["width"]),
            float(d["height"]),
            tuple(d["start"]),
            [Rect(**r) for r in d.get("rects", [])],
            [Circle(**c) for c in d.get("circles", [])],
        )

    @classmethod
    def load(cls, name: str) -> World:
        path = SCENARIO_DIR / f"{name}.json"
        if path.parent != SCENARIO_DIR or not path.is_file():
            raise KeyError(name)
        return cls.from_dict(json.loads(path.read_text()))

    @staticmethod
    def scenarios() -> list[str]:
        return sorted(p.stem for p in SCENARIO_DIR.glob("*.json"))

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "width": self.width,
            "height": self.height,
            "start": list(self.start),
            "rects": [vars(r) for r in self.rects],
            "circles": [vars(c) for c in self.circles],
        }

    def collides(self, px: float, py: float, radius: float) -> bool:
        """True if a disc at (px, py) touches an obstacle or leaves the bounds."""
        if (
            px - radius < 0
            or py - radius < 0
            or px + radius > self.width
            or py + radius > self.height
        ):
            return True
        for r in self.rects:
            dx = max(r.x - px, 0.0, px - (r.x + r.w))
            dy = max(r.y - py, 0.0, py - (r.y + r.h))
            if dx * dx + dy * dy < radius * radius:
                return True
        return any(math.hypot(px - c.x, py - c.y) < c.r + radius for c in self.circles)

    def occupancy_grid(self, resolution: float, inflation: float) -> npt.NDArray[np.bool_]:
        """Boolean grid [rows(y), cols(x)]; True = blocked for a robot of `inflation` radius."""
        key = (resolution, inflation)
        if key not in self._grid_cache:
            rows, cols = math.ceil(self.height / resolution), math.ceil(self.width / resolution)
            g = np.zeros((rows, cols), dtype=bool)
            for i in range(rows):
                for j in range(cols):
                    g[i, j] = self.collides(
                        (j + 0.5) * resolution, (i + 0.5) * resolution, inflation
                    )
            self._grid_cache[key] = g
        return self._grid_cache[key]
