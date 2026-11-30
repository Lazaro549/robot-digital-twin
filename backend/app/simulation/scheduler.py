"""Real-time loop: fixed-dt stepping with speed multiplier; telemetry at configurable rate.

The loop re-reads ``engine.cfg`` on every tick so runtime changes (e.g. the
``/api/simulation/speed`` endpoint) take effect on the next iteration without a
restart, and never caches the settings object.
"""

from __future__ import annotations

import asyncio
import logging
import time

from app.simulation.engine import SimulationEngine
from app.telemetry.manager import TelemetryManager

log = logging.getLogger("sim")

MAX_ACCUMULATOR = 0.25  # cap to avoid spiral of death


async def run_loop(engine: SimulationEngine, telemetry: TelemetryManager) -> None:
    acc, last = 0.0, time.monotonic()
    next_pub, win_t, win_n = last, last, 0
    while True:
        await asyncio.sleep(0.005)
        now = time.monotonic()
        cfg = engine.cfg  # fresh every tick: settings are immutable but replaceable
        if engine.running:
            acc = min(acc + (now - last) * cfg.speed, MAX_ACCUMULATOR)
            while acc >= cfg.dt:
                try:
                    engine.step(cfg.dt)
                except Exception:  # keep the loop alive; report and pause
                    log.exception("simulation step failed")
                    engine.running = False
                    break
                acc -= cfg.dt
                win_n += 1
        else:
            acc = 0.0
        last = now
        if now - win_t >= 1.0:
            engine.sim_rate_hz, win_t, win_n = win_n / (now - win_t), now, 0
        if now >= next_pub:
            telemetry.publish(engine.snapshot().model_dump(mode="json"))
            next_pub = now + 1.0 / cfg.telemetry_hz
