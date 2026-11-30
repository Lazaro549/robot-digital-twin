"""Fan-out hub: bounded per-client queues (drop-oldest) + bounded history. Never blocks the sim."""

from __future__ import annotations

import asyncio
from collections import deque
from typing import Any


class TelemetryManager:
    def __init__(self, history_size: int = 600, queue_size: int = 8):
        self.history: deque[dict[str, Any]] = deque(maxlen=history_size)
        self.clients: set[asyncio.Queue[dict[str, Any]]] = set()
        self.queue_size = queue_size

    def subscribe(self) -> asyncio.Queue[dict[str, Any]]:
        q: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=self.queue_size)
        self.clients.add(q)
        return q

    def unsubscribe(self, q: asyncio.Queue[dict[str, Any]]) -> None:
        self.clients.discard(q)

    def publish(self, msg: dict[str, Any]) -> None:
        self.history.append(msg)
        for q in self.clients:
            if q.full():
                q.get_nowait()  # drop oldest for slow clients
            q.put_nowait(msg)
