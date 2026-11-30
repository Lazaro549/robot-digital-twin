from __future__ import annotations

import asyncio
from typing import Any

from fastapi import APIRouter, Query, Request, WebSocket, WebSocketDisconnect

router = APIRouter(prefix="/api/telemetry", tags=["telemetry"])
ws_router = APIRouter()  # kept at /ws/telemetry (documented in the README and the frontend)


@router.get("/history", summary="Telemetry history")
async def history(req: Request, limit: int = Query(100, ge=1, le=2000)) -> list[dict[str, Any]]:
    """Last ``limit`` telemetry frames (bounded buffer, drop-oldest)."""
    return list(req.app.state.telemetry.history)[-limit:]


@ws_router.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket) -> None:
    """Streaming telemetry: one snapshot immediately, then frames at TELEMETRY_HZ.

    Slow clients drop their *oldest* frames instead of stalling the simulation, and
    the subscription is released on disconnect (reconnecting is always safe).
    """
    await ws.accept()
    hub = ws.app.state.telemetry
    q = hub.subscribe()
    recv = asyncio.create_task(ws.receive_text())  # completes on client disconnect
    try:
        await ws.send_json(ws.app.state.engine.snapshot().model_dump(mode="json"))
        while True:
            get = asyncio.create_task(q.get())
            done, _ = await asyncio.wait({get, recv}, return_when=asyncio.FIRST_COMPLETED)
            if recv in done:
                get.cancel()
                break
            await ws.send_json(get.result())
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        recv.cancel()
        hub.unsubscribe(q)
