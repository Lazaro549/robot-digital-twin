from __future__ import annotations

from fastapi import APIRouter, Request

from app.schemas.simulation import CommandRequest

router = APIRouter(prefix="/api/robot")


@router.get("/state")
def state(req: Request) -> dict:
    return req.app.state.engine.snapshot().model_dump(mode="json")["robot"]


@router.post("/command")
def command(req: Request, body: CommandRequest) -> dict:
    req.app.state.engine.set_command(body.linear, body.angular)
    return {"linear": body.linear, "angular": body.angular}
