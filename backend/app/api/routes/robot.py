from __future__ import annotations

from typing import cast

from fastapi import APIRouter, Request

from app.schemas.simulation import CommandRequest, CommandResponse
from app.schemas.telemetry import NavigationModel, RobotStateModel
from app.simulation.engine import SimulationEngine

router = APIRouter(prefix="/api/robot", tags=["robot"])


@router.get("/state", response_model=RobotStateModel, summary="Ground-truth robot state")
async def state(req: Request) -> RobotStateModel:
    """Pure read: does **not** drain the telemetry event buffer (streaming clients keep theirs)."""
    engine = cast(SimulationEngine, req.app.state.engine)
    msg = engine.snapshot(include_events=False)
    return msg.robot


@router.post("/command", response_model=CommandResponse, summary="Send velocity command")
async def command(req: Request, body: CommandRequest) -> CommandResponse:
    """Manual differential-drive command (m/s, rad/s), clamped to the robot limits.

    Overrides and cancels an active navigation goal.
    """
    engine = req.app.state.engine
    engine.set_command(body.linear, body.angular)
    return CommandResponse(linear=body.linear, angular=body.angular)


@router.get("/navigation", response_model=NavigationModel, summary="Navigation state")
async def navigation(req: Request) -> NavigationModel:
    """Current mission state, path, active waypoint and replan counter."""
    nav = req.app.state.engine.nav
    return NavigationModel(
        state=nav.state.value,
        goal=nav.goal,
        path=nav.path,
        waypoint_index=nav.idx,
        reason=nav.reason,
        replans=req.app.state.engine.replans,
    )
