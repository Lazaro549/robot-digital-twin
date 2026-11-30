from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request

from app.schemas.simulation import GoalRequest, ResetRequest
from app.simulation.world import World

router = APIRouter(prefix="/api")


@router.get("/health")
def health() -> dict:
    return {"status": "ok", "simulated": True}


@router.get("/simulation/status")
def status(req: Request) -> dict:
    e = req.app.state.engine
    return {"running": e.running, "sim_time": e.state.time, "scenario": e.world.name,
            "scenarios": World.scenarios(), "speed": e.cfg.speed, "sim_rate_hz": e.sim_rate_hz}


@router.get("/simulation/world")
def world(req: Request) -> dict:
    return req.app.state.engine.world.to_dict()


@router.post("/simulation/start")
def start(req: Request) -> dict:
    req.app.state.engine.running = True
    return {"running": True}


@router.post("/simulation/pause")
def pause(req: Request) -> dict:
    req.app.state.engine.running = False
    return {"running": False}


@router.post("/simulation/reset")
def reset(req: Request, body: ResetRequest | None = None) -> dict:
    try:
        req.app.state.engine.reset(body.scenario if body else None)
    except KeyError:
        raise HTTPException(404, f"unknown scenario: {body.scenario if body else None}") from None
    return {"running": False, "scenario": req.app.state.engine.world.name}


@router.post("/navigation/goal")
def goal(req: Request, body: GoalRequest) -> dict:
    try:
        req.app.state.engine.set_goal(body.x, body.y)
    except ValueError as exc:
        raise HTTPException(422, str(exc)) from None
    return {"state": "active", "waypoints": len(req.app.state.engine.nav.path)}


@router.post("/navigation/cancel")
def cancel(req: Request) -> dict:
    req.app.state.engine.cancel_goal()
    return {"state": req.app.state.engine.nav.state.value}
