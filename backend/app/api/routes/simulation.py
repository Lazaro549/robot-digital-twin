from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request

from app.schemas.simulation import (
    CancelResponse,
    ObstacleRequest,
    GoalRequest,
    GoalResponse,
    HealthResponse,
    ResetRequest,
    ResetResponse,
    RunningResponse,
    SpeedRequest,
    SpeedResponse,
    StatusResponse,
    WorldResponse,
)
from app.simulation.world import World

router = APIRouter(prefix="/api", tags=["simulation"])


@router.get("/health", response_model=HealthResponse, summary="Liveness probe")
async def health() -> HealthResponse:
    """Always answers; ``simulated`` is always true (this platform drives no hardware)."""
    return HealthResponse()


@router.get("/simulation/status", response_model=StatusResponse, summary="Simulation status")
async def status(req: Request) -> StatusResponse:
    """Current run state, available scenarios, speed multiplier and measured rate."""
    e = req.app.state.engine
    return StatusResponse(
        running=e.running,
        sim_time=e.state.time,
        scenario=e.world.name,
        scenarios=World.scenarios(),
        speed=e.cfg.speed,
        sim_rate_hz=e.sim_rate_hz,
    )


@router.get("/simulation/world", response_model=WorldResponse, summary="World geometry")
async def world(req: Request) -> WorldResponse:
    """Obstacles, bounds and spawn pose of the loaded scenario (metres)."""
    return WorldResponse(**req.app.state.engine.world.to_dict())


@router.post("/simulation/start", response_model=RunningResponse, summary="Resume simulation")
async def start(req: Request) -> RunningResponse:
    """Start (or resume) the fixed-dt simulation loop."""
    req.app.state.engine.running = True
    return RunningResponse(running=True)


@router.post("/simulation/pause", response_model=RunningResponse, summary="Pause simulation")
async def pause(req: Request) -> RunningResponse:
    """Freeze the simulation; accumulated wall time is discarded, sim_time is kept."""
    req.app.state.engine.running = False
    return RunningResponse(running=False)


@router.post("/simulation/reset", response_model=ResetResponse, summary="Reset simulation")
async def reset(req: Request, body: ResetRequest | None = None) -> ResetResponse:
    """Reset pose, sensors, battery, navigation and optionally switch scenario.

    Returns 404 when the requested scenario does not exist.
    """
    engine = req.app.state.engine
    name = body.scenario if body else None
    try:
        engine.reset(name)
    except KeyError:
        raise HTTPException(404, f"unknown scenario: {name}") from None
    return ResetResponse(running=False, scenario=engine.world.name)


@router.post("/simulation/speed", response_model=SpeedResponse, summary="Set speed multiplier")
async def speed(req: Request, body: SpeedRequest) -> SpeedResponse:
    """Change the speed multiplier at runtime (0.1x .. 10x); applied on the next tick."""
    engine = req.app.state.engine
    engine.set_speed(body.speed)
    return SpeedResponse(speed=engine.cfg.speed)


@router.post("/navigation/goal", response_model=GoalResponse, summary="Send navigation goal")
async def goal(req: Request, body: GoalRequest) -> GoalResponse:
    """Plan with A* from the current pose and start following the path.

    Returns 422 when the goal is outside the world or unreachable (blocked).
    """
    engine = req.app.state.engine
    try:
        engine.set_goal(body.x, body.y)
    except ValueError as exc:
        raise HTTPException(422, str(exc)) from None
    return GoalResponse(state=engine.nav.state.value, waypoints=len(engine.nav.path))


@router.post("/navigation/cancel", response_model=CancelResponse, summary="Cancel goal")
async def cancel(req: Request) -> CancelResponse:
    """Abort the active mission; the robot keeps its last command."""
    engine = req.app.state.engine
    engine.cancel_goal()
    return CancelResponse(state=engine.nav.state.value)


@router.post("/simulation/obstacles", summary="Add a dynamic obstacle")
async def add_obstacle(req: Request, body: ObstacleRequest) -> dict[str, str]:
    """Add an obstacle during runtime; invalidates the map and replans an active mission."""
    try:
        req.app.state.engine.add_obstacle(body.kind, body.values)
    except (TypeError, ValueError) as exc:
        raise HTTPException(422, str(exc)) from None
    return {"status": "added", "kind": body.kind}
