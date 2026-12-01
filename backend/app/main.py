from __future__ import annotations

import asyncio
import logging
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager

from fastapi import FastAPI, HTTPException, Request
from fastapi.exceptions import RequestValidationError
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse, Response

from app.api.routes import robot, simulation, telemetry
from app.core.config import Settings
from app.simulation.engine import SimulationEngine
from app.simulation.scheduler import run_loop
from app.telemetry.manager import TelemetryManager


def create_app(settings: Settings | None = None, run_scheduler: bool = True) -> FastAPI:
    cfg = settings or Settings.from_env()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")

    @asynccontextmanager
    async def lifespan(app: FastAPI) -> AsyncIterator[None]:
        task = (
            asyncio.create_task(run_loop(app.state.engine, app.state.telemetry))
            if run_scheduler
            else None
        )
        yield
        if task:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass

    app = FastAPI(
        title="robot-digital-twin",
        version="0.2.0",
        description=(
            "Real-time simulation and monitoring API for a differential-drive AMR.\n\n"
            "**Everything is simulated: there is no hardware, ROS 2 or Gazebo behind this "
            "service.**\n\n"
            "Telemetry streams over `ws://<host>/ws/telemetry`; the simulation keeps running "
            "with no client connected."
        ),
        docs_url="/docs",
        redoc_url="/redoc",
        openapi_url="/openapi.json",
        lifespan=lifespan,
    )
    app.state.engine, app.state.telemetry = (
        SimulationEngine(cfg),
        TelemetryManager(cfg.history_size),
    )
    app.add_middleware(
        CORSMiddleware,
        allow_origins=list(cfg.cors_origins),
        allow_methods=["*"],
        allow_headers=["*"],
    )
    for r in (simulation.router, robot.router, telemetry.router, telemetry.ws_router):
        app.include_router(r)

    @app.get("/", tags=["system"], summary="API information")
    async def root() -> dict[str, str]:
        """Small discovery endpoint; interactive API docs are available at /docs."""
        return {
            "name": "Robot Digital Twin API",
            "status": "online",
            "docs": "/docs",
            "redoc": "/redoc",
            "openapi": "/openapi.json",
            "health": "/api/health",
        }

    @app.get("/favicon.ico", include_in_schema=False)
    async def favicon() -> Response:
        """Avoid a noisy 404 when a browser requests the conventional API favicon."""
        return Response(status_code=204)

    @app.exception_handler(HTTPException)
    async def _http(_: Request, exc: HTTPException) -> JSONResponse:
        return JSONResponse(
            {"error": {"code": exc.status_code, "message": exc.detail}}, exc.status_code
        )

    @app.exception_handler(RequestValidationError)
    async def _val(_: Request, exc: RequestValidationError) -> JSONResponse:
        return JSONResponse(
            {
                "error": {
                    "code": 422,
                    "message": "invalid request",
                    "details": [{"loc": e["loc"], "msg": e["msg"]} for e in exc.errors()],
                }
            },
            422,
        )

    return app


app = create_app()
