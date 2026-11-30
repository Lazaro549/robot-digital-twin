from __future__ import annotations

from pydantic import BaseModel, ConfigDict, Field

# --- requests ---------------------------------------------------------


class CommandRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    linear: float = Field(allow_inf_nan=False, description="m/s (clamped to limits)")
    angular: float = Field(allow_inf_nan=False, description="rad/s (clamped to limits)")


class GoalRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    x: float = Field(allow_inf_nan=False, description="goal x [m]")
    y: float = Field(allow_inf_nan=False, description="goal y [m]")


class ResetRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    scenario: str | None = Field(None, description="scenario name; defaults to the current one")


class SpeedRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    speed: float = Field(
        ge=0.1, le=10.0, allow_inf_nan=False, description="simulation speed multiplier (0.1 .. 10)"
    )


# --- responses --------------------------------------------------------


class ErrorBody(BaseModel):
    code: int
    message: str
    details: list[dict] = Field(default_factory=list)


class ErrorResponse(BaseModel):
    """Uniform error envelope returned by every failing endpoint."""

    error: ErrorBody


class HealthResponse(BaseModel):
    status: str = "ok"
    simulated: bool = True


class RunningResponse(BaseModel):
    running: bool


class StatusResponse(BaseModel):
    running: bool
    sim_time: float = Field(description="simulation time [s]")
    scenario: str
    scenarios: list[str]
    speed: float = Field(description="speed multiplier")
    sim_rate_hz: float = Field(description="measured simulation steps per wall-clock second")


class WorldResponse(BaseModel):
    name: str
    width: float
    height: float
    start: tuple[float, float, float]
    rects: list[dict]
    circles: list[dict]


class ResetResponse(BaseModel):
    running: bool
    scenario: str


class SpeedResponse(BaseModel):
    speed: float


class CommandResponse(BaseModel):
    linear: float
    angular: float


class GoalResponse(BaseModel):
    state: str
    waypoints: int


class CancelResponse(BaseModel):
    state: str


class ObstacleRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    kind: str = Field(description="rect or circle")
    values: dict[str, float] = Field(description="rect: x,y,w,h; circle: x,y,r")
