from __future__ import annotations

from pydantic import BaseModel, ConfigDict, Field


class CommandRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    linear: float = Field(allow_inf_nan=False, description="m/s (clamped to limits)")
    angular: float = Field(allow_inf_nan=False, description="rad/s (clamped to limits)")


class GoalRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    x: float = Field(allow_inf_nan=False)
    y: float = Field(allow_inf_nan=False)


class ResetRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    scenario: str | None = None
