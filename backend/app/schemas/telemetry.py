from __future__ import annotations

from pydantic import BaseModel


class RobotStateModel(BaseModel):
    x: float; y: float; theta: float; v: float; omega: float
    v_left: float; v_right: float; battery: float; time: float; status: str


class LidarModel(BaseModel):
    angle_min: float; angle_increment: float; max_range: float; ranges: list[float]


class ImuModel(BaseModel):
    yaw: float; angular_velocity: float


class OdometryModel(BaseModel):
    x: float; y: float; theta: float; v: float; omega: float


class NavigationModel(BaseModel):
    state: str
    goal: tuple[float, float] | None
    path: list[tuple[float, float]]
    waypoint_index: int
    reason: str


class EventModel(BaseModel):
    time: float; kind: str; message: str


class TelemetryMessage(BaseModel):
    type: str = "telemetry"
    timestamp: float            # wall-clock epoch seconds
    sim_time: float
    simulation: str             # running | paused
    sim_rate_hz: float          # backend-measured steps/s
    scenario: str
    simulated: bool = True      # always true: no hardware involved
    robot: RobotStateModel
    lidar: LidarModel
    imu: ImuModel
    odometry: OdometryModel
    navigation: NavigationModel
    events: list[EventModel]    # new events since the last message
