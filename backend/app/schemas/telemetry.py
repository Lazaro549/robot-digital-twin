from __future__ import annotations

from pydantic import BaseModel, Field


class RobotStateModel(BaseModel):
    x: float = Field(description="ground-truth x [m]")
    y: float = Field(description="ground-truth y [m]")
    theta: float = Field(description="heading [rad, CCW from +x]")
    v: float = Field(description="longitudinal speed [m/s]")
    omega: float = Field(description="yaw rate [rad/s]")
    v_left: float = Field(description="left wheel ground speed [m/s]")
    v_right: float = Field(description="right wheel ground speed [m/s]")
    battery: float = Field(description="battery [%]")
    time: float = Field(description="simulation time [s]")
    status: str = Field(description="idle | moving | navigating | collision | depleted")


class LidarModel(BaseModel):
    frame_id: str = "laser"
    stamp_sim: float = Field(description="simulation time when the sweep was captured [s]")
    angle_min: float = Field(description="heading of ray 0 [rad, world frame]")
    angle_max: float = Field(description="heading after the last ray [rad, world frame]")
    angle_increment: float
    range_min: float = 0.0
    range_max: float
    ranges: list[float] = Field(description="distance per ray from the robot centre [m]")


class ImuModel(BaseModel):
    stamp_sim: float
    frame_id: str = "imu"
    yaw: float
    angular_velocity: float


class OdometryModel(BaseModel):
    stamp_sim: float
    frame_id: str = "odom"
    child_frame_id: str = "base_link"
    x: float
    y: float
    theta: float
    v: float
    omega: float


class NavigationModel(BaseModel):
    state: str = Field(description="idle | active | reached | failed | cancelled")
    goal: tuple[float, float] | None
    path: list[tuple[float, float]]
    waypoint_index: int
    reason: str
    replans: int = Field(default=0, description="automatic replans used for the current goal")


class EventModel(BaseModel):
    time: float
    kind: str
    message: str


class TelemetryMessage(BaseModel):
    type: str = "telemetry"
    timestamp: float  # wall-clock epoch seconds
    sim_time: float
    simulation: str  # running | paused
    sim_rate_hz: float  # backend-measured steps/s
    scenario: str
    simulated: bool = True  # always true: no hardware involved
    robot: RobotStateModel
    lidar: LidarModel
    imu: ImuModel
    odometry: OdometryModel
    navigation: NavigationModel
    events: list[EventModel]  # new events since the last message
