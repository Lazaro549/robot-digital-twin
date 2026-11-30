import math

import numpy as np
import pytest

from app.core.config import Settings
from app.navigation.path_executor import NavState
from app.navigation.planner import astar
from app.robot.differential_drive import (
    RobotParams,
    RobotState,
    apply_command,
    battery_drain,
    body_speeds,
    integrate_pose,
    wheel_speeds,
)
from app.sensors.imu import Imu
from app.sensors.lidar import cast_scan, scan
from app.sensors.odometry import Odometry
from app.simulation.engine import SAFETY_CLEARANCE, SimulationEngine
from app.simulation.world import Circle, Rect, World


def room(**kw):
    return World("t", 10, 8, (1, 1, 0), **kw)


def make_engine(scn="empty_room", **overrides):
    base = dict(scenario=scn, imu_noise=0.0, odom_bias=0.0, odom_noise=0.0)
    base.update(overrides)
    return SimulationEngine(Settings(**base))


# --- kinematics ---------------------------------------------------------


def test_kinematics_roundtrip():
    vl, vr = wheel_speeds(0.5, 1.0, 0.4)
    assert (vl, vr) == pytest.approx((0.3, 0.7))
    assert body_speeds(vl, vr, 0.4) == pytest.approx((0.5, 1.0))


def test_straight_and_arc_integration():
    x, y, th = 0.0, 0.0, 0.0
    for _ in range(100):
        x, y, th = integrate_pose(x, y, th, 1.0, 0.0, 0.01)
    assert (x, y, th) == pytest.approx((1.0, 0.0, 0.0))
    x, y, th = 0.0, 0.0, 0.0  # quarter circle radius 1: v=1, w=1 for pi/2 s
    n = 1000
    for _ in range(n):
        x, y, th = integrate_pose(x, y, th, 1.0, 1.0, (math.pi / 2) / n)
    assert (x, y, th) == pytest.approx((1.0, 1.0, math.pi / 2), abs=1e-6)


def test_velocity_and_acceleration_limits():
    p, s = RobotParams(), RobotState()
    apply_command(s, p, 100.0, 100.0, 0.1)
    assert s.v == pytest.approx(p.max_accel * 0.1) and s.omega == pytest.approx(p.max_alpha * 0.1)
    for _ in range(200):
        apply_command(s, p, 100.0, -100.0, 0.1)
    assert s.v == pytest.approx(p.max_v) and s.omega == pytest.approx(-p.max_omega)
    # braking is at least as fast as acceleration (the safety layer depends on it)
    assert p.max_decel > p.max_accel
    s.v = p.max_v
    apply_command(s, p, 0.0, 0.0, 0.1)
    assert s.v == pytest.approx(p.max_v - p.max_decel * 0.1)


def test_battery_monotonic_and_activity_dependent():
    p = RobotParams()
    assert battery_drain(p, 1, 0, 1) > battery_drain(p, 0, 0, 1) > 0


# --- world --------------------------------------------------------------


def test_collision_detection():
    w = room(rects=[Rect(5, 3, 1, 1)], circles=[Circle(2, 6, 0.5)])
    assert not w.collides(1, 1, 0.2)
    assert w.collides(4.9, 3.5, 0.2) and w.collides(2, 5.4, 0.2)
    assert w.collides(0.1, 4, 0.2) and w.collides(5, 7.9, 0.2)


# --- sensors ------------------------------------------------------------


def test_lidar_raycast():
    """Sweeps cover [-pi, pi): ray 0 points backwards (-x), ray 2 forwards (+x)."""
    w = room(rects=[Rect(5, 0, 1, 8)], circles=[Circle(1, 5, 0.5)])
    r = cast_scan(w, 1, 1, 0.0, n_rays=4, max_range=20)  # headings -180, -90, 0, +90 deg
    assert r[0] == pytest.approx(1.0)  # left bound (-x)
    assert r[1] == pytest.approx(1.0)  # bottom bound (-y)
    assert r[2] == pytest.approx(4.0)  # rect wall (+x)
    assert r[3] == pytest.approx(3.5)  # circle (+y)
    assert cast_scan(w, 1, 1, 0.0, 4, max_range=2.0)[2] == 2.0  # clipped to range


def test_lidar_contract_frames_and_angles():
    w = room(rects=[Rect(5, 0, 1, 8)])
    s = scan(w, 1, 1, 0.7, stamp_sim=1.5, n_rays=72, max_range=6.0)
    step = 2 * math.pi / 72
    assert s.frame_id == "laser" and s.stamp_sim == 1.5
    assert s.angle_min == pytest.approx(0.7 - math.pi)
    assert s.angle_max == pytest.approx(0.7 - math.pi + 72 * step)
    assert s.angle_increment == pytest.approx(step)
    assert (s.range_min, s.range_max) == (0.0, 6.0)
    assert len(s.ranges) == 72 and max(s.ranges) <= 6.0


def test_imu_deterministic_with_seed():
    s = RobotState(theta=0.3, omega=0.5)
    a = Imu(0.05, np.random.default_rng(1)).sample(s, 0.0)
    b = Imu(0.05, np.random.default_rng(1)).sample(s, 0.0)
    assert a.yaw == b.yaw and a.angular_velocity == b.angular_velocity
    assert a.yaw != 0.3  # noise was actually added


def test_imu_noise_does_not_depend_on_readers():
    """Regression: noise must be drawn on the simulation clock, never by telemetry."""

    def run(extra_reads: int):
        a, b = make_engine(imu_noise=0.01), make_engine(imu_noise=0.01)
        for _ in range(50):
            a.step()
            b.step()
        for _ in range(extra_reads):
            a.snapshot(include_events=False)
            a.snapshot()
        return a.imu.read(), b.imu.read()

    assert run(0)[0] == run(0)[1]
    assert run(7)[0] == run(7)[1]


def test_odometry_matches_truth_without_noise():
    o = Odometry(0.4)
    for i in range(100):
        o.update(0.4, 0.6, 0.01, i * 0.01)
    x, y, th = 0.0, 0.0, 0.0
    for _ in range(100):
        x, y, th = integrate_pose(x, y, th, 0.5, 0.5, 0.01)
    assert (o.x, o.y, o.theta) == pytest.approx((x, y, th)) and len(o.history) == 100


def test_odometry_drifts_from_ground_truth_with_wheel_error():
    clean = make_engine()
    biased = make_engine(odom_bias=0.02, odom_noise=0.001)
    clean.set_command(0.5, 0.2)
    biased.set_command(0.5, 0.2)
    for _ in range(int(20 / clean.cfg.dt)):
        clean.step()
        biased.step()
    assert clean.odom.read().pose.x == pytest.approx(clean.state.x, abs=1e-9)
    d = math.hypot(
        biased.odom.read().pose.x - biased.state.x, biased.odom.read().pose.y - biased.state.y
    )
    assert d > 0.05, "a wheel scale error must accumulate visible drift"


# --- navigation ---------------------------------------------------------


def test_astar_avoids_obstacles_and_reports_unreachable():
    w = room(rects=[Rect(4, 0, 0.5, 6)])
    g = w.occupancy_grid(0.2, 0.35)
    path = astar(g, 0.2, (1, 1), (8, 1))
    assert path and path[-1] == (8, 1)
    assert any(py > 6 for _, py in path)  # must go around the top
    wall = room(rects=[Rect(4, 0, 0.5, 8)])
    assert astar(wall.occupancy_grid(0.2, 0.35), 0.2, (1, 1), (8, 1)) is None


# --- engine ------------------------------------------------------------


def test_engine_collision_prevention():
    e = make_engine()
    e.world.rects.append(Rect(3, 0, 0.4, 8))
    e.world._grid_cache.clear()
    e.set_command(1.0, 0.0)
    for _ in range(600):
        e.step()
    assert not e.collided, "the safety layer must stop the robot before contact"
    assert e.state.v == pytest.approx(0.0, abs=1e-6)
    assert e.state.x + e.params.radius <= 3.0 + 1e-6
    assert e.state.x > 2.0


def test_safe_stop_keeps_the_guaranteed_clearance():
    """Speed regulation must park the robot exactly at SAFETY_CLEARANCE, never closer."""
    e = make_engine()
    e.world.rects.append(Rect(3, 0, 0.4, 8))
    e.world._grid_cache.clear()
    e.set_command(1.0, 0.0)
    for _ in range(600):
        e.step()
    gap = 3.0 - (e.state.x + e.params.radius)
    assert gap == pytest.approx(SAFETY_CLEARANCE, abs=0.01)
    assert not e.collided


def test_engine_battery_and_determinism():
    runs = []
    for _ in range(2):
        e = make_engine()
        e.set_command(0.5, 0.3)
        for _ in range(200):
            e.step()
        runs.append((e.state.x, e.state.y, e.state.battery, e.odom.read().pose.x))
    assert runs[0] == runs[1] and runs[0][2] < 100


def test_navigation_reaches_goal_around_obstacles():
    e = make_engine("obstacle_course")
    e.set_goal(11, 7)
    for _ in range(int(120 / e.cfg.dt)):
        e.step()
        if e.nav.state != NavState.ACTIVE:
            break
    assert e.nav.state == NavState.REACHED, (e.nav.state, e.nav.reason)
    assert math.hypot(e.state.x - 11, e.state.y - 7) < 0.2


def test_navigation_completes_in_every_scenario():
    goals = {
        "empty_room": (8.0, 4.0),
        "obstacle_course": (11.0, 7.0),
        "warehouse": (15.0, 9.0),
        "navigation_challenge": (11.0, 11.0),
    }
    for name, goal in goals.items():
        e = make_engine(name)
        e.set_goal(*goal)
        for _ in range(int(180 / e.cfg.dt)):
            e.step()
            if e.nav.state != NavState.ACTIVE:
                break
        assert e.nav.state == NavState.REACHED, (name, e.nav.state, e.nav.reason)
        assert math.hypot(e.state.x - goal[0], e.state.y - goal[1]) < 0.2, name
        assert not e.collided, name


def test_navigation_recovers_when_started_facing_away():
    e = make_engine("obstacle_course")
    e.state.theta = math.pi  # goal is behind the robot
    e.set_goal(11, 7)
    for _ in range(int(120 / e.cfg.dt)):
        e.step()
        if e.nav.state != NavState.ACTIVE:
            break
    assert e.nav.state == NavState.REACHED, (e.nav.state, e.nav.reason)


def test_blocked_path_triggers_replan_and_mission_still_completes():
    """A wall placed on the planned path: the safe stop blocks, A* replans, we arrive."""
    e = make_engine("empty_room")
    e.set_goal(8.0, 4.0)
    e.world.rects.append(Rect(4.0, 0.0, 0.4, 5.5))  # wall, but the top way stays open
    e.world._grid_cache.clear()
    for _ in range(int(90 / e.cfg.dt)):
        e.step()
        if e.nav.state == NavState.REACHED:
            break
    assert e.nav.state == NavState.REACHED, (e.nav.state, e.nav.reason)
    assert e.replans == 1
    assert any(m["message"].startswith("replanned after 'path blocked'") for m in e.events), [
        m["message"] for m in e.events
    ]


def test_replan_gives_up_when_the_goal_becomes_unreachable():
    e = make_engine("empty_room")
    e.set_goal(8.0, 4.0)
    e.world.rects.append(Rect(4.0, 0.0, 0.4, 8.0))  # seals the room
    e.world._grid_cache.clear()
    for _ in range(int(60 / e.cfg.dt)):
        e.step()
        if e.nav.state == NavState.FAILED and e.replans >= 2:
            break
    assert e.nav.state == NavState.FAILED
    assert e.nav.reason.startswith("no path after replan")
    assert e.replans == 2  # bounded: no infinite recovery loop


def test_goal_in_wall_rejected():
    e = make_engine("obstacle_course")
    with pytest.raises(ValueError):
        e.set_goal(3.2, 2.0)


def test_reset_restores_initial_state():
    e = make_engine("obstacle_course")
    e.set_command(1.0, 0.5)
    for _ in range(100):
        e.step()
    assert e.state.time > 1.0 and e.state.battery < 100.0
    e.reset("warehouse")
    assert e.world.name == "warehouse"
    assert (e.state.x, e.state.y, e.state.time) == pytest.approx(
        (e.world.start[0], e.world.start[1], 0.0)
    )
    assert e.state.battery == 100.0 and e.status == "idle"
    assert e.nav.state == NavState.IDLE and len(e.events) == 0
    assert not e.running


def test_all_scenarios_load():
    for name in World.scenarios():
        w = World.load(name)
        assert not w.collides(w.start[0], w.start[1], 0.2), name
