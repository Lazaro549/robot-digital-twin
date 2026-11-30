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
from app.sensors.lidar import cast_scan
from app.sensors.odometry import Odometry
from app.simulation.engine import SimulationEngine
from app.simulation.world import Circle, Rect, World


def room(**kw):
    return World("t", 10, 8, (1, 1, 0), **kw)


def test_kinematics_roundtrip():
    vl, vr = wheel_speeds(0.5, 1.0, 0.4)
    assert (vl, vr) == pytest.approx((0.3, 0.7))
    assert body_speeds(vl, vr, 0.4) == pytest.approx((0.5, 1.0))


def test_straight_and_arc_integration():
    x, y, th = 0.0, 0.0, 0.0
    for _ in range(100): x, y, th = integrate_pose(x, y, th, 1.0, 0.0, 0.01)
    assert (x, y, th) == pytest.approx((1.0, 0.0, 0.0))
    x, y, th = 0.0, 0.0, 0.0  # quarter circle radius 1: v=1, w=1 for pi/2 s
    n = 1000
    for _ in range(n): x, y, th = integrate_pose(x, y, th, 1.0, 1.0, (math.pi / 2) / n)
    assert (x, y, th) == pytest.approx((1.0, 1.0, math.pi / 2), abs=1e-6)


def test_velocity_and_acceleration_limits():
    p, s = RobotParams(), RobotState()
    apply_command(s, p, 100.0, 100.0, 0.1)
    assert s.v == pytest.approx(p.max_accel * 0.1) and s.omega == pytest.approx(p.max_alpha * 0.1)
    for _ in range(200): apply_command(s, p, 100.0, -100.0, 0.1)
    assert s.v == pytest.approx(p.max_v) and s.omega == pytest.approx(-p.max_omega)


def test_battery_monotonic_and_activity_dependent():
    p = RobotParams()
    assert battery_drain(p, 1, 0, 1) > battery_drain(p, 0, 0, 1) > 0


def test_collision_detection():
    w = room(rects=[Rect(5, 3, 1, 1)], circles=[Circle(2, 6, .5)])
    assert not w.collides(1, 1, .2)
    assert w.collides(4.9, 3.5, .2) and w.collides(2, 5.4, .2)
    assert w.collides(.1, 4, .2) and w.collides(5, 7.9, .2)


def test_lidar_raycast():
    w = room(rects=[Rect(5, 0, 1, 8)], circles=[Circle(1, 5, .5)])
    r = cast_scan(w, 1, 1, 0.0, n_rays=4, max_range=20)  # angles 0, 90, 180, 270 deg
    assert r[0] == pytest.approx(4.0)          # rect wall
    assert r[1] == pytest.approx(3.5)          # circle (y=5, r=.5)
    assert r[2] == pytest.approx(1.0)          # left bound
    assert r[3] == pytest.approx(1.0)          # bottom bound
    assert cast_scan(w, 1, 1, 0.0, 4, max_range=2.0)[0] == 2.0  # clipped to range


def test_imu_deterministic_with_seed():
    s = RobotState(theta=0.3, omega=0.5)
    a = Imu(0.05, np.random.default_rng(1)).read(s)
    b = Imu(0.05, np.random.default_rng(1)).read(s)
    assert a == b and a["yaw"] != 0.3


def test_odometry_matches_truth_without_noise():
    o = Odometry(0.4)
    for i in range(100): o.update(0.4, 0.6, 0.01, i * .01)
    x, y, th = 0.0, 0.0, 0.0
    for _ in range(100): x, y, th = integrate_pose(x, y, th, 0.5, 0.5, 0.01)
    assert (o.x, o.y, o.theta) == pytest.approx((x, y, th)) and len(o.history) == 100


def test_astar_avoids_obstacles_and_reports_unreachable():
    w = room(rects=[Rect(4, 0, .5, 6)])
    g = w.occupancy_grid(.2, .35)
    path = astar(g, .2, (1, 1), (8, 1))
    assert path and path[-1] == (8, 1)
    assert any(py > 6 for _, py in path)  # must go around the top
    wall = room(rects=[Rect(4, 0, .5, 8)])
    assert astar(wall.occupancy_grid(.2, .35), .2, (1, 1), (8, 1)) is None


def make_engine(scn="empty_room"):
    return SimulationEngine(Settings(scenario=scn, imu_noise=0.0))


def test_engine_collision_prevention():
    e = make_engine()
    e.world.rects.append(Rect(3, 0, .4, 8)); e.world._grid_cache.clear()
    e.set_command(1.0, 0.0)
    for _ in range(600): e.step()
    assert e.state.x + e.params.radius <= 3.0 + 1e-6  # never passes through the wall
    assert e.state.x > 2.0


def test_engine_battery_and_determinism():
    runs = []
    for _ in range(2):
        e = make_engine(); e.set_command(0.5, 0.3)
        for _ in range(200): e.step()
        runs.append((e.state.x, e.state.y, e.state.battery))
    assert runs[0] == runs[1] and runs[0][2] < 100


def test_navigation_reaches_goal_around_obstacles():
    e = make_engine("obstacle_course")
    e.set_goal(11, 7)
    for _ in range(int(120 / e.cfg.dt)):
        e.step()
        if e.nav.state != NavState.ACTIVE: break
    assert e.nav.state == NavState.REACHED, (e.nav.state, e.nav.reason)
    assert math.hypot(e.state.x - 11, e.state.y - 7) < 0.2


def test_goal_in_wall_rejected():
    e = make_engine("obstacle_course")
    with pytest.raises(ValueError):
        e.set_goal(3.2, 2.0)


def test_all_scenarios_load():
    for name in World.scenarios():
        w = World.load(name)
        assert not w.collides(w.start[0], w.start[1], .2), name
