import pytest
from fastapi.testclient import TestClient

from app.core.config import Settings
from app.main import create_app


@pytest.fixture
def client():
    with TestClient(create_app(Settings(scenario="empty_room"), run_scheduler=False)) as c:
        yield c


def test_root_discovery(client):
    response = client.get("/")
    assert response.status_code == 200
    assert response.json() == {
        "name": "Robot Digital Twin API",
        "status": "online",
        "docs": "/docs",
        "redoc": "/redoc",
        "openapi": "/openapi.json",
        "health": "/api/health",
    }


def test_docs_and_openapi_are_exposed(client):
    docs = client.get("/docs")
    assert docs.status_code == 200
    assert "swagger-ui" in docs.text.lower()
    redoc = client.get("/redoc")
    assert redoc.status_code == 200
    spec_response = client.get("/openapi.json")
    assert spec_response.status_code == 200
    assert spec_response.json()["info"]["title"] == "robot-digital-twin"


def test_health(client):
    assert client.get("/api/health").json() == {"status": "ok", "simulated": True}


def test_validation_errors_consistent(client):
    r = client.post("/api/robot/command", json={"linear": "fast", "angular": 0})
    assert r.status_code == 422 and r.json()["error"]["code"] == 422
    assert (
        client.post("/api/robot/command", json={"linear": 1, "angular": 0, "x": 1}).status_code
        == 422
    )
    assert client.post("/api/simulation/reset", json={"scenario": "nope"}).status_code == 404
    assert client.post("/api/navigation/goal", json={"x": -5, "y": 1}).status_code == 422
    assert client.post("/api/simulation/speed", json={"speed": 50}).status_code == 422
    assert client.post("/api/simulation/speed", json={"speed": 0}).status_code == 422


def test_control_flow(client):
    assert client.post("/api/simulation/start").json()["running"] is True
    assert client.get("/api/simulation/status").json()["running"] is True
    assert client.post("/api/simulation/pause").json()["running"] is False
    assert client.post("/api/robot/command", json={"linear": 0.5, "angular": 0}).status_code == 200
    assert client.get("/api/robot/state").json()["battery"] == 100.0
    assert client.get("/api/simulation/world").json()["name"] == "empty_room"
    assert client.post("/api/navigation/goal", json={"x": 5, "y": 5}).json()["state"] == "active"
    assert client.post("/api/navigation/cancel").json()["state"] == "cancelled"
    assert client.get("/api/telemetry/history").json() == []


def test_runtime_speed_and_navigation_state(client):
    r = client.post("/api/simulation/speed", json={"speed": 2.5})
    assert r.status_code == 200 and r.json() == {"speed": 2.5}
    assert client.get("/api/simulation/status").json()["speed"] == 2.5
    assert client.post("/api/simulation/speed", json={"speed": 1.0}).json() == {"speed": 1.0}

    client.post("/api/navigation/goal", json={"x": 5, "y": 5})
    nav = client.get("/api/robot/navigation").json()
    assert nav["state"] == "active" and nav["goal"] == [5.0, 5.0]
    assert nav["replans"] == 0 and nav["waypoint_index"] == 0


def test_openapi_documentation_is_usable(client):
    spec = client.get("/openapi.json").json()
    paths = spec["paths"]
    for p in (
        "/api/health",
        "/api/simulation/start",
        "/api/simulation/speed",
        "/api/navigation/goal",
        "/api/robot/command",
    ):
        assert p in paths, p
    assert "Simulation status" in paths["/api/simulation/status"]["get"]["summary"]


def test_robot_state_does_not_steal_stream_events(client):
    """Regression: polling REST must never drain the WS event buffer."""
    assert client.post("/api/navigation/goal", json={"x": 5, "y": 5}).status_code == 200
    client.get("/api/robot/state")  # repeated polls
    client.get("/api/robot/state")
    msg = client.app.state.engine.snapshot().model_dump(mode="json")  # what a WS client receives
    assert any("goal set" in e["message"] for e in msg["events"])


def test_reset_while_running_keeps_state_consistent(client):
    assert client.post("/api/simulation/start").json()["running"] is True
    r = client.post("/api/simulation/reset", json={"scenario": "warehouse"})
    assert r.status_code == 200 and r.json() == {"running": False, "scenario": "warehouse"}
    e = client.app.state.engine
    assert (e.state.x, e.state.y) == pytest.approx((e.world.start[0], e.world.start[1]))
    assert e.state.time == 0.0 and e.status == "idle"
    # running was cleared by the reset and the loop did not corrupt the new state
    assert client.get("/api/simulation/status").json()["scenario"] == "warehouse"


def test_websocket_receives_valid_telemetry(client):
    with client.websocket_connect("/ws/telemetry") as ws:
        msg = ws.receive_json()
    assert msg["simulated"] is True and len(msg["lidar"]["ranges"]) == 72
    assert msg["lidar"]["frame_id"] == "laser"
    assert msg["lidar"]["range_max"] == 6.0 and msg["odometry"]["frame_id"] == "odom"
    assert {"robot", "imu", "odometry", "navigation", "events", "timestamp"} <= msg.keys()
    with client.websocket_connect("/ws/telemetry"):  # reconnect works after disconnect
        pass
    assert not client.app.state.telemetry.clients


def test_dynamic_obstacle_is_added_and_world_is_updated(client):
    response = client.post(
        "/api/simulation/obstacles",
        json={"kind": "rect", "values": {"x": 2, "y": 2, "w": 0.5, "h": 0.5}},
    )
    assert response.status_code == 200
    world = client.get("/api/simulation/world").json()
    assert {"x": 2.0, "y": 2.0, "w": 0.5, "h": 0.5} in world["rects"]


def test_dynamic_obstacle_rejects_invalid_geometry(client):
    response = client.post(
        "/api/simulation/obstacles",
        json={"kind": "circle", "values": {"x": 1, "y": 1, "r": -2}},
    )
    assert response.status_code == 422


def test_cancel_navigation_applies_zero_command(client):
    client.post("/api/robot/command", json={"linear": 0.4, "angular": 0})
    client.post("/api/navigation/goal", json={"x": 5, "y": 5})
    client.post("/api/navigation/cancel")
    engine = client.app.state.engine
    assert engine.cmd == (0.0, 0.0)


def test_simulation_step_and_reset_initialize_imu(client):
    engine = client.app.state.engine
    engine.step(dt=0.02)
    engine.reset("empty_room")
    engine.step(dt=0.02)
