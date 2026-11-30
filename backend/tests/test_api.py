import pytest
from fastapi.testclient import TestClient

from app.core.config import Settings
from app.main import create_app


@pytest.fixture
def client():
    with TestClient(create_app(Settings(scenario="empty_room"), run_scheduler=False)) as c:
        yield c


def test_health(client):
    assert client.get("/api/health").json() == {"status": "ok", "simulated": True}


def test_validation_errors_consistent(client):
    r = client.post("/api/robot/command", json={"linear": "fast", "angular": 0})
    assert r.status_code == 422 and r.json()["error"]["code"] == 422
    assert client.post("/api/robot/command", json={"linear": 1, "angular": 0, "x": 1}).status_code == 422
    assert client.post("/api/simulation/reset", json={"scenario": "nope"}).status_code == 404
    assert client.post("/api/navigation/goal", json={"x": -5, "y": 1}).status_code == 422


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


def test_websocket_receives_valid_telemetry(client):
    with client.websocket_connect("/ws/telemetry") as ws:
        msg = ws.receive_json()
    assert msg["simulated"] is True and len(msg["lidar"]["ranges"]) == 72
    assert {"robot", "imu", "odometry", "navigation", "events", "timestamp"} <= msg.keys()
    with client.websocket_connect("/ws/telemetry"):  # reconnect works after disconnect
        pass
    assert not client.app.state.telemetry.clients
