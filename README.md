# robot-digital-twin
![](evidence.png)

Real-time simulation and monitoring platform for autonomous mobile robots. **Everything here is simulated; no hardware, ROS 2 or Gazebo integration exists.**

## Status (honest)
| Area | State |
|---|---|
| Differential-drive model, limits, battery, pause/resume/reset | Done, tested |
| World (JSON scenarios, 4 included), collision prevention | Done, tested |
| LiDAR (ray casting), IMU (seeded noise), odometry | Done, tested |
| A* + waypoint following, safe stop, goal completion | Done, tested |
| REST API, WebSocket telemetry (bounded queues, reconnect-safe) | Done, tested |
| Ruff, MyPy | Clean |
| **React/Three.js dashboard** | **Not started** |
| **Dockerfile / Compose / GitHub Actions** | **Not written or verified** (no Docker in the build sandbox) |
| Frontend tests, docs/ARCHITECTURE.md etc. | Not written |

## Run
```bash
cd backend && pip install -e ".[dev]"
uvicorn app.main:app --reload      # http://localhost:8000/docs, ws://localhost:8000/ws/telemetry
pytest                              # 18 tests
```
Quick try: `POST /api/navigation/goal {"x":11,"y":7}` then `POST /api/simulation/start`.

## How it works
```mermaid
flowchart LR
  API[REST + WS] --> Engine
  Sched[asyncio fixed-dt loop] --> Engine
  Engine --> Robot[Diff-drive + limits + battery]
  Engine --> World[Collision / occupancy grid]
  Engine --> Sensors[LiDAR / IMU / Odometry]
  Engine --> Nav[A* + path executor]
  Sched --> Hub[TelemetryManager: bounded queues + history] --> API
```
Kinematics: `v=(vr+vl)/2`, `ω=(vr−vl)/L`; pose integrated with midpoint heading at a fixed dt (default 20 ms). The engine has no I/O, so it runs with no browser connected and can later be wrapped by a ROS 2 node.

## Limitations
Point-mass-style kinematics only: no wheel slip, inertia or motor dynamics. Robot is a circle; obstacles are axis-aligned rectangles and circles. Collision = the robot stops (no bounce). Battery is a linear toy model. Navigation is global planning on a static map with a 5 s blocked timeout; no dynamic replanning, no SLAM.

## Roadmap
Dashboard (2D map, R3F robot, charts) → Docker/CI → ROS 2 adapter (Nav2, `sensor_msgs`, `nav_msgs`, TF2) → Gazebo. None implemented.
