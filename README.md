# Robot Digital Twin

Real-time simulation and monitoring platform for a differential-drive autonomous mobile robot (AMR). **The FastAPI engine is virtual; it does not control real hardware.**

## Features

| Area | State |
|---|---|
| Differential-drive model, limits, battery and safety braking | Implemented |
| JSON worlds, collision detection and dynamic obstacle insertion | Implemented |
| LiDAR ray casting, IMU noise and odometry drift | Implemented |
| A* navigation, waypoint following and automatic replan on map updates | Implemented |
| REST API and bounded WebSocket telemetry | Implemented |
| React dashboard with live map, controls and telemetry session export | Added |
| Docker Compose for API + dashboard | Added |
| GitHub Actions backend checks and frontend build | Added |
| ROS 2 telemetry bridge starter (LaserScan + Odometry, read-only) | Added; requires ROS 2 runtime validation |
| Gazebo SDF starter world | Added; no robot model or co-simulation yet |

## Quick start — Docker

```bash
docker compose up --build
```

- Dashboard: http://localhost:8080
- API docs: http://localhost:8000/docs
- WebSocket: ws://localhost:8000/ws/telemetry

## Local development

Backend:
```bash
cd backend
python -m pip install -e ".[dev]"
uvicorn app.main:app --reload
pytest
```

Dashboard (with backend running on localhost:8000; update the Vite proxy target to localhost if not using Compose):
```bash
cd frontend
npm install
npm run dev
```

## Dynamic obstacles

Add a rectangle while simulation is running:
```bash
curl -X POST http://localhost:8000/api/simulation/obstacles \\
  -H "Content-Type: application/json" \\
  -d '{"kind":"rect","values":{"x":2,"y":2,"w":0.5,"h":1}}'
```
Supported kinds: `rect` (`x,y,w,h`) and `circle` (`x,y,r`). The planner cache is invalidated and an active goal is replanned against the changed world.

Cancelling a goal applies a zero velocity command; physical deceleration remains governed by the robot model.

## Roadmap de mejoras

Consulta [docs/ROADMAP.md](docs/ROADMAP.md) para el plan técnico de estabilización, física, navegación, dashboard, ROS 2/Gazebo y calidad. La expansión multi-robot/flota queda fuera del alcance actual.

## Architecture

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for component boundaries, dynamic obstacle API, Docker, ROS 2 Jazzy setup and Gazebo starter instructions.

## Important limitations

- Simplified differential-drive dynamics; no full wheel-ground contact or motor electrical model.
- No SLAM or localization fusion.
- Browser session export stores received telemetry as JSON; it is not a durable server-side recording or deterministic replay.
- ROS 2 bridge is telemetry-only; no `/cmd_vel`, TF publishing or simulation clock synchronization.
- Gazebo world is a separate starter environment; no differential-drive robot model or co-simulation bridge yet.
- ROS 2 and Gazebo runtime integration is optional and must be validated in an environment with those dependencies installed.
