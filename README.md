# Robot Digital Twin
![](evidence-backend.png)

Real-time simulation and monitoring platform for an autonomous differential-drive mobile robot. The Python backend simulates the robot and world; the React dashboard visualizes and controls that simulation. **This project does not control physical hardware.**

## Project structure

```text
.
├── backend/                 # FastAPI simulation API and engine
│   ├── app/
│   ├── tests/
│   └── Dockerfile
├── frontend/                # React + TypeScript + Vite dashboard
│   ├── src/
│   └── Dockerfile
├── docs/                    # Architecture and engineering notes
├── ros2/                    # Planned ROS 2 adapter contract
├── docker-compose.yml       # Full local stack
└── .env.example
```

## Features

| Area | Status |
|---|---|
| Differential-drive kinematics, speed limits and battery model | Implemented |
| 2D worlds, obstacles and collision prevention | Implemented |
| LiDAR ray casting, IMU noise and odometry | Implemented |
| A* planning and waypoint following | Implemented |
| REST API and WebSocket telemetry | Implemented |
| React 2D dashboard, live telemetry and mission controls | Implemented in this branch |
| Dockerfiles and Compose stack | Configured; validate locally before deployment |
| GitHub Actions backend/frontend checks | Configured |
| Rigid-body and motor dynamics | Not implemented; see physics validation plan |
| ROS 2 / Nav2 / Gazebo runtime integration | Not implemented; interface contract documented |
| Trained AI models | Not implemented; research roadmap documented |

## Quick start — Docker (recommended)

Requirements: Docker Desktop (Windows/macOS) or Docker Engine + Docker Compose plugin (Linux). On Windows, open Docker Desktop and wait until it reports that the engine is running.

```bash
cp .env.example .env
docker compose up --build
```

Open:
- Dashboard: http://localhost:8080
- API health: http://localhost:8000/api/health
- Interactive API docs: http://localhost:8000/docs

Stop the stack with `docker compose down` (run this in the same terminal or another terminal opened at the repository root).

If the browser must reach the API at a different host or port, edit `VITE_API_URL` in `.env` before building. It is a **browser-reachable URL**, not the Docker service name. For example, use `http://localhost:8000` for a local browser.

## Quick start — development mode (without Docker)

Terminal 1, backend:

```bash
cd /workspaces/robot-digital-twin/backend
python -m venv .venv
# Windows: .venv\\Scripts\\activate
# macOS/Linux: source .venv/bin/activate
pip install -e ".[dev]"
uvicorn app.main:app --reload
```

Terminal 2, frontend:

```bash
cd /workspaces/robot-digital-twin/frontend
npm install
npm run dev
```

Open http://localhost:5173. The frontend defaults to `http://localhost:8000`; override with `VITE_API_URL` if needed.

## Dashboard controls

- Click the map to select a navigation goal.
- Choose **Send goal** to send it to A*.
- Start, pause or reset the simulation.
- Cancel the active navigation goal.
- Observe robot pose, battery, velocity, route, LiDAR rays and recent events.

The dashboard uses `GET /api/simulation/world` and `WS /ws/telemetry`. Commands use `/api/simulation/*` and `/api/navigation/*`. LiDAR `angle_min` is already expressed in the world frame, so the UI does not add the robot heading a second time.

## Automated integration check

GitHub Actions builds both container images and starts the complete Compose stack. It checks that the API health endpoint (`/api/health`) and dashboard (`:8080`) respond before shutting the stack down. This catches startup/configuration issues that image builds alone cannot detect.

## Backend tests

```bash
cd /workspaces/robot-digital-twin/backend
pip install -e ".[dev]"
pytest --cov=app --cov-report=term-missing
ruff check app tests
mypy app
```

## Architecture

```mermaid
flowchart LR
  UI[React dashboard] -->|REST commands| API[FastAPI]
  API --> Engine[SimulationEngine]
  Engine -->|WebSocket telemetry| UI
  Engine --> Robot[Differential drive]
  Engine --> World[World and collision]
  Engine --> Sensors[LiDAR / IMU / odometry]
  Engine --> Nav[A* and path executor]
  ROS[Future ROS 2 adapter] -.-> Engine
  GZ[Future Gazebo integration] -.-> ROS
```

The simulation engine is the source of truth for the virtual world. The dashboard is a client and does not duplicate robot physics.

## Known limitations and roadmap

The robot model is currently kinematic with acceleration limits, a circular collision footprint and simplified battery drain. It does not model rigid-body inertia, motor electrical dynamics, wheel-ground friction or slip. See [physics validation plan](docs/PHYSICS_AND_VALIDATION.md).

1. **Dashboard and packaging:** initial React dashboard, Dockerfiles, Compose and CI configuration.
2. **Physics fidelity:** add parameterized dynamics and validate against measured robot trajectories.
3. **ROS 2 / Gazebo:** implement the adapter as an optional package with URDF, TF2 and sensor/command topics. See [ROS 2 boundary](ros2/README.md).
4. **AI:** build reproducible offline anomaly detection and battery/path prediction; keep learned policies behind deterministic safety limits.

See [architecture](docs/ARCHITECTURE.md) for system boundaries and integration decisions.
