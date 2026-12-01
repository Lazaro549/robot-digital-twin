# Robot Digital Twin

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
├── docs/                    # Architecture and research notes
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
| React 2D dashboard, live telemetry and mission controls | Implemented |
| Dockerfiles and Compose stack | Configured |
| Reproducible A* research runner with JSONL episode records | Implemented on research branch |
| Camera observations, trained AI/RL policies | Not implemented |
| Rigid-body dynamics, ROS 2 / Gazebo runtime | Not implemented |

## Quick start — Docker

Requirements: Docker Desktop or Docker Engine with the Compose plugin.

```bash
cp .env.example .env
docker compose up --build
```

Open:
- Dashboard: http://localhost:8080
- API health: http://localhost:8000/api/health
- Interactive API docs: http://localhost:8000/docs

Stop with `docker compose down`.

If the browser must reach the API at a different host or port, edit
`VITE_API_URL` in `.env` before building. It is a browser-reachable URL,
not the Docker service name.

## Development

Backend:

```bash
cd backend
python -m venv .venv
# Windows: .venv\\Scripts\\activate
# macOS/Linux: source .venv/bin/activate
pip install -e ".[dev]"
uvicorn app.main:app --reload
```

Frontend:

```bash
cd frontend
npm install
npm run dev
```

Open http://localhost:5173. The frontend defaults to
`http://localhost:8000`; override with `VITE_API_URL` if needed.

## Backend quality checks

Run from `backend/`:

```bash
pip install -e ".[dev]"
pytest --cov=app --cov-report=term-missing
ruff check app tests
mypy app
```

## Research baseline

The research branch includes an experiment runner connected to the existing
Python simulator. See [Research platform](docs/RESEARCH_PLATFORM.md) for the
configuration, metrics, reproducibility protocol and a runnable example.

## Current scientific limitations

The robot model is kinematic with acceleration limits, a circular collision
footprint and simplified battery drain. It does not model rigid-body inertia,
motor electrical dynamics, wheel-ground friction or slip. The simulator is
useful for controlled software experiments, not proof of real-world performance.
Camera simulation, RL, ROS 2 and Gazebo remain future milestones.

See [architecture](docs/ARCHITECTURE.md) and
[physics validation plan](docs/PHYSICS_AND_VALIDATION.md).
