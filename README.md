# robot-digital-twin

Real-time simulation and monitoring platform for an autonomous differential-drive mobile robot. **The engine is simulated; this repository does not control physical hardware.**

## Project status

| Area | Status |
|---|---|
| Differential-drive kinematics, limits and battery model | Implemented |
| World scenarios, collision prevention, LiDAR, IMU and odometry | Implemented |
| A* planning, waypoint following and REST/WebSocket API | Implemented |
| React + TypeScript 2D dashboard (map, robot, LiDAR, path, events, controls) | Added in roadmap branch |
| Dockerfiles, Compose and GitHub Actions CI | Added; validate in CI before production |
| Higher-fidelity rigid-body / motor dynamics | Documented as next engineering phase; not implemented |
| ROS 2 / Nav2 / Gazebo runtime bridge | Interface contract documented; not implemented |
| AI models | Safety-first research plan documented; no trained model included |

## Run locally

Terminal 1 — backend:
```bash
cd backend
pip install -e ".[dev]"
uvicorn app.main:app --reload
```

Terminal 2 — dashboard:
```bash
cd frontend
npm install
npm run dev
```

Open `http://localhost:5173`. API docs: `http://localhost:8000/docs`.

Or run the container stack:
```bash
docker compose up --build
```
Dashboard: `http://localhost:8080`; API: `http://localhost:8000`.

Set `VITE_API_URL` at frontend build time if the API is not reachable at `http://localhost:8000`.

## Architecture

```mermaid
flowchart LR
  UI[React dashboard] -->|REST commands| API[FastAPI]
  API --> Engine[SimulationEngine]
  Engine -->|WebSocket telemetry| UI
  Engine --> Robot[Diff-drive model]
  Engine --> World[World and collision]
  Engine --> Sensors[LiDAR / IMU / odometry]
  Engine --> Nav[A* and path executor]
  ROS[Future ROS 2 adapter] -.-> Engine
  GZ[Future Gazebo integration] -.-> ROS
```

The engine remains independent of browser and ROS I/O. The dashboard consumes `GET /api/simulation/world` and `/ws/telemetry`; controls use the existing `/api/simulation/*` and `/api/navigation/*` endpoints.

## Model limitations

The current robot uses differential-drive kinematics with acceleration limits, a circular footprint and simplified battery drain. It does **not** model rigid-body inertia, wheel torque/electrical dynamics, tire friction or wheel slip. LiDAR uses ray casting against the simplified 2D world. See [physics validation plan](docs/PHYSICS_AND_VALIDATION.md).

## Roadmap

1. Dashboard and operator workflow — initial 2D dashboard added.
2. Engineering quality — Compose and CI added; validate CI and add frontend automated tests.
3. ROS 2 and Gazebo — separate optional bridge package, URDF, TF2 and sensor/command topics; see [ROS 2 boundary](ros2/README.md).
4. AI — offline anomaly detection and battery/path prediction, always behind a deterministic safety supervisor.

See [architecture](docs/ARCHITECTURE.md) for boundaries and sequencing.