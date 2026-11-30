# Architecture and engineering roadmap

## Current system boundary
The Python simulation engine is the source of truth for the simulated world. FastAPI exposes commands and telemetry. The React dashboard is a read/control client. No component in this repository controls physical hardware.

## Runtime topology
```mermaid
flowchart LR
  UI[React dashboard] -->|REST commands| API[FastAPI]
  API --> Engine[SimulationEngine]
  Engine -->|telemetry WebSocket| UI
  ROS[Future ROS 2 adapter] -.->|/cmd_vel, /odom, /scan, TF| Engine
  GZ[Future Gazebo adapter] -.->|physics / sensor bridge| ROS
```

## Coordinate conventions
World coordinates are metres, X right/east, Y up/north, heading in radians counter-clockwise. The dashboard converts world Y to SVG screen coordinates. ROS integration must use REP-103 (x forward, y left, z up; radians) and explicitly document frame transforms.

## Phase 1 — dashboard
React + TypeScript + Vite. Map geometry comes from `GET /api/simulation/world`; live robot pose, path, events and LiDAR come from `/ws/telemetry`. Commands use the existing REST endpoints. It is a 2D diagnostic view, not a 3D physical renderer.

## Phase 2 — engineering and physical fidelity
Docker Compose and CI are included as reproducible scaffolding. The current model remains kinematic with acceleration limits; it does not model rigid-body inertia, motor electrical dynamics, wheel-ground friction or slip. Future dynamics work should be parameterized and validated against measured trajectories before being described as physically accurate. Add property-based tests and scenario regression tests before changing the model.

## Phase 3 — ROS 2 / Gazebo integration
The ROS boundary should be a separate optional package, not an import from ROS inside the core API. Target topics: `/cmd_vel` (geometry_msgs/Twist), `/odom` (nav_msgs/Odometry), `/scan` (sensor_msgs/LaserScan), `/tf` (map->odom->base_link), and `/joint_states`. Define QoS, timestamps, units, frame IDs and reset semantics. A Gazebo bridge should be a separate adapter; never run two physics engines as simultaneous sources of truth. This phase is an architecture specification only; no ROS/Gazebo runtime is shipped yet.

## Phase 4 — AI / autonomy research
Start with offline, reproducible baselines: anomaly detection on telemetry, battery state regression, and path-quality metrics. Keep learned policies behind a safety supervisor; enforce speed, collision and emergency-stop constraints outside the model. Log dataset provenance, train/test split by scenario, metrics and model version. Do not let an experimental model directly actuate hardware.

## Local development
Backend: `cd backend && pip install -e ".[dev]" && uvicorn app.main:app --reload`
Frontend: `cd frontend && npm install && npm run dev`
Compose: `docker compose up --build` (dashboard at :8080, API at :8000).
