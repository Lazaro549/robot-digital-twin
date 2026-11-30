# Architecture and integration roadmap

## Runtime topology

- **Backend:** FastAPI owns the deterministic fixed-step simulation engine.
- **Transport:** REST controls the simulation; WebSocket publishes bounded telemetry.
- **Dashboard:** React/Vite renders the world and robot; browser-side session export records received telemetry as JSON.
- **Containers:** Docker Compose runs the API and the production dashboard.
- **ROS 2 bridge:** optional, read-only adapter translates telemetry to `sensor_msgs/LaserScan` and `nav_msgs/Odometry`.
- **Gazebo:** optional SDF starter world; it is a separate simulator, not a physics backend for the FastAPI engine.

## Dynamic environment

`POST /api/simulation/obstacles` accepts either:
```json
{"kind":"rect","values":{"x":2,"y":2,"w":0.5,"h":1}}
```
or
```json
{"kind":"circle","values":{"x":4,"y":3,"r":0.4}}
```
Geometry is validated against world bounds. The occupancy cache is invalidated and an active mission is replanned against the changed map. If no route remains, navigation fails and the manual command is zeroed.

## Safety and limitations

- Cancelling navigation now clears the velocity command; the controller decelerates according to the existing acceleration/braking limits.
- The robot remains a simplified differential-drive model. No wheel-ground contact, motor electrical model, inertia, SLAM, localization fusion, or Gazebo co-simulation is implemented.
- The ROS bridge is telemetry-only. It does not publish TF, accept `/cmd_vel`, or synchronize ROS time with simulation time.
- The SDF is a starter environment and does not yet contain a differential-drive robot model or ros_gz bridge plugins.
- Session export is currently browser-local JSON, not durable server-side storage or deterministic replay.

## Local development

Backend:
```bash
cd backend
python -m pip install -e ".[dev]"
uvicorn app.main:app --reload
pytest
```

Dashboard:
```bash
cd frontend
npm install
npm run dev
```
The Vite proxy expects the API at `http://backend:8000` in the Compose network. For running Vite directly on the host, change the proxy target to `http://localhost:8000`.

Full deployment:
```bash
docker compose up --build
```
Dashboard: http://localhost:8080 — API docs: http://localhost:8000/docs.

## Optional ROS 2 Jazzy setup

In a ROS 2 Jazzy environment with `rclpy`, `sensor_msgs`, `nav_msgs`, and `websocket-client`:
```bash
cd ros2
colcon build --packages-select robot_digital_twin_bridge
source install/setup.bash
ros2 run robot_digital_twin_bridge telemetry_bridge
```
Launch the Gazebo starter world separately with Gazebo Harmonic, for example:
```bash
gz sim simulation/gazebo/worlds/digital_twin.sdf
```
These optional integrations require a ROS/Gazebo installation and have not been runtime-verified by the backend CI.
