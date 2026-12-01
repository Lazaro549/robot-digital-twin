# Robot Digital Twin Dashboard

React + TypeScript + Vite UI for the FastAPI simulation backend.

## Local development

Start the API first:

```bash
cd ../backend
pip install -e ".[dev]"
uvicorn app.main:app --reload
```

In another terminal:

```bash
cd frontend
npm install
npm run dev
```

Open http://localhost:5173. The browser connects to the API at http://localhost:8000 by default. Override it with `VITE_API_URL` when running Vite or building the Docker image.

## Features

- 2D world geometry, robot pose and heading
- LiDAR rays in the world coordinate frame
- A* route and selected goal
- Live WebSocket telemetry, status and event feed
- Start, pause, reset, send-goal and cancel controls

This is a simulation dashboard. It does not connect to or command physical hardware.
