# Dashboard
React + Vite dashboard for the simulator. It connects to `/ws/telemetry`, loads `/api/simulation/world`, provides start/pause/reset and goal/cancel controls, and exports the telemetry frames received during the browser session to JSON.

Run `npm install && npm run dev`. The Vite proxy is configured for the Docker Compose service hostname `backend`; for host-only development change it to `localhost`.
