import { useCallback, useEffect, useState, type MouseEvent } from "react";

type World = {
  name: string;
  width: number;
  height: number;
  start: number[];
  rects: { x: number; y: number; w: number; h: number }[];
  circles: { x: number; y: number; r: number }[];
};

type Telemetry = {
  sim_time: number;
  simulation: string;
  scenario: string;
  robot: {
    x: number;
    y: number;
    theta: number;
    v: number;
    omega: number;
    battery: number;
    status: string;
  };
  lidar: {
    ranges: number[];
    angle_min: number;
    angle_increment: number;
    range_max: number;
  };
  navigation: {
    state: string;
    goal: [number, number] | null;
    path: [number, number][];
    waypoint_index: number;
  };
  odometry: { x: number; y: number; theta: number };
  events: { time: number; kind: string; message: string }[];
};

const API = import.meta.env.VITE_API_URL ?? "http://localhost:8000";

export default function App() {
  const [world, setWorld] = useState<World | null>(null);
  const [data, setData] = useState<Telemetry | null>(null);
  const [connected, setConnected] = useState(false);
  const [goal, setGoal] = useState<[number, number] | null>(null);
  const [error, setError] = useState("");

  const refresh = useCallback(async () => {
    try {
      const response = await fetch(API + "/api/simulation/world");
      if (!response.ok) throw new Error("API " + response.status);
      setWorld(await response.json());
    } catch {
      setError("Unable to connect to the API");
    }
  }, []);

  useEffect(() => {
    void refresh();

    let ws: WebSocket | undefined;
    let retry: number | undefined;
    let alive = true;

    const connect = () => {
      ws = new WebSocket(API.replace(/^http/, "ws") + "/ws/telemetry");

      ws.onopen = () => {
        if (alive) {
          setConnected(true);
          setError("");
        }
      };

      ws.onmessage = (event) => {
        try {
          setData(JSON.parse(event.data) as Telemetry);
        } catch {
          // Ignore malformed frames.
        }
      };

      ws.onclose = () => {
        setConnected(false);
        if (alive) retry = window.setTimeout(connect, 1800);
      };

      ws.onerror = () => ws?.close();
    };

    connect();

    return () => {
      alive = false;
      if (retry !== undefined) clearTimeout(retry);
      ws?.close();
    };
  }, [refresh]);

  const command = async (path: string, body?: unknown) => {
    try {
      const response = await fetch(API + path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: body === undefined ? undefined : JSON.stringify(body),
      });

      if (!response.ok) throw new Error((await response.text()).slice(0, 180));
      setError("");
    } catch (error) {
      setError(String(error));
    }
  };

  const mapClick = (event: MouseEvent<SVGSVGElement>) => {
    if (!world) return;

    const bounds = event.currentTarget.getBoundingClientRect();
    const x = ((event.clientX - bounds.left) / bounds.width) * world.width;
    const y =
      world.height -
      ((event.clientY - bounds.top) / bounds.height) * world.height;

    setGoal([+x.toFixed(2), +y.toFixed(2)]);
  };

  return (
    <main>
      <header>
        <div>
          <span className="eyebrow">ROBOTICS / DIGITAL TWIN</span>
          <h1>Robot Control Center</h1>
          <p>Real-time simulation and telemetry</p>
        </div>
        <div className="connection">
          <i className={connected ? "online" : ""} />
          {connected ? "LIVE" : "DISCONNECTED"}
        </div>
      </header>

      {error && <div className="error">{error}</div>}

      <section className="metrics">
        <Metric label="STATUS" value={data?.robot.status ?? "—"} />
        <Metric
          label="BATTERY"
          value={data ? data.robot.battery.toFixed(1) + "%" : "—"}
        />
        <Metric
          label="VELOCITY"
          value={data ? data.robot.v.toFixed(2) + " m/s" : "—"}
        />
        <Metric
          label="SIM TIME"
          value={data ? data.sim_time.toFixed(1) + " s" : "—"}
        />
      </section>

      <section className="layout">
        <article className="panel map-panel">
          <div className="panel-head">
            <div>
              <span className="eyebrow">2D ENVIRONMENT</span>
              <h2>{world?.name ?? "Loading world…"}</h2>
            </div>
            <span className="hint">Click the map to set a goal</span>
          </div>

          {world && (
            <svg
              viewBox={`0 0 ${world.width} ${world.height}`}
              preserveAspectRatio="none"
              onClick={mapClick}
              className="world"
            >
              <defs>
                <pattern
                  id="grid"
                  width="1"
                  height="1"
                  patternUnits="userSpaceOnUse"
                >
                  <path
                    d="M 1 0 L 0 0 0 1"
                    fill="none"
                    stroke="#263341"
                    strokeWidth=".018"
                  />
                </pattern>
              </defs>
              <rect width={world.width} height={world.height} fill="url(#grid)" />
              {world.rects.map((rect, index) => (
                <rect
                  key={index}
                  x={rect.x}
                  y={world.height - rect.y - rect.h}
                  width={rect.w}
                  height={rect.h}
                  rx=".08"
                  className="obstacle"
                />
              ))}
              {world.circles.map((circle, index) => (
                <circle
                  key={index}
                  cx={circle.x}
                  cy={world.height - circle.y}
                  r={circle.r}
                  className="obstacle"
                />
              ))}
              {data && data.navigation.path.length > 1 ? (
                <polyline
                  points={data.navigation.path
                    .map((point) => `${point[0]},${world.height - point[1]}`)
                    .join(" ")}
                  className="path"
                />
              ) : null}
              {goal && (
                <circle
                  cx={goal[0]}
                  cy={world.height - goal[1]}
                  r=".16"
                  className="goal"
                />
              )}
              {data && (
                <g
                  transform={`translate(${data.robot.x} ${world.height - data.robot.y}) rotate(${(-data.robot.theta * 180) / Math.PI})`}
                >
                  <circle r=".22" className="robot" />
                  <path d="M 0 0 L .3 0" className="heading" />
                </g>
              )}
              {data
                ? data.lidar.ranges.map((range, index) => {
                    const angle =
                      data.lidar.angle_min +
                      index * data.lidar.angle_increment;
                    const distance = Math.min(range, data.lidar.range_max);

                    return (
                      <line
                        key={index}
                        x1={data.robot.x}
                        y1={world.height - data.robot.y}
                        x2={data.robot.x + Math.cos(angle) * distance}
                        y2={
                          world.height -
                          (data.robot.y + Math.sin(angle) * distance)
                        }
                        className="ray"
                      />
                    );
                  })
                : null}
            </svg>
          )}

          <div className="controls">
            <button onClick={() => command("/api/simulation/start")}>
              ▶ Start
            </button>
            <button onClick={() => command("/api/simulation/pause")}>
              Ⅱ Pause
            </button>
            <button
              className="secondary"
              onClick={() => command("/api/simulation/reset", {})}
            >
              ↺ Reset
            </button>
            <button
              disabled={!goal}
              onClick={() =>
                goal &&
                command("/api/navigation/goal", { x: goal[0], y: goal[1] })
              }
            >
              ◎ Send goal
            </button>
            <button
              className="secondary"
              onClick={() => command("/api/navigation/cancel")}
            >
              Cancel route
            </button>
          </div>
        </article>

        <aside className="side">
          <article className="panel">
            <span className="eyebrow">ROBOT POSE</span>
            <h2>Localization</h2>
            <div className="kv">
              <span>Position X</span>
              <b>{data?.robot.x.toFixed(2) ?? "—"} m</b>
            </div>
            <div className="kv">
              <span>Position Y</span>
              <b>{data?.robot.y.toFixed(2) ?? "—"} m</b>
            </div>
            <div className="kv">
              <span>Orientation</span>
              <b>
                {data
                  ? (data.robot.theta * 180 / Math.PI).toFixed(1) + "°"
                  : "—"}
              </b>
            </div>
            <div className="kv">
              <span>Angular</span>
              <b>{data?.robot.omega.toFixed(2) ?? "—"} rad/s</b>
            </div>
          </article>

          <article className="panel">
            <span className="eyebrow">NAVIGATION</span>
            <h2>Current mission</h2>
            <div className="kv">
              <span>State</span>
              <b>{data?.navigation.state ?? "—"}</b>
            </div>
            <div className="kv">
              <span>Waypoints</span>
              <b>{data?.navigation.path?.length ?? 0}</b>
            </div>
            <div className="kv">
              <span>Goal</span>
              <b>
                {data?.navigation.goal?.map((value) => value.toFixed(1)).join(", ") ??
                  "No goal"}
              </b>
            </div>
          </article>

          <article className="panel">
            <span className="eyebrow">EVENTS</span>
            <h2>Recent activity</h2>
            <div className="events">
              {(data?.events ?? [])
                .slice(-6)
                .reverse()
                .map((event, index) => (
                  <div key={index}>
                    <time>{event.time.toFixed(1)}s</time>
                    <span>{event.message}</span>
                  </div>
                ))}
              {!data?.events?.length && (
                <p className="muted">Waiting for events…</p>
              )}
            </div>
          </article>
        </aside>
      </section>

      <footer>
        Robot Digital Twin · Experimental visualization · Does not control real
        hardware
      </footer>
    </main>
  );
}

function Metric({ label, value }: { label: string; value: string }) {
  return (
    <div className="metric">
      <span>{label}</span>
      <b>{value}</b>
    </div>
  );
}
