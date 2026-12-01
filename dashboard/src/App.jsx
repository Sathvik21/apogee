import Chart from "./Chart.jsx";
import { useTelemetry } from "./useTelemetry.js";

const STATES = ["PAD", "BOOST", "COAST", "DROGUE", "MAIN", "LANDED"];
const G0 = 9.80665;

function Stat({ label, value, unit }) {
  return (
    <div className="stat">
      <div className="stat-label">{label}</div>
      <div className="stat-value mono">{value}<span className="unit">{unit}</span></div>
    </div>
  );
}

export default function App() {
  const { frame, link, connected, history } = useTelemetry();
  const fmt = (v, d = 1) => (v == null ? "—" : v.toFixed(d));
  const t = frame ? frame.t_ms / 1000 : null;
  const alerts = link?.alerts ?? [];

  return (
    <div className="app">
      <header>
        <div className="brand">APOGEE <span>ground station</span></div>
        <div className={`conn ${connected ? "ok" : "bad"}`}>{connected ? "LINK UP" : "NO LINK"}</div>
      </header>

      <div className="states">
        {STATES.map((s, i) => (
          <div key={s} className={`state ${frame && i < frame.state ? "done" : ""} ${frame?.state === i ? "now" : ""}`}>
            {s}
          </div>
        ))}
      </div>

      {alerts.length > 0 && (
        <div className="alerts">
          {alerts.map((a) => (
            <div key={a.code} className={`alert ${a.severity}`}>
              <b>{a.code}</b> {a.message} <span className="mono">T={(a.t_ms / 1000).toFixed(2)}s</span>
            </div>
          ))}
        </div>
      )}

      <div className="stats">
        <Stat label="Mission time" value={fmt(t, 2)} unit="s" />
        <Stat label="Altitude (est)" value={fmt(frame?.alt_est)} unit="m" />
        <Stat label="Velocity (est)" value={fmt(frame?.vel_est)} unit="m/s" />
        <Stat label="Accel" value={fmt(frame ? frame.accel_meas / G0 : null, 2)} unit="g" />
        <Stat label="Max altitude" value={fmt(link?.max_alt)} unit="m" />
      </div>

      <div className="charts">
        <Chart data={history} field="alt_est" label="Altitude (Kalman)" unit="m" color="#58a6ff" />
        <Chart data={history} field="vel_est" label="Vertical velocity" unit="m/s" color="#3fb950" />
        <Chart data={history} field="accel_meas" label="Accelerometer" unit="m/s²" color="#d29922" />
        <Chart data={history} field="baro_alt" label="Baro altitude (raw)" unit="m" color="#a371f7" />
      </div>

      <div className="panel link">
        <span>RX <b className="mono">{link?.received ?? 0}</b></span>
        <span>Dropped <b className="mono">{link?.dropped ?? 0}</b></span>
        <span>Loss <b className="mono">{link?.loss_pct ?? 0}%</b></span>
        <span>CRC errors <b className="mono">{link?.crc_errors ?? 0}</b></span>
        <span>Seq <b className="mono">{frame?.seq ?? "—"}</b></span>
        <button onClick={() => fetch("/api/reset", { method: "POST" })}>Reset</button>
      </div>
    </div>
  );
}
