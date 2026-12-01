import { useEffect, useRef } from "react";

/* Minimal canvas line chart: no deps, handles a few thousand points at 20 Hz. */
export default function Chart({ data, field, label, unit, color }) {
  const ref = useRef(null);

  useEffect(() => {
    const c = ref.current;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    c.width = w * dpr; c.height = h * dpr;
    const ctx = c.getContext("2d");
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, w, h);

    const pad = { l: 48, r: 12, t: 12, b: 22 };
    ctx.font = "11px ui-monospace, monospace";
    ctx.fillStyle = "#7d8590";
    if (data.length < 2) { ctx.fillText("waiting for telemetry…", pad.l, h / 2); return; }

    const t0 = data[0].t_ms;
    const xs = data.map((d) => (d.t_ms - t0) / 1000);
    const ys = data.map((d) => d[field]);
    let ymin = Math.min(0, ...ys), ymax = Math.max(1, ...ys);
    const span = ymax - ymin; ymin -= span * 0.05; ymax += span * 0.05;
    const xmax = Math.max(xs[xs.length - 1], 1);
    const X = (x) => pad.l + (x / xmax) * (w - pad.l - pad.r);
    const Y = (y) => pad.t + (1 - (y - ymin) / (ymax - ymin)) * (h - pad.t - pad.b);

    ctx.strokeStyle = "#2a2f37"; ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = ymin + ((ymax - ymin) * i) / 4;
      ctx.beginPath(); ctx.moveTo(pad.l, Y(y)); ctx.lineTo(w - pad.r, Y(y)); ctx.stroke();
      ctx.fillText(y.toFixed(0), 4, Y(y) + 4);
    }
    ctx.fillText(`${xmax.toFixed(1)} s`, w - pad.r - 40, h - 6);
    if (ymin < 0 && ymax > 0) {
      ctx.strokeStyle = "#4b525c";
      ctx.beginPath(); ctx.moveTo(pad.l, Y(0)); ctx.lineTo(w - pad.r, Y(0)); ctx.stroke();
    }

    ctx.strokeStyle = color; ctx.lineWidth = 1.75; ctx.beginPath();
    xs.forEach((x, i) => (i ? ctx.lineTo(X(x), Y(ys[i])) : ctx.moveTo(X(x), Y(ys[i]))));
    ctx.stroke();
  });

  const last = data.length ? data[data.length - 1][field] : null;
  return (
    <div className="panel chart">
      <div className="chart-head">
        <span>{label}</span>
        <span className="mono">{last == null ? "—" : `${last.toFixed(1)} ${unit}`}</span>
      </div>
      <canvas ref={ref} />
    </div>
  );
}
