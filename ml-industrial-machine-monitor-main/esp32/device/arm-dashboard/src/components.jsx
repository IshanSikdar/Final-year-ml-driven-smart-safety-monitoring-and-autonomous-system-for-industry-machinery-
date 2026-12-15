import { useEffect, useRef, useState } from "react";
import { WINDOW } from "./useArm.js";

/* Width of an element, so SVG charts draw at real pixel size (no stretched text). */
function useWidth(initial = 800) {
  const ref = useRef(null);
  const [w, setW] = useState(initial);
  useEffect(() => {
    const el = ref.current;
    if (!el || typeof ResizeObserver === "undefined") return;
    const ro = new ResizeObserver(([e]) => setW(Math.max(240, Math.round(e.contentRect.width))));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);
  return [ref, w];
}

/* Oscilloscope-style trace. x axis = telemetry seq (10 Hz), last WINDOW samples.
   series: [{pts: [{seq, v}], color, width, dash, opacity}]  (v null = gap) */
export function Scope({ series, lastSeq, yMax, yStep, unit, decimals = 2, height = 185, refs = [] }) {
  const [box, w] = useWidth();
  const L = 54, R = w - 8, T = 10, B = height - 20;
  const start = lastSeq - WINDOW;
  const X = (seq) => L + ((seq - start) / WINDOW) * (R - L);
  const Y = (v) => B - (Math.min(Math.max(v, 0), yMax) / yMax) * (B - T);

  const yTicks = [];
  for (let v = 0; v <= yMax + 1e-9; v += yStep) yTicks.push(v);
  const xTicks = [0, 60, 120, 180, 240, 300]; // every 6 s

  const path = (pts) => {
    let d = "";
    let pen = false;
    for (const p of pts) {
      if (p.v == null || p.seq <= start) {
        pen = false;
        continue;
      }
      d += `${pen ? "L" : "M"}${X(p.seq).toFixed(1)},${Y(p.v).toFixed(1)}`;
      pen = true;
    }
    return d;
  };

  return (
    <div ref={box} style={{ width: "100%" }}>
      <svg width={w} height={height} style={scopeStyle}>
        {xTicks.map((k) => (
          <g key={k}>
            <line x1={L + (k / WINDOW) * (R - L)} y1={T} x2={L + (k / WINDOW) * (R - L)} y2={B} stroke="#0f2936" />
            <text x={L + (k / WINDOW) * (R - L)} y={height - 5} fill="#64748b" fontSize="10" fontFamily="JetBrains Mono, monospace"
              textAnchor={k === 0 ? "start" : k === WINDOW ? "end" : "middle"}>
              {k === WINDOW ? "now" : `-${(WINDOW - k) / 10}s`}
            </text>
          </g>
        ))}
        {yTicks.map((v) => (
          <g key={v}>
            <line x1={L} y1={Y(v)} x2={R} y2={Y(v)} stroke="#0f2936" />
            <text x={4} y={Y(v) + 4} fill="#10b981" fillOpacity="0.75" fontSize="10" fontFamily="JetBrains Mono, monospace">
              {v.toFixed(decimals)}{unit}
            </text>
          </g>
        ))}
        {refs.map((r) => (
          <line key={r.label} x1={L} y1={Y(r.v)} x2={R} y2={Y(r.v)} stroke={r.color} strokeDasharray="6,4" strokeWidth="1.5" />
        ))}
        {series.map((s) => (
          <path key={s.key} d={path(s.pts)} fill="none" stroke={s.color} strokeWidth={s.width || 1.8}
            strokeOpacity={s.opacity ?? 1} strokeDasharray={s.dash} strokeLinejoin="round" />
        ))}
      </svg>
    </div>
  );
}

const scopeStyle = {
  display: "block",
  backgroundColor: "#02080c",
  borderRadius: "8px",
  border: "1px solid #133847",
};

/* Circular gauge (from the original design). value may be null -> "—". */
export function RadialGauge({ channel, title, value, min, max, unit, decimals, warnAt, dangerAt, accent }) {
  const has = typeof value === "number" && Number.isFinite(value);
  const v = has ? value : min;
  const pct = (Math.min(Math.max(v, min), max) - min) / (max - min);
  const radius = 44;
  const circumference = 2 * Math.PI * radius;
  const arcLength = circumference * 0.75;
  const strokeDashoffset = arcLength - pct * arcLength;
  const strokeColor = !has ? "#334155" : v >= dangerAt ? "#ef4444" : v >= warnAt ? "#f59e0b" : accent;

  return (
    <div style={gaugeCard}>
      <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 8 }}>
        <span className="mono" style={{ fontSize: "0.7rem", color: "#10b981" }}>{channel}</span>
        <span style={{ fontSize: "0.8rem", color: "#94a3b8", fontWeight: 600, textAlign: "right" }}>{title}</span>
      </div>
      <div style={{ position: "relative", width: "120px", height: "108px", margin: "6px auto 0" }}>
        <svg width="120" height="120" viewBox="0 0 120 120">
          <circle cx="60" cy="60" r={radius} fill="none" stroke="#0d2633" strokeWidth="10"
            strokeDasharray={`${arcLength} ${circumference}`} strokeLinecap="round" transform="rotate(135 60 60)" />
          <circle cx="60" cy="60" r={radius} fill="none" stroke={strokeColor} strokeWidth="10"
            strokeDasharray={`${arcLength} ${circumference}`} strokeDashoffset={strokeDashoffset}
            strokeLinecap="round" transform="rotate(135 60 60)"
            style={{ transition: "stroke-dashoffset 0.15s ease, stroke 0.2s ease" }} />
        </svg>
        <div style={gaugeCenter}>
          <span className="mono" style={{ fontSize: "1.25rem", fontWeight: 700, color: "#f8fafc" }}>
            {has ? value.toFixed(decimals) : "—"}
          </span>
          <span className="mono" style={{ fontSize: "0.74rem", color: "#94a3b8" }}>{unit}</span>
        </div>
      </div>
      <div className="mono" style={{ display: "flex", justifyContent: "space-between", fontSize: "0.66rem", color: "#475569", marginTop: 2 }}>
        <span>{min}</span>
        <span title={`warning from ${warnAt}`}>trip {dangerAt}</span>
        <span>{max}</span>
      </div>
    </div>
  );
}

const gaugeCard = {
  backgroundColor: "rgba(5, 18, 25, 0.85)",
  border: "1px solid #133847",
  borderRadius: "10px",
  padding: "12px 16px",
  backdropFilter: "blur(6px)",
};

const gaugeCenter = {
  position: "absolute",
  top: "52%",
  left: "50%",
  transform: "translate(-50%, -50%)",
  display: "flex",
  flexDirection: "column",
  alignItems: "center",
};

const LEVEL = {
  ok: { bg: "rgba(6, 78, 59, 0.65)", border: "#10b981", color: "#6ee7b7", dot: "#34d399" },
  warn: { bg: "rgba(120, 53, 15, 0.65)", border: "#f59e0b", color: "#fcd34d", dot: "#fbbf24" },
  bad: { bg: "rgba(127, 29, 29, 0.65)", border: "#ef4444", color: "#fca5a5", dot: "#f87171" },
  off: { bg: "rgba(30, 41, 59, 0.65)", border: "#475569", color: "#94a3b8", dot: "#64748b" },
};

/* Status pill with a glowing dot. level: ok | warn | bad | off */
export function Pill({ level = "off", children }) {
  const c = LEVEL[level] || LEVEL.off;
  return (
    <span className="mono" style={{
      display: "inline-flex", alignItems: "center", gap: "7px", padding: "6px 12px", borderRadius: "6px",
      fontSize: "0.74rem", fontWeight: 700, backgroundColor: c.bg, border: `1px solid ${c.border}`, color: c.color,
    }}>
      <span style={{ width: 8, height: 8, borderRadius: "50%", backgroundColor: c.dot, boxShadow: `0 0 8px ${c.dot}` }} />
      {children}
    </span>
  );
}

/* Small badge used for ML / baseline status. */
export function Badge({ status }) {
  const lvl = status === "OK" ? "ok" : status === "WARNING" ? "warn" : status ? "bad" : "off";
  const c = LEVEL[lvl];
  return (
    <span className="mono" style={{
      padding: "3px 9px", borderRadius: "4px", fontSize: "0.72rem", fontWeight: 700,
      border: `1px solid ${c.border}`, backgroundColor: c.bg, color: c.color,
    }}>
      {status || "—"}
    </span>
  );
}
