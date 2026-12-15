import { useRef, useState } from "react";
import { useArm } from "./useArm.js";
import { Badge, Pill, RadialGauge, Scope } from "./components.jsx";
import { styles as S, logTagStyle } from "./styles.js";

// Robotic arm safety console. Data and commands go through the Node-RED flow:
//   STM32 -> UART -> ESP32 (ML, auto-stop, Automate) -> MQTT -> Node-RED -> this page
// All safety logic stays on the ESP32 / STM32. This page only shows the data
// and sends commands, so the arm stays safe if the browser or laptop drops.

const JOINTS = [
  { name: "J0 · BASE", model: "MG995 · PWM_CH0" },
  { name: "J1 · SHOULDER", model: "MG995 · PWM_CH1" },
  { name: "J2 · ELBOW", model: "MG995 · PWM_CH2" },
  { name: "J3 · WRIST P", model: "SG90 · PWM_CH3" },
  { name: "J4 · WRIST R", model: "SG90 · PWM_CH4" },
  { name: "J5 · END CLAW", model: "SG90 · PWM_CH5" },
];
const DEFAULT_RANGES = [[0, 180], [0, 180], [0, 180], [0, 180], [0, 180], [0, 90]];
const DEFAULT_HOME = [90, 90, 90, 90, 90, 0];
// ML thresholds on the ESP32 (model.json): score >= 4 WARNING, >= 7 COLLISION.
// Without a trained model the ESP32 falls back to amps / fixed limit.
const ML_TRAINED = { warn: 4, coll: 7, max: 10, unit: "σ" };
const ML_BASELINE = { warn: 0.8, coll: 1.0, max: 1.5, unit: "× limit" };

const STATE_VIEW = {
  0: {
    icon: "⚡", title: "RUNNING — SERVO BUS ENERGIZED", border: "#10b981", pulse: "",
    bg: "linear-gradient(90deg, rgba(6,78,59,0.5), rgba(4,18,26,0.92))",
    text: (lim) => `STM32 reflex trips at ${lim.toFixed(2)} A for 60 ms · ESP32 ML watches for soft collisions below that.`,
  },
  1: {
    icon: "🛑", title: "E-STOP — PCA9685 PWM OUTPUT DISABLED", border: "#ef4444", pulse: "estop-pulse",
    bg: "linear-gradient(90deg, rgba(127,29,29,0.88), rgba(45,10,15,0.94))",
    text: () => "All 6 servos are limp. The arm may sag under its own weight. Press RESUME when it is clear.",
  },
  2: {
    icon: "⚠️", title: "COLLISION (STM32) — ARM BACKED OFF 8° AND HOLDING", border: "#f59e0b", pulse: "hold-pulse",
    bg: "linear-gradient(90deg, rgba(120,53,15,0.85), rgba(30,18,6,0.94))",
    text: (lim) => `Current went over ${lim.toFixed(2)} A. Clear the obstruction, then press RESUME.`,
  },
  none: {
    icon: "📡", title: "NO TELEMETRY YET", border: "#475569", pulse: "",
    bg: "linear-gradient(90deg, rgba(30,41,59,0.7), rgba(4,18,26,0.92))",
    text: () => "Waiting for the ESP32. Check Mosquitto, the ESP32 Wi-Fi and the Node-RED flow.",
  },
};

function classify(text) {
  if (/ML: WARNING/.test(text)) return "WARN";
  if (/STOP pressed|Emergency|E-STOP|COLLISION|AUTO-STOP|collision|offline|No telemetry|refused|not reachable/i.test(text)) return "IRQ";
  if (/pressed|Mode:|Auto-stop/.test(text)) return "CMD";
  return "SYS";
}

const fmt = (v, d) => (typeof v === "number" && Number.isFinite(v) ? v.toFixed(d) : "—");

export default function App() {
  const arm = useArm();
  const { snap, online, trace, vibTrace, speeds } = arm;
  const now = Date.now();

  const sample = snap?.sample || null;
  const ml = snap?.ml || null;
  const limit = snap?.fixed_limit ?? 1.5;
  const trained = !!snap?.trained;
  // Optimistic UI: show a clicked switch at once; the server value wins after 2 s
  const [opt, setOpt] = useState({}); // {mode: {v, at}, autostop: {v, at}}
  const optVal = (key, server) => {
    const o = opt[key];
    return o && now - o.at < 2000 ? o.v : server;
  };
  const mode = optVal("mode", snap?.mode || "manual");
  const autostop = optVal("autostop", !!snap?.autostop);
  const ranges = snap?.slider_ranges || DEFAULT_RANGES;
  const home = snap?.home || DEFAULT_HOME;
  const lastSeq = snap?.seq || 0;
  const view = sample ? STATE_VIEW[sample.estop] || STATE_VIEW.none : STATE_VIEW.none;
  const thr = trained ? ML_TRAINED : ML_BASELINE;

  // ---- link pills
  let armPill;
  if (!online) armPill = { level: "off", text: "ARM LINK: UNKNOWN" };
  else if (snap?.sim) armPill = { level: "warn", text: "ESP32: SIMULATION (fake data)" };
  else if (snap?.link) armPill = { level: "ok", text: "STM32 → ESP32: LIVE 10 Hz" };
  else if (snap?.age_ms == null) armPill = { level: "warn", text: "ESP32: WAITING" };
  else armPill = { level: "bad", text: `NO DATA FROM ARM (${Math.round(snap.age_ms / 1000)} s)` };

  // ---- joint targets: follow the ESP32's cmd, except while someone drags a slider
  const [draft, setDraft] = useState(null); // {vals, at}
  const moveTimer = useRef(null);
  const pendingMove = useRef(null);
  const serverTargets = (snap?.cmd || sample?.angles || home).map((v) => Math.round(v));
  const useDraft = draft && mode === "manual" && now - draft.at < 3000;
  const targets = useDraft ? draft.vals : serverTargets;

  const queueMove = (vals) => {
    pendingMove.current = vals;
    if (moveTimer.current) return;
    moveTimer.current = setTimeout(() => {
      moveTimer.current = null;
      arm.move(pendingMove.current);
    }, 120);
  };
  const onSlide = (i, v) => {
    const vals = targets.slice();
    vals[i] = v;
    setDraft({ vals, at: Date.now() });
    queueMove(vals);
  };
  const goHome = () => {
    setDraft({ vals: home.slice(), at: Date.now() });
    arm.move(home);
  };

  // ---- commands with the same confirmations as the original page
  const onResume = () => {
    if (window.confirm("Resume the arm? Make sure nothing is in its way.")) arm.resume();
  };
  const onMode = (m) => {
    if (m === mode) return;
    if (m === "auto" && !window.confirm("Start Automate? The arm will move to random poses. Make sure nothing is in its way.")) return;
    setOpt((o) => ({ ...o, mode: { v: m, at: Date.now() } }));
    arm.setMode(m);
  };

  // ---- scopes
  const peak = trace.reduce((m, p) => Math.max(m, p.amps ?? 0, p.exp ?? 0), 0);
  const yMax = Math.ceil(Math.max(limit * 1.25, peak * 1.1, 0.5) * 2) / 2;
  const vibPeak = vibTrace.reduce((m, p) => Math.max(m, p.v ?? 0), 0);
  const vibMax = Math.max(0.05, Math.ceil(vibPeak * 1.25 * 20) / 20);
  const currentSeries = [
    ...(trained ? [{ key: "exp", pts: trace.map((p) => ({ seq: p.seq, v: p.exp })), color: "#a855f7", width: 1.8, opacity: 0.9 }] : []),
    { key: "amps", pts: trace.map((p) => ({ seq: p.seq, v: p.amps })), color: "#06b6d4", width: 2.4 },
  ];

  const exportCSV = () => {
    const rows = trace.map((p) => `${p.seq},${p.amps},${p.exp ?? ""}`).join("\n");
    const blob = new Blob(["seq,amps_A,ml_expected_A\n" + rows], { type: "text/csv" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `arm_current_trace_${Date.now()}.csv`;
    a.click();
    URL.revokeObjectURL(url);
    arm.log("SYS", `Saved ${trace.length} current samples to CSV.`);
  };

  // ---- event log: ESP32 / Node-RED events (shared by every viewer) + this browser's errors
  const [clearedAt, setClearedAt] = useState(0);
  const events = [
    ...(snap?.events || []).map(([ago, text]) => ({ ago, text, type: classify(text) })),
    ...arm.localLog.map((e) => ({ ago: Math.floor((now - e.t) / 1000), text: e.msg, type: e.type })),
  ]
    .filter((e) => now - e.ago * 1000 > clearedAt)   // CLEAR only hides older entries in this browser
    .sort((a, b) => a.ago - b.ago);

  const scorePct = ml ? Math.min(Math.max(ml.score, 0) / thr.max, 1) * 100 : 0;
  const scoreColor = !ml ? "#334155" : ml.status === "COLLISION" ? "#ef4444" : ml.status === "WARNING" ? "#f59e0b" : "#10b981";
  const busy = sample && sample.estop !== 0;

  return (
    <div style={S.fullScreen}>
      {/* Header */}
      <header style={S.header}>
        <div style={S.brand}>
          <div style={S.chipIcon}>
            <span className="mono" style={{ fontSize: "0.75rem", fontWeight: 700, color: "#10b981" }}>MCU</span>
          </div>
          <div>
            <h1 style={S.title}>6-DOF ROBOTIC ARM · SAFETY &amp; TELEMETRY CONSOLE</h1>
            <p className="mono" style={S.subtitle}>
              [STM32F446RE USART6] ──► [ESP32 · ML] ──► [MQTT · MOSQUITTO] ──► [NODE-RED] ──► [THIS PAGE]
            </p>
          </div>
        </div>
        <div style={S.headerRight}>
          <Pill level={online ? "ok" : "bad"}>{online ? "NODE-RED: ONLINE" : "NODE-RED: OFFLINE"}</Pill>
          <Pill level={armPill.level}>{armPill.text}</Pill>
        </div>
      </header>

      {/* State banner + controls */}
      <section className={view.pulse} style={{ ...S.safetyBanner, background: view.bg, borderColor: view.border }}>
        <div style={{ flex: 1, minWidth: "260px" }}>
          <div style={{ display: "flex", alignItems: "center", gap: "10px" }}>
            <span style={{ fontSize: "1.25rem" }}>{view.icon}</span>
            <h2 className="mono" style={{ fontSize: "1.05rem", fontWeight: 700, letterSpacing: "0.02em" }}>{view.title}</h2>
          </div>
          <p style={{ fontSize: "0.82rem", color: "#cbd5e1", marginTop: "3px" }}>{view.text(limit)}</p>
        </div>

        <div style={S.safetyControls}>
          <div>
            <div className="mono" style={S.ctlLabel}>MODE</div>
            <div style={S.seg}>
              {["manual", "auto"].map((m) => (
                <button key={m} className="mono" onClick={() => onMode(m)} disabled={!online}
                  style={{ ...S.segBtn, ...(mode === m ? S.segOn : null) }}>
                  {m === "manual" ? "MANUAL" : "AUTOMATE"}
                </button>
              ))}
            </div>
          </div>

          <label className="mono" style={S.autoStopToggle} title="ESP32 sends HALT after 3 COLLISION samples in a row">
            <input type="checkbox" checked={autostop} disabled={!online}
              onChange={(e) => {
                const on = e.target.checked;
                setOpt((o) => ({ ...o, autostop: { v: on, at: Date.now() } }));
                arm.setAutostop(on);
              }} />
            <span>AUTO-STOP (ML)</span>
          </label>

          <button onClick={arm.halt} className="mono"
            style={{ ...S.actionBtn, backgroundColor: "#dc2626", border: "1px solid #f87171", fontSize: "0.95rem", padding: "11px 20px" }}>
            🛑 STOP
          </button>
          <button onClick={onResume} className="mono" disabled={!online}
            style={{ ...S.actionBtn, backgroundColor: "#059669", border: "1px solid #34d399" }}>
            ▶ RESUME
          </button>
        </div>
      </section>

      {/* Sensor gauges */}
      <section className="gauge-grid">
        <RadialGauge channel="CH1 · ACS712" title="Servo Current" value={sample?.amps} min={0} max={2} unit="A"
          decimals={3} warnAt={+(limit * 0.8).toFixed(2)} dangerAt={limit} accent="#06b6d4" />
        <RadialGauge channel="CH2 · MPU6050" title="Vibration" value={sample?.vib} min={0} max={0.5} unit="g"
          decimals={3} warnAt={0.2} dangerAt={0.35} accent="#f59e0b" />
        <RadialGauge channel="CH3 · DHT11_T" title="Temperature" value={sample?.temp} min={0} max={60} unit="°C"
          decimals={0} warnAt={40} dangerAt={50} accent="#a855f7" />
        <RadialGauge channel="CH4 · DHT11_RH" title="Humidity" value={sample?.humid} min={0} max={100} unit="%"
          decimals={0} warnAt={70} dangerAt={85} accent="#10b981" />
      </section>

      {/* Scope + ML panel */}
      <div className="mid-grid">
        <section style={S.panel}>
          <div style={S.panelHeader}>
            <div>
              <h3 className="mono" style={S.panelTitle}>DSO TRACE // SERVO CURRENT · MEASURED vs ML EXPECTED</h3>
              <div className="mono" style={S.legend}>
                <span><i style={{ ...S.sw, background: "#06b6d4" }} />CH1 measured</span>
                {trained && <span><i style={{ ...S.sw, background: "#a855f7" }} />ML expected</span>}
                <span><i style={{ ...S.sw, background: "#ef4444" }} />STM32 limit {limit.toFixed(2)} A</span>
              </div>
            </div>
            <div style={{ display: "flex", gap: "8px", alignItems: "center" }}>
              <span className="mono" style={S.peakBadge}>I_PEAK: {peak.toFixed(3)} A</span>
              <button onClick={arm.clearTrace} className="mono" style={S.smallBtn}>CLR</button>
              <button onClick={exportCSV} className="mono" style={S.smallBtn} disabled={!trace.length}>CSV_DUMP</button>
            </div>
          </div>
          <Scope series={currentSeries} lastSeq={lastSeq} yMax={yMax} yStep={yMax > 3 ? 1 : 0.5} unit="A" decimals={1}
            height={190} refs={[{ label: "limit", v: limit, color: "#ef4444" }]} />
          <div className="mono" style={{ ...S.legend, marginTop: 10 }}>
            <span><i style={{ ...S.sw, background: "#f59e0b" }} />CH2 vibration (MPU6050)</span>
          </div>
          <Scope series={[{ key: "vib", pts: vibTrace, color: "#f59e0b", width: 1.8 }]} lastSeq={lastSeq}
            yMax={vibMax} yStep={vibMax / 2} unit="g" decimals={2} height={90} />
        </section>

        <section style={S.panel}>
          <div style={S.panelHeader}>
            <h3 className="mono" style={S.panelTitle}>EDGE ML DETECTOR (ESP32)</h3>
            <Badge status={ml?.status} />
          </div>

          <div style={S.mlMetricBox}>
            <div style={{ display: "flex", justifyContent: "space-between", fontSize: "0.82rem" }}>
              <span className="mono" style={{ color: "#94a3b8" }}>ANOMALY SCORE</span>
              <strong className="mono" style={{ color: "#e2f1f8" }}>{fmt(ml?.score, 2)} {thr.unit}</strong>
            </div>
            <div style={S.meterTrack}>
              <div style={{ ...S.meterFill, width: `${scorePct}%`, backgroundColor: scoreColor }} />
              <i style={{ ...S.meterMark, left: `${(thr.warn / thr.max) * 100}%`, background: "#f59e0b" }} />
              <i style={{ ...S.meterMark, left: `${(thr.coll / thr.max) * 100}%`, background: "#ef4444" }} />
            </div>
            <div className="mono" style={{ display: "flex", justifyContent: "space-between", fontSize: "0.66rem", color: "#64748b", marginTop: 4 }}>
              <span>0</span>
              <span>WARN ≥ {thr.warn} · COLLISION ≥ {thr.coll}</span>
              <span>{thr.max}</span>
            </div>
          </div>

          <div style={S.metaList}>
            <div style={S.metaRow}><span className="mono">EXPECTED I</span>
              <strong className="mono" style={{ color: "#c084fc" }}>
                {ml?.expected == null ? (trained ? "— (arm stopped)" : "— (not trained)") : `${ml.expected.toFixed(3)} A`}
              </strong></div>
            <div style={S.metaRow}><span className="mono">MEASURED I</span>
              <strong className="mono" style={{ color: "#67e8f9" }}>{fmt(sample?.amps, 3)} A</strong></div>
            <div style={S.metaRow}><span className="mono">RESIDUAL</span>
              <strong className="mono">{trained && ml ? `${ml.residual >= 0 ? "+" : ""}${ml.residual.toFixed(3)} A` : "—"}</strong></div>
            <div style={S.metaRow}><span className="mono">BASELINE ({limit.toFixed(2)} A FIXED)</span>
              <Badge status={ml?.baseline} /></div>
            <div style={S.metaRow}><span className="mono">AUTO-STOP</span>
              <strong className="mono" style={{ color: autostop ? "#34d399" : "#94a3b8" }}>
                {autostop ? "ARMED (3× COLLISION → HALT)" : "OFF"}
              </strong></div>
            <div style={S.metaRow}><span className="mono">DATA AGE · BAD UART LINES</span>
              <strong className="mono">{snap?.age_ms == null ? "—" : `${snap.age_ms} ms`} · {snap?.bad_lines ?? "—"}</strong></div>
            <div className="mono" style={{ fontSize: "0.7rem", color: "#64748b", marginTop: 2 }}>MODEL: {snap?.model || "—"}</div>
          </div>
        </section>
      </div>

      {/* Joints + event log */}
      <div className="bottom-grid">
        <section style={S.panel}>
          <div style={S.panelHeader}>
            <div>
              <h3 className="mono" style={S.panelTitle}>
                JOINTS · {mode === "auto" ? "AUTOMATE (random safe poses)" : "MANUAL CONTROL"}
              </h3>
              <span className="mono" style={{ fontSize: "0.72rem", color: "#64748b" }}>
                {mode === "auto"
                  ? "Sliders follow the ESP32's targets. Switch to MANUAL to move the arm yourself."
                  : "Bar = real angle, slider = target. Run ROS as \"arm web\" or its sliders override these."}
              </span>
            </div>
            <button onClick={goHome} className="mono" style={S.smallBtn} disabled={mode !== "manual" || !online}>
              HOME POSE
            </button>
          </div>

          <div className="joints-grid">
            {JOINTS.map((j, i) => {
              const angle = sample?.angles?.[i];
              const [lo, hi] = ranges[i] || [0, 180];
              const speed = speeds[i] || 0;
              const moving = speed > 0.5;
              return (
                <div key={j.name} style={S.jointCard}>
                  <div style={{ display: "flex", justifyContent: "space-between", gap: 6 }}>
                    <div>
                      <div className="mono" style={{ fontWeight: 700, fontSize: "0.86rem", color: "#e2f1f8" }}>{j.name}</div>
                      <div className="mono" style={{ fontSize: "0.7rem", color: "#10b981" }}>{j.model}</div>
                    </div>
                    <div style={{ textAlign: "right" }}>
                      <div className="mono" style={{ fontSize: "1.15rem", fontWeight: 700, color: "#06b6d4" }}>{fmt(angle, 1)}°</div>
                      <div className="mono" style={{ fontSize: "0.7rem", color: moving ? "#34d399" : "#64748b" }}>
                        {moving ? `SLEW ${speed.toFixed(0)}°/s` : "HOLD"}
                      </div>
                    </div>
                  </div>
                  <div style={S.jointTrack}>
                    <div style={{ ...S.jointFill, width: `${Math.min(Math.max(((angle ?? 0) / 180) * 100, 0), 100)}%` }} />
                    <i style={{ ...S.targetMark, left: `${Math.min(Math.max((targets[i] / 180) * 100, 0), 100)}%` }} />
                  </div>
                  <div style={{ display: "flex", alignItems: "center", gap: 8, marginTop: 8 }}>
                    <input type="range" min={lo} max={hi} step="1" value={targets[i]} style={{ flex: 1 }}
                      disabled={mode !== "manual" || !online} aria-label={`${j.name} target`}
                      onChange={(e) => onSlide(i, parseInt(e.target.value, 10))} />
                    <span className="mono" style={{ fontSize: "0.74rem", color: "#94a3b8", width: 42, textAlign: "right" }}>
                      {targets[i]}°
                    </span>
                  </div>
                </div>
              );
            })}
          </div>
        </section>

        <section style={S.panel}>
          <div style={S.panelHeader}>
            <h3 className="mono" style={S.panelTitle}>EVENT LOG</h3>
            <button onClick={() => setClearedAt(Date.now())} className="mono" style={S.smallBtn}>CLEAR</button>
          </div>
          <div style={S.logBox}>
            {events.length === 0 ? (
              <div className="mono" style={{ color: "#64748b", fontSize: "0.8rem" }}>-- NO EVENTS --</div>
            ) : (
              events.map((e, idx) => (
                <div key={idx} style={S.logItem}>
                  <span className="mono" style={{ color: "#64748b", fontSize: "0.72rem", minWidth: 52 }}>{e.ago}s ago</span>
                  <span className="mono" style={logTagStyle(e.type)}>{e.type}</span>
                  <span className="mono" style={{ fontSize: "0.76rem", color: "#cbd5e1" }}>{e.text}</span>
                </div>
              ))
            )}
          </div>
        </section>
      </div>

      {busy && mode === "auto" && (
        <div className="mono" style={S.footNote}>Automate is paused while the arm is stopped or holding. Press RESUME to continue.</div>
      )}
    </div>
  );
}
