import { useCallback, useEffect, useRef, useState } from "react";

// Talks to the Node-RED flow ("Arm HTTP API" tab). Same routes and JSON as the
// ESP32's own web server, so nothing here depends on how the data travels
// (STM32 -> UART -> ESP32 -> MQTT -> Node-RED).
//
//   GET  /api/data?since=N   snapshot + chart points with seq > N
//   POST /api/halt | /api/resume | /api/autostop?on=1|0 | /api/mode?m=manual|auto
//   POST /api/move?a=b,s,e,wp,wr,c   (409 "switch to manual first" in Automate)
//
// URLs are relative: in dev, Vite proxies /api to Node-RED (vite.config.js);
// when the build is served by Node-RED itself it is the same origin anyway.

const POLL_MS = 250;      // 4 polls/s, like the original page
const RETRY_MS = 1000;
const TIMEOUT_MS = 3000;
export const WINDOW = 300; // samples shown in the scopes (300 at 10 Hz = 30 s)

export function useArm() {
  const [snap, setSnap] = useState(null);       // last /api/data reply
  const [online, setOnline] = useState(false);  // Node-RED reachable
  const [trace, setTrace] = useState([]);       // [{seq, amps, exp}] 10 Hz, from "recent"
  const [vibTrace, setVibTrace] = useState([]); // [{seq, v}] one per poll
  const [speeds, setSpeeds] = useState([0, 0, 0, 0, 0, 0]); // deg/s, from angle changes
  const [localLog, setLocalLog] = useState([]); // [{t, type, msg}] errors seen by this browser

  const seqRef = useRef(0);
  const prevRef = useRef(null);  // {seq, angles}
  const kickRef = useRef(() => {});

  const log = useCallback((type, msg) => {
    setLocalLog((prev) => [{ t: Date.now(), type, msg }, ...prev].slice(0, 30));
  }, []);

  useEffect(() => {
    let stop = false;
    let timer = null;
    let fails = 0;
    let busy = false;

    const poll = async () => {
      if (busy) return;
      busy = true;
      clearTimeout(timer);
      const ac = new AbortController();
      const to = setTimeout(() => ac.abort(), TIMEOUT_MS);
      try {
        const r = await fetch(`/api/data?since=${seqRef.current}`, { cache: "no-store", signal: ac.signal });
        if (!r.ok) throw new Error(`HTTP ${r.status}`);
        const d = await r.json();
        if (stop) return;

        if (d.seq < seqRef.current) {
          // Node-RED restarted (its seq starts again at 0): reload the history
          seqRef.current = 0;
          prevRef.current = null;
          setTrace([]);
          setVibTrace([]);
          busy = false;
          timer = setTimeout(poll, 0);
          return;
        }

        const fresh = d.seq !== seqRef.current;
        seqRef.current = d.seq;

        if (d.recent && d.recent.length) {
          const pts = d.recent.map((p) => ({ seq: p[0], amps: p[1], exp: p[2] }));
          setTrace((prev) => [...prev, ...pts].filter((p) => p.seq > d.seq - WINDOW));
        }
        if (fresh && d.sample) {
          const s = d.sample;
          setVibTrace((prev) => [...prev, { seq: d.seq, v: s.vib }].filter((p) => p.seq > d.seq - WINDOW));
          const prev = prevRef.current;
          if (prev && d.seq > prev.seq) {
            const dt = (d.seq - prev.seq) * 0.1; // telemetry is 10 Hz
            setSpeeds(s.angles.map((a, i) => Math.abs(a - prev.angles[i]) / dt));
          }
          prevRef.current = { seq: d.seq, angles: s.angles };
        } else if (!fresh) {
          setSpeeds((sp) => (sp.some((v) => v > 0) ? [0, 0, 0, 0, 0, 0] : sp));
        }

        setSnap(d);
        setOnline(true);
        fails = 0;
      } catch {
        if (stop) return;
        fails += 1;
        if (fails >= 3) setOnline(false);
      } finally {
        clearTimeout(to);
        busy = false;
      }
      if (!stop) timer = setTimeout(poll, fails ? RETRY_MS : POLL_MS);
    };

    kickRef.current = () => {
      if (!stop && !busy) poll();
    };
    poll();
    return () => {
      stop = true;
      clearTimeout(timer);
    };
  }, []);

  // ---- commands -----------------------------------------------------------
  const post = useCallback(
    async (path) => {
      try {
        const r = await fetch(path, { method: "POST" });
        if (!r.ok) {
          const text = (await r.text()).trim();
          log("ERR", `${path.split("?")[0]} refused: ${text || "HTTP " + r.status}`);
          return false;
        }
        setTimeout(() => kickRef.current(), 60); // show the result right away
        return true;
      } catch {
        log("ERR", `Node-RED not reachable (${path.split("?")[0]})`);
        return false;
      }
    },
    [log],
  );

  const halt = useCallback(() => post("/api/halt"), [post]);
  const resume = useCallback(() => post("/api/resume"), [post]);
  const setAutostop = useCallback((on) => post(`/api/autostop?on=${on ? 1 : 0}`), [post]);
  const setMode = useCallback((m) => post(`/api/mode?m=${m}`), [post]);
  const move = useCallback((a) => post(`/api/move?a=${a.map((v) => Math.round(v)).join(",")}`), [post]);
  const clearTrace = useCallback(() => {
    setTrace([]);
    setVibTrace([]);
  }, []);

  return { snap, online, trace, vibTrace, speeds, localLog, log, halt, resume, setAutostop, setMode, move, clearTrace };
}
