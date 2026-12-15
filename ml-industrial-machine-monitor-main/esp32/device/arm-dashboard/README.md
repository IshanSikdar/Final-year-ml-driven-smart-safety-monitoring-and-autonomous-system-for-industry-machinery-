# Robotic Arm · Safety & Telemetry Console (React + Vite)

Web dashboard for the ML industrial machine monitor:

```
STM32 -> UART -> ESP32 (ML, auto-stop, Automate) -> MQTT -> Mosquitto -> Node-RED -> this page
this page -> Node-RED /api -> MQTT arm/cmd -> ESP32 -> STM32
```

The page only displays data and sends commands. All safety logic (STM32 reflex,
ESP32 ML detector, auto-stop) runs on the hardware, so the arm stays safe if the
browser, laptop or Wi-Fi drops.

## What it talks to

The Node-RED flow `arm_mqtt_dashboard_flow.json` (tab "Arm HTTP API"). It uses the
same routes and JSON as the ESP32's own web server:

| Route | Use |
|---|---|
| `GET /api/data?since=N` | snapshot + current-chart points with seq > N (polled 4×/s) |
| `POST /api/halt`, `POST /api/resume` | STOP / RESUME |
| `POST /api/autostop?on=1\|0` | ESP32 auto-stop (HALT after 3 ML COLLISION samples) |
| `POST /api/mode?m=manual\|auto` | Manual sliders / Automate (random safe poses) |
| `POST /api/move?a=b,s,e,wp,wr,c` | joint targets; 409 "switch to manual first" in Automate |

All URLs are relative (`/api/...`), so there is no CORS setup.

## Run it (development)

Node.js 20.19+ or 22.12+.

```bash
npm install
npm run dev
```

- Open http://localhost:5173 on the laptop, or http://<laptop-ip>:5173 from a phone on the same Wi-Fi.
- Vite forwards `/api` to Node-RED at http://127.0.0.1:1880. If Node-RED runs on another machine,
  copy `.env.example` to `.env` and set `NODE_RED_URL=http://<node-red-ip>:1880`.
- Allow port 5173 in Windows Firewall if a phone cannot open the page.

## Run it from Node-RED (no Vite server needed)

```bash
npm run build          # makes dist/
```

In Node-RED's `settings.js` (Windows: `C:\Users\<you>\.node-red\settings.js`) set:

```js
httpStatic: [
    { path: 'C:\\path\\to\\arm-dashboard\\dist', root: '/app/' },
],
```

Restart Node-RED and open http://<laptop-ip>:1880/app/ (with the trailing slash).
The Node-RED editor stays at http://<laptop-ip>:1880/ and the classic dashboard at /ui.

## Testing without hardware

Enable the "Fake ESP32 (test only)" tab in Node-RED and Deploy. Its inject buttons fake a
soft collision (ML catches it under 1.5 A) and a hard one (STM32 reflex). Disable the tab
again before the real ESP32 connects.

## Files

- `src/useArm.js` – polling, chart history, commands
- `src/App.jsx` – layout: state banner + controls, gauges, current/vibration scopes, ML panel, joints with sliders, event log
- `src/components.jsx` – `Scope`, `RadialGauge`, `Pill`, `Badge`
- `src/styles.js`, `src/index.css` – styles (responsive grids are in index.css)
