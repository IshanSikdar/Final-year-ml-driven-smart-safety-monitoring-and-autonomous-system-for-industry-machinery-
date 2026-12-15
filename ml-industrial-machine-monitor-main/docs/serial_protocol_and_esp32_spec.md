# ESP32 Monitor – Context Capsule

> **Superseded (2026-11-22):** the ESP32 code is now written and lives in
> `esp32/`. Start from `esp32/CONTEXT_CAPSULE.md`. This file stays as the
> original protocol spec.

> **For Claude (or whoever picks this up):** this file is the full brief for the
> ESP32 part of a robotic-arm college project. Another teammate owns the STM32
> firmware and the ROS 2 side. Build only the ESP32 side described here, and
> treat the **serial protocol in section 3 as fixed**. If you think it needs to
> change, say so and ask; don't change it on your own, or the parts won't work
> together.

## 1. The project in short

A 6-servo, 3D-printed robotic arm. The college project is **low-cost collision /
stall detection**: cheap hobby servos can't sense anything, so we watch the
current they draw. If the arm uses much more current than a move normally
needs, it has probably hit something, and the system stops it.

```
 Laptop (ROS 2: sliders, RViz, data logging)
     │ USB serial
     ▼
 STM32 Nucleo-F446RE ──I2C──► PCA9685 ──► 6 servos
     │  reads: current (ACS712), vibration (MPU6050), temp/humidity (DHT11)
     │ UART (3.3 V, 115200 baud)
     ▼
 ESP32 (MicroPython)  ◄── THIS PART
     • its own Wi-Fi hotspot + live web dashboard
     • emergency stop (button on dashboard, and later automatic)
     • collision-detection ("ML") logic
```

The STM32 moves the servos and reads the sensors. The ESP32 **never** drives
servos itself. It only watches the data and can tell the STM32 to stop.

## 2. Wiring: ESP32 ⇄ STM32

| ESP32 | STM32 Nucleo-F446RE | Notes |
|---|---|---|
| GPIO16 (UART2 RX) | **PC6** = USART6 TX (Morpho header CN10, pin 4) | STM32 → ESP32 data |
| GPIO17 (UART2 TX) | **PC7** = USART6 RX (CN10 pin 19, also Arduino **D9**) | ESP32 → STM32 commands |
| GND | GND | **Required.** Without it, garbage or nothing arrives |

- Both chips use 3.3 V logic, so connect them directly. No level shifter.
- TX goes to RX and RX goes to TX (crossed).
- Check the Nucleo header pins against the board's printed labels or ST's
  user manual UM1724 before connecting.
- **ESP32-WROVER boards** use GPIO16/17 for PSRAM. On a WROVER, pick two other
  free pins and change them in `config.py`.
- Power the ESP32 from its own USB. **Do not** power it from the servo supply.

## 3. Serial protocol (fixed contract)

UART settings: **115200 baud, 8 data bits, no parity, 1 stop bit**, ASCII text,
one message per line ending in `\n`.

### 3a. STM32 → ESP32: telemetry, 10 times a second

```
$LOG,<ms>,<amps>,<vib>,<temp>,<humid>,<a0>,<a1>,<a2>,<a3>,<a4>,<a5>,<estop>\n
```

Example:

```
$LOG,51011,0.412,0.030,27,61,90.0,75.5,120.0,90.0,90.0,0.0,0
```

| # | Field | Type | Unit / meaning |
|---|---|---|---|
| 1 | `ms` | int | STM32 uptime in milliseconds (resets when the STM32 resets) |
| 2 | `amps` | float | Servo supply current in amps (ACS712) |
| 3 | `vib` | float | Vibration in g: \|total acceleration − 1 g\| (MPU6050) |
| 4 | `temp` | int | Temperature in °C (DHT11) |
| 5 | `humid` | int | Relative humidity in % (DHT11) |
| 6 | `a0` | float | Base angle, degrees 0–180 (MG995, PCA9685 channel 0) |
| 7 | `a1` | float | Shoulder angle (MG995, ch 1) |
| 8 | `a2` | float | Elbow angle (MG995, ch 2) |
| 9 | `a3` | float | Wrist pitch angle (SG90, ch 3) |
| 10 | `a4` | float | Wrist roll angle (SG90, ch 4) |
| 11 | `a5` | float | Claw angle (SG90, ch 5) |
| 12 | `estop` | 0/1/2 | 0 = running, 1 = emergency stop, 2 = collision detected by current (arm backed off and holds; `$CMD,RESUME` clears it) |

Notes:
- The angles are what the STM32 is **commanding** each servo to right now,
  after its built-in smoothing (max 100°/s per joint). They are **not** measured
  positions, since the servos give no feedback. A joint is "moving" when its
  angle changes from one line to the next.
- On power-up the STM32 puts every joint at 90° and the claw at 0°.
- The same line also goes to the laptop over USB, where ROS 2 logs it to CSV
  files with the same fields. That CSV data is the training data for section 6.
- **Parse defensively.** Skip any line that doesn't start with `$LOG,` or doesn't
  have exactly 12 fields after it. The first line after connecting is often cut
  off. Never crash on a bad line.

### 3b. ESP32 → STM32: commands

| Send exactly | Effect on the STM32 |
|---|---|
| `$CMD,HALT\n` | **Emergency stop.** Turns off the PWM of all 6 servos at once and ignores new movement commands until RESUME. `estop` becomes 1. |
| `$CMD,RESUME\n` | Ends the emergency stop. `estop` becomes 0. Movement commands are accepted again. |

Important behaviour:
- **HALT makes the servos go limp; they don't hold position.** The arm can
  sag or drop under its own weight. The dashboard should say so next to the stop
  button.
- After RESUME, the servos **stay limp** until the next movement command from
  ROS. They don't jump back on their own.
- The STM32's receive buffer holds 31 characters per line. Keep commands exactly
  as shown.
- Never send HALT at ESP32 boot or during setup. Only send it on a button press
  or a real detection.

## 4. Current hardware status (as of 2026-11-19)

Expect these values until the hardware is finished. Don't hard-code around them:

| Sensor | Status | What you'll see |
|---|---|---|
| ACS712 current | Not wired yet | `amps` ≈ 4.3–4.4 constant (noise from an unconnected pin, **not real**) |
| MPU6050 vibration | Not wired yet | `vib` = 0.000 |
| DHT11 temp/humidity | Not answering | `temp` = 0, `humid` = 0 |
| Servos | Being wired now | Angles are correct either way |

Once the ACS712 is wired and calibrated, `amps` becomes real: roughly 0.1–0.5 A
when the arm is idle, and up to a few amps when MG995s move or strain. The current
sensor will measure the **MG995 (heavy joint) supply only**.

## 5. What the ESP32 must do

### 5a. Wi-Fi hotspot
- Access-point mode, no router needed. For example SSID `ARM-MONITOR`, a password
  of at least 8 characters, IP `192.168.4.1`. Put them in `config.py`.
- A phone or laptop joins this Wi-Fi and opens `http://192.168.4.1`.

### 5b. Dashboard (web page served by the ESP32)
- **No internet** when connected to the ESP32's hotspot, so **no CDN libraries**
  (no Chart.js from a URL). Use plain HTML/CSS/JS with charts drawn on
  `<canvas>`, all served from the ESP32.
- Keep it light: the page fetches `GET /api/data` (JSON) 2–5 times a second.
  Don't send the full history every time.
- Show:
  - Current (A), with a live chart of the last ~30 s **(most important)**
  - Vibration, temperature, humidity
  - The 6 joint angles, labelled base / shoulder / elbow / wrist pitch / wrist roll / claw
  - Emergency-stop state, shown big and obvious
  - Link status: "STM32 connected" if a valid line arrived in the last second,
    otherwise "no data"
  - **ML panel (placeholder):** collision score, status (OK / WARNING / COLLISION),
    and whether auto-stop is on
- Buttons:
  - **STOP** (big, red) → sends `$CMD,HALT`
  - **RESUME** → sends `$CMD,RESUME`, with a confirmation dialog
  - **Auto-stop on/off**, which lets the ML part send HALT by itself. **Off by
    default.**

Suggested endpoints:

| Method + path | Returns / does |
|---|---|
| `GET /` | the dashboard HTML |
| `GET /api/data` | latest values + ML output as JSON |
| `GET /api/history` | last ~300 current samples (30 s), loaded once when the page opens |
| `POST /api/halt` | sends HALT |
| `POST /api/resume` | sends RESUME |
| `POST /api/autostop?on=1` | turns automatic stop on or off |

### 5c. Program structure (MicroPython, uploaded with Thonny)

Use `asyncio` (MicroPython's `uasyncio`) so the UART reader, the ML check and the
web server run together without blocking each other:

```
/ (ESP32 filesystem)
├── boot.py          # minimal; leave it almost empty
├── main.py          # starts Wi-Fi AP, then runs the asyncio tasks
├── config.py        # pins, baud, SSID/password, thresholds, SIMULATE flag
├── stm32_link.py    # UART read loop + line parser + send_halt()/send_resume()
├── state.py         # shared latest sample + small ring buffer of history
├── anomaly.py       # the ML / collision-detection part (section 6)
├── web.py           # tiny async HTTP server (asyncio.start_server), routes above
└── www/index.html   # dashboard page (one file: HTML + CSS + JS)
```

Rules:
- Read the UART without blocking (`uart.any()` / an async stream reader) and
  split into lines yourself.
- Keep history in a fixed-size ring buffer (e.g. 300 samples). ESP32 RAM is small,
  so don't grow lists forever.
- Call `gc.collect()` now and then in long-running loops.
- Wrap each task in try/except and log errors, so one bad request doesn't kill
  the whole program.

### 5d. Simulator mode (so you can build without the arm)
Add `SIMULATE = True` in `config.py`. Then `stm32_link.py` generates fake `$LOG`
lines at 10 Hz instead of reading the UART: joints slowly sweeping, current
rising while joints move, and once in a while a fake "collision" (current jumps
and stays high for ~0.5 s while a joint is commanded to move). HALT and RESUME
should flip the fake `estop` field. Build and test the whole dashboard and ML
panel this way, then set `SIMULATE = False` for the real arm.

## 6. The ML / collision-detection part (leave room, start simple)

The interface should stay the same while the logic inside improves:

```python
# anomaly.py
class Detector:
    def update(self, sample):
        """sample: dict with ms, amps, vib, temp, humid, angles[6], estop.
        Returns (score: float, status: str)  # status: 'OK' | 'WARNING' | 'COLLISION'
        """
```

`main.py` calls `update()` for every new sample. If status is `COLLISION` for
several samples in a row (e.g. 3 = 0.3 s) **and** auto-stop is on, it sends
HALT once.

Plan, in stages. Implement stage 1 now and leave hooks for the others:

1. **Fixed threshold (baseline):** COLLISION if `amps > LIMIT_A` (in config).
   Simple, and it's the "old method" the project compares against.
2. **Motion-aware rule:** work out which joints are moving and how fast from the
   angle change between samples. Expected current = idle current + a per-joint
   cost × speed. Score = measured − expected. Flag a collision if the score stays
   above a margin. This catches a joint that is supposed to be still but draws
   current, and ignores heavy but normal moves.
3. **Learned model:** fit the "expected current" model on the laptop (Python,
   e.g. linear regression or a tiny neural net) using the ROS CSV logs, which have
   the same fields plus the commanded angles. Export the weights to
   `model.json` on the ESP32, and have `anomaly.py` load them and compute the
   prediction with plain Python math. Avoid TensorFlow Lite: it needs a custom
   MicroPython firmware build.

Keep every threshold and weight in `config.py` / `model.json`, not in the code,
so they can be tuned without rewriting anything.

## 7. Integration checklist (when both parts meet)

1. ESP32 runs in `SIMULATE = True` and the dashboard works on a phone.
2. Set `SIMULATE = False` and wire as in section 2 (with GND!).
3. The dashboard shows "STM32 connected", and the values update 10× per second.
4. Move a slider in ROS on the laptop. The matching angle changes on the dashboard.
5. Press STOP. `estop` shows 1, and the servos go limp. Press RESUME. `estop` shows 0.
6. Only after the ACS712 is calibrated: turn on auto-stop and test by gently
   blocking a moving joint by hand.

## 8. Contact points

- STM32 firmware: `Core/Src/main.c` in the STM32CubeIDE project `ARMsimu`
  (telemetry is sent in the main loop, and HALT/RESUME are handled in
  `HAL_UART_RxCpltCallback`).
- ROS 2 side: package `arm_description` in `~/robot_ws` (`serial_bridge.py`).
- Any change to the protocol in section 3 must be agreed with the STM32 owner.
