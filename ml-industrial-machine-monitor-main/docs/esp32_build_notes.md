# ESP32 Arm Monitor: Context Capsule

> **For the next Claude session:** this is the complete brief for the ESP32 part
> of the project. The code is already written and tested on the laptop
> (simulation mode). Your job is to **flash/upload it to the ESP32, train the
> ML model on real data, upload the model, and get it working with the real
> STM32.** Read this whole file first. The user (the project owner, now doing
> the ESP32 part too) has a **Monday 2026-11-23 submission deadline**, so
> prefer getting things working over redesigning them.

## 1. Project in one paragraph

6-servo 3D-printed robotic arm for a college project: **low-cost collision
detection for hobby servos using current sensing**. Hobby servos have no
feedback, so an ACS712 current sensor on the servo supply detects when the arm
pushes against something. Two layers:

1. **STM32 reflex (done, in firmware):** current > 1.5 A for 60 ms → arm backs
   off 8° and holds (telemetry `estop` = 2).
2. **ESP32 ML (this part):** a learned model predicts the current the arm
   *should* draw for its pose and speed; a big residual means a collision. It
   catches soft collisions that stay under the fixed 1.5 A limit. Shown live on
   a Wi-Fi dashboard, with optional auto-stop.

```
Laptop (ROS 2 Jazzy: sliders, RViz, CSV logging) ── USB ──┐
                                                          ▼
                     STM32 Nucleo-F446RE ──I2C──► PCA9685 ──► 6 servos
                     reads ACS712 (PA0), MPU6050, DHT11 (PA1)
                          │ USART6, 115200 baud, 3.3 V
                          ▼
                     ESP32 (MicroPython)  ◄── THIS PART
                     Wi-Fi hotspot ARM-MONITOR → http://192.168.4.1
```

## 2. Where things are

| What | Path |
|---|---|
| ESP32 code (upload this folder's contents) | `~/STM32CubeIDE/workspace_1.16.1/ARMsimu/esp32/device/` |
| ML training script (runs on laptop) | `.../ARMsimu/esp32/tools/train_model.py` |
| Fake-log generator (pipeline testing only) | `.../ARMsimu/esp32/tools/make_sim_log.py` |
| STM32 firmware | `.../ARMsimu/Core/Src/main.c` (STM32CubeIDE project `ARMsimu`) |
| ROS 2 package | `~/robot_ws/src/arm_description` (`serial_bridge.py`) |
| Training logs (CSV) | `~/robot_ws/arm_logs/` |
| Older ESP32 spec (protocol details) | `.../ARMsimu/ESP32_CONTEXT.md` |

**Never press "Generate Code" in STM32CubeIDE**: custom code in `main.c`
lives outside the USER CODE blocks and would be wiped.

## 3. The ESP32 runs MicroPython

- The board must have **MicroPython firmware** (v1.20 or newer, for
  `asyncio`). Check: `mpremote connect /dev/ttyUSB0 exec "import sys; print(sys.implementation)"`.
  A board at `/dev/ttyUSB0` was seen on the laptop on 2026-11-22, probably the ESP32.
- If it has no MicroPython: download the ESP32_GENERIC `.bin` from
  micropython.org/download/ESP32_GENERIC, then
  `esptool.py --chip esp32 --port /dev/ttyUSB0 erase_flash` and
  `esptool.py --chip esp32 --port /dev/ttyUSB0 write_flash -z 0x1000 <file>.bin`.
  Ask the user before erasing the board.
- Tools are not installed yet: `pip install --user mpremote esptool`
  (or `pipx install mpremote`). The user may need to be in the `dialout` group
  for `/dev/ttyUSB0`.
- Thonny also works (the user knows it), but mpremote is scriptable.

### Upload the code

```bash
cd ~/STM32CubeIDE/workspace_1.16.1/ARMsimu/esp32/device
mpremote connect /dev/ttyUSB0 fs mkdir www
mpremote connect /dev/ttyUSB0 cp boot.py main.py config.py compat.py features.py \
    anomaly.py state.py stm32_link.py sim.py web.py model.json : + cp www/index.html :www/index.html + reset
```

Watch the boot output with `mpremote connect /dev/ttyUSB0 repl`; Ctrl-C stops
main.py and Ctrl-D soft-resets. Expected lines: `Wi-Fi hotspot 'ARM-MONITOR' up`,
`UART2 rx=GPIO16 tx=GPIO17`, `Detector: ...`, `HTTP server on port 80`.

**The code has only been run on CPython (laptop), not yet on a real ESP32.**
It was written for MicroPython (no f-strings needed, no `random.gauss`, no
`str.partition`, `asyncio` streams), but watch the first boot for errors and
fix them in place.

## 4. ESP32 program structure (`device/`)

| File | Role |
|---|---|
| `boot.py` | Empty on purpose |
| `main.py` | Starts the Wi-Fi AP, detector, UART link, web server; restarts on crash. Contains the **auto-stop** rule |
| `config.py` | All settings: `SIMULATE`, UART pins, SSID/password, `FIXED_LIMIT_A`, `AUTOSTOP_*` |
| `compat.py` | `ticks_ms`, `asyncio` import, so the code also runs on CPython |
| `stm32_link.py` | Non-blocking UART reader, `$LOG` parser, `send_halt()` / `send_resume()`; uses `sim.py` when `SIMULATE` |
| `sim.py` | Fake STM32 (moving joints, soft + hard collisions, the firmware's reflex) |
| `features.py` | Feature extraction **shared with the training script**: joint speeds plus sin/cos of the shoulder/elbow pose |
| `anomaly.py` | `Detector.update(sample)`: baseline fixed limit + learned linear model → `score`, `status` (OK / WARNING / COLLISION), `expected`, `residual` |
| `state.py` | Latest sample, 300-sample history ring (30 s), event log |
| `web.py` | Async HTTP server and JSON API |
| `www/index.html` | The dashboard: one file, no CDN (the hotspot has no internet), canvas chart |
| `model.json` | Model weights. **Ships as an untrained placeholder** → the dashboard falls back to the baseline until you upload a trained one |

### Dashboard (http://192.168.4.1, polls `/api/data?since=<seq>` 4×/s)

- Link pill: "STM32 connected" / "no data from STM32" / "SIMULATION"
- Arm state banner: RUNNING / E-STOP / COLLISION (STM32), with a big **STOP** and a **RESUME** (with confirm) button
- Current, vibration, temperature, humidity
- **Live chart, last 30 s:** measured current (blue), **ML expected current** (purple), fixed limit (red dashed)
- **ML panel:** status badge, score (σ), expected current, residual, baseline status, model name/R², **auto-stop switch** (off by default)
- Six joint-angle bars, and an event log (collisions, stops, ML warnings)

API: `GET /api/data?since=N`, `GET /api/history`, `POST /api/halt`,
`POST /api/resume`, `POST /api/autostop?on=1|0`.

No earlier dashboard design or report file was found on the laptop (searched
2026-11-22). This dashboard was built from the spec in `ESP32_CONTEXT.md`. If
the user's report shows a different layout, ask them for a screenshot and adapt
`www/index.html`.

## 5. Serial protocol (fixed; matches the STM32 firmware)

UART 115200 8N1, ASCII lines ending `\n`.

STM32 → ESP32, 10 Hz:
```
$LOG,<ms>,<amps>,<vib>,<temp>,<humid>,<a0>,<a1>,<a2>,<a3>,<a4>,<a5>,<estop>
```
- angles in degrees, order base, shoulder, elbow, wrist pitch, wrist roll, claw (commanded, not measured)
- `estop`: **0** running, **1** emergency stop (servos limp), **2** STM32 collision reflex (backed off, holding)

ESP32 → STM32: `$CMD,HALT\n` (limp stop) and `$CMD,RESUME\n` (clears both
estop 1 and 2). Auto-stop never sends HALT while `estop` = 2, because holding is
safer than going limp.

## 6. Wiring ESP32 ⇄ STM32 (3 wires)

| ESP32 | STM32 Nucleo | Notes |
|---|---|---|
| GPIO16 (RX) | **PC6** = USART6 TX (CN10 pin 4) | STM32 → ESP32 data |
| GPIO17 (TX) | **PC7** = USART6 RX (CN10 pin 19, Arduino **D9**) | ESP32 → STM32 commands |
| GND | GND | **Required** |

Both are 3.3 V, so no level shifter is needed. Power the ESP32 from its own USB,
not from the servo supply. On an ESP32-WROVER, GPIO16/17 are taken by PSRAM:
change the pins in `config.py`. As soon as these 3 wires are connected and the
STM32 runs, the dashboard should show "STM32 connected" and live values.

## 7. Training the ML model (the core contribution)

The model is ridge linear regression: **expected current = w · features(pose,
joint speeds)**. The residual (measured − expected), smoothed, divided by the
noise σ from training, gives a **score**. WARNING ≥ 4σ, COLLISION ≥ 7σ (tunable
in `model.json`). Pure-math inference on the ESP32, so no TensorFlow Lite.

Steps (needs the ACS712 wired and the STM32 working, as in section 8):

1. **Record normal data** (nothing in the arm's way). On the laptop:
   `arm log`, or launch with `log_dir:=~/robot_ws/arm_logs`. Move all joints
   with the sliders through their full range at different speeds for **5–10
   minutes**. The more poses, the better.
2. **Record a collision test run** (separate file): block joints by hand or
   with a soft object, softly and hard, about 10 times. Rename it to e.g.
   `~/robot_ws/arm_logs/test_collisions.csv`.
3. **Train:**
   ```bash
   cd ~/STM32CubeIDE/workspace_1.16.1/ARMsimu/esp32/tools
   python3 train_model.py ~/robot_ws/arm_logs --test ~/robot_ws/arm_logs/test_collisions.csv
   ```
   It skips dead-sensor logs automatically (e.g. the old 19 Nov log stuck at 4.37 A),
   prints R², σ, the false-alarm rate, and **ML vs fixed-limit vs STM32 detection
   counts**. Use those numbers in the report. It writes `device/model.json`.
4. **Upload the model:** `mpremote connect /dev/ttyUSB0 cp ../device/model.json :model.json + reset`.
   The dashboard then shows "Linear model v1 (…)" and the purple expected-current line.
5. Tune: too many false alarms → raise `--collision-z`; missed soft hits → lower it.

Pipeline check without hardware (results are fake, **never ship this model**):
```bash
python3 make_sim_log.py /tmp/simlogs --seconds 400
python3 make_sim_log.py /tmp/simlogs --seconds 600 --collisions --seed 7
python3 train_model.py /tmp/simlogs/sim_normal.csv --test /tmp/simlogs/sim_collisions.csv --out /tmp/simlogs/model.json
```
On 2026-11-22 this gave R² 0.95; 23 injected collisions (12 soft, 11 hard).
The ML caught 23, the fixed 1.5 A limit 12, the STM32 reflex 10. Simulated, so
not a result to report.

If you change `features.py`, retrain, and upload both `features.py` and `model.json`.

## 8. Status as of 2026-11-22

| Part | Status |
|---|---|
| ROS 2 → STM32 → servos | Working. One MG995 has stripped gears and is being replaced |
| ACS712 | User has **ELC-05B** (185 mV/A, used) and ELC-20A (spare; its pin order is GND-OUT-VCC, unlike the 05B's VCC-OUT-GND). Being soldered: in series with the servo + supply, OUT **straight to PA0 with no resistors**. This needs the current direction that makes OUT fall below 2.5 V (checked with a multimeter, otherwise swap the screw wires) |
| STM32 firmware | Auto-zero at boot, 50 Hz current sampling, collision reflex, `$CFG,THRESH,x` runtime threshold. **Built, not yet flashed/tested** |
| ROS bridge | Publishes `/arm/current`, `/arm/collision`, `/arm/estop`; `/arm/command` (String: RESUME, HALT, THRESH 1.2) |
| ESP32 code | Written; tested on laptop CPython in simulation (API, dashboard, ML, auto-stop). **Not yet on the real ESP32** |
| MPU6050 / DHT11 | Owned, not wired yet (MPU: SDA PB9, SCL PB8; DHT11 DATA PA1) |
| Also owned | HC-SR04 ultrasonic, HC-SR501 PIR (optional extras, not in the report) |

## 9. Checklist for the new session

1. Install `mpremote`, then check that the ESP32 runs MicroPython (section 3).
2. Upload with `SIMULATE = True` first. Join Wi-Fi `ARM-MONITOR` (password
   `armmonitor123`) and open http://192.168.4.1. Check that the chart moves and
   that STOP/RESUME/auto-stop work.
3. Set `SIMULATE = False`, re-upload `config.py`, and wire section 6. The
   dashboard should show "STM32 connected" and real values.
4. Move a ROS slider: the joint bar moves. Press STOP: the servos go limp and
   the state shows E-STOP. Press RESUME.
5. Record logs, train, upload `model.json` (section 7).
6. Demo: block the arm softly. The ML panel shows COLLISION while the fixed limit
   says OK. With auto-stop on, it sends STOP. Hard block: the STM32 reflex
   (COLLISION (STM32)).

## 10. Status 2026-11-23 (on real hardware)

- ESP32 (WROOM, /dev/ttyUSB0) runs MicroPython v1.29.0 with `device/`; main.py autostarts at power-on.
  The original Arduino sketch is backed up at `~/esp32_backup/esp32_arduino_backup_2026-11-22.bin`.
- Wiring that works: ESP32 **RX2**(GPIO16) ← PC6 (CN10 pin 4), **TX2**(GPIO17) → **D9**/PC7, GND. Not RX0/TX0, not PA2/PA3.
- **Protocol extension (approved by the user):** USART6 now also accepts the ROS joint command `<b,s,e,wp,wr,c>`
  (main.c, `esp_cmd_buf`/`esp_cmd_flag`, step 2b). `$LOG` and `$CMD` are unchanged.
- Dashboard: Manual (sliders) / Automate (random safe poses) modes, charts for current/ML, joints, vibration, temp/humidity.
- Robustness: Wi-Fi starts once; supervised tasks; machine.reset on fatal errors; errors go to `crash.log`
  (http://192.168.4.1/crash.log); 3 s socket timeouts; DNS captive portal (the page opens by itself).
- With real data flowing, mpremote can't break in: use `tools/stop_main.py`, then `mpremote ... resume ...`.
- Laptop: `arm` = RViz + sliders + graphs + CSV logging; `arm web` = the same without sliders (the web dashboard controls the arm).
- Retrain: `tools/retrain_and_upload.sh`. The current model: R² 0.75, trained on mostly idle data. Retrain after an Automate run.
- RViz in `arm web`: serial_bridge publishes `/arm/joint_states_measured` (the real pose from $LOG, URDF names/units);
  in web mode robot_state_publisher is remapped to it (launch arg sliders:=false), so the 3D model mirrors the real arm.
