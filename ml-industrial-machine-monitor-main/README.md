# ML-Driven Industrial Machinery Monitoring System

A low-cost condition-monitoring and collision-detection system for an industrial-style
6-DOF robotic arm, built on an **ARM Cortex-M4 (STM32F446RE)** microcontroller, an
**ESP32** running an on-device machine-learning model, and **ROS 2 Jazzy** for control,
3D visualisation and data logging.

Hobby/industrial servos give no feedback about the load they are under. This project
watches the arm's **supply current** (plus vibration, temperature and humidity) and
learns what "normal" looks like for every pose and speed. When the arm pushes against
something it shouldn't, the measured current departs from the learned expectation and
the system raises a **WARNING** or **COLLISION** and can stop the machine automatically.

![Live monitoring on the laptop: IMU/vibration, servo current, temperature/humidity, RViz model and joint sliders](docs/images/ros_live_monitoring.png)

---

## System architecture

```
 Laptop — ROS 2 Jazzy
 (RViz 3D model, joint sliders, live graphs, CSV logging, ML training)
                │ USB (ST-LINK virtual COM, 115200)
                ▼
 STM32 Nucleo-F446RE (ARM Cortex-M4)  ──I2C──►  PCA9685 PWM driver ──► 6 servos
   • ACS712 current sensor  (PA0, ADC, 50 Hz)
   • MPU6050 IMU / vibration (I2C1, PB8/PB9)
   • DHT11 temperature + humidity (PA1)
   • Hard-limit collision reflex (in firmware)
                │ USART6 (PC6/PC7), 115200, 3.3 V
                ▼
 ESP32 (MicroPython)
   • Learned expected-current model → anomaly score
   • Wi-Fi hotspot "ARM-MONITOR" → web dashboard at http://192.168.4.1
   • STOP / RESUME / auto-stop, manual + automatic arm control
```

Full wiring: open [`docs/wiring_map.html`](docs/wiring_map.html) in a browser.

## How it works

### 1. Sensing and control — STM32 firmware (`firmware/stm32`)
- Receives joint targets from ROS (`<b,s,e,wp,wr,c>`) or from the ESP32 and drives the
  six servos through the PCA9685 with motion smoothing.
- Samples the ACS712 at 50 Hz, auto-zeroes it at boot, reads the MPU6050 and DHT11.
- **Layer 1 — reflex:** if current stays above **1.5 A for 60 ms**, the arm backs off 8°
  and holds (`estop = 2`). Runs in firmware, so it works even if everything else fails.
- Streams telemetry at 10 Hz on both USB and USART6:
  ```
  $LOG,<ms>,<amps>,<vib>,<temp>,<humid>,<a0>,<a1>,<a2>,<a3>,<a4>,<a5>,<estop>
  ```
  and accepts `$CMD,HALT`, `$CMD,RESUME` and `$CFG,THRESH,<amps>`.

### 2. ML anomaly detection — ESP32 (`esp32/device`)
- **Layer 2 — learned model:** a ridge linear regression predicts the current the arm
  *should* draw from its pose and joint speeds. Features (`features.py`) are the six
  joint speeds plus sin/cos of the shoulder, elbow and shoulder+elbow angles, which
  capture the gravity load for each pose.
- `residual = measured − expected`, smoothed and divided by the training noise σ gives
  an **anomaly score**. Score ≥ 4σ → WARNING, ≥ 7σ → COLLISION. With auto-stop on,
  3 COLLISION samples in a row send `$CMD,HALT`.
- This catches **soft collisions that never reach the fixed 1.5 A limit**, because the
  threshold adapts to what the arm is doing at that moment.
- Pure-math inference (no TensorFlow), so it runs in MicroPython in real time.
- Web dashboard (`www/index.html`, no internet needed): live current vs. ML-expected
  chart, score, status, joint bars, vibration, temperature/humidity, event log,
  STOP/RESUME, auto-stop switch, and Manual (sliders) / Automate (random safe poses)
  modes.

### 3. ROS 2 integration and training data — laptop (`ros2_ws`)
- `serial_bridge.py` links ROS and the STM32, publishes `/arm/current`,
  `/arm/vibration`, `/arm/imu`, `/arm/temperature`, `/arm/humidity`, `/arm/estop`,
  `/arm/collision`, `/arm/servo_angles`, `/arm/joint_states_measured`, accepts
  `/arm/command` (`HALT`, `RESUME`, `THRESH 1.2`), and writes CSV logs.
- RViz shows the URDF model; in web mode it mirrors the real arm's pose.
- Live plots: `current_plot.py`, `imu_plot.py`, `env_plot.py`.
- `arm.sh` is a one-command launcher: `arm`, `arm web`, `arm sim`, `arm stop`, `arm status`.

### 4. Training pipeline (`esp32/tools`)
1. Run the arm normally with logging on → CSV in `~/robot_ws/arm_logs`.
2. `python3 train_model.py ~/robot_ws/arm_logs [--test collisions.csv]` — skips dead-sensor
   logs, drops E-stop rows and outliers, fits the model, reports R², σ, false-alarm rate
   and (with `--test`) ML vs. fixed-limit vs. STM32 detection counts. Writes `device/model.json`.
3. `retrain_and_upload.sh` trains and uploads the model to the ESP32 in one step.

## Results / outcome

- Complete working pipeline on real hardware: ROS 2 → STM32 → servos, telemetry →
  ESP32 ML → Wi-Fi dashboard, and web control of the arm from a phone.
- Two-layer safety: an always-on firmware reflex for hard collisions plus an adaptive
  ML detector for soft ones.
- Deployed model (`esp32/device/model.json`): trained on **44,519 real samples**,
  **R² = 0.75**, residual σ = 0.02 A, **false-alarm rate 0.24 %** on normal data.
- Replaying a real 14-minute run ([`data/sample_run_20261123.csv`](data/sample_run_20261123.csv))
  through the same detector code: WARNING on 0.29 % of samples, COLLISION on 0.06 %,
  while the fixed 1.5 A limit never triggers — short current spikes of ~0.18 A are
  visible to the ML score but invisible to a fixed threshold.

![Measured vs. ML-expected current and anomaly score on a real run](docs/images/results.png)

Reproduce the figure: `cd esp32/tools && python3 plot_results.py ../../data/sample_run_20261123.csv ../../docs/images/results.png`

**Limitations / next steps:** the current model was trained mostly on light-load data, so
its expected-current curve is still coarse; retraining after longer Automate runs is
expected to tighten it. Planned extensions: per-joint current sensing (INA219), a URDF
gravity model, IMU fusion, and a controlled collision benchmark (force, latency,
false-alarm rate).

## Repository layout

| Path | Contents |
|---|---|
| `firmware/stm32/` | STM32CubeIDE project (`Core/Src/main.c` is the application), HAL drivers, `.ioc`, prebuilt `ARMsimu.bin` |
| `esp32/device/` | MicroPython code for the ESP32 (detector, UART link, web server, dashboard, model) |
| `esp32/tools/` | Training, simulation-log generator, result plotting, upload helpers |
| `ros2_ws/src/arm_description/` | ROS 2 package: URDF, launch, RViz config, serial bridge, live plots |
| `ros2_ws/arm.sh` | One-command launcher |
| `data/` | A sample real telemetry log |
| `docs/` | Wiring map, serial protocol / ESP32 spec, build notes, images |

## Hardware

STM32 Nucleo-F446RE · ESP32-WROOM · PCA9685 16-ch PWM driver · MG995 / SG90 servos ·
ACS712-05B current sensor · MPU6050 (GY-521) · DHT11 · buck converter · 2× 18650 cells ·
3D-printed 6-DOF arm.

## Getting started

**STM32:** import `firmware/stm32` into STM32CubeIDE 1.16 and build, or flash
`ARMsimu.bin`. Do **not** press "Generate Code" on the `.ioc` — custom code in `main.c`
lives outside the USER CODE blocks and would be erased.

**ESP32:** flash MicroPython (v1.20+), then
```bash
cd esp32/device
mpremote connect /dev/ttyUSB0 fs mkdir www
mpremote connect /dev/ttyUSB0 cp boot.py main.py config.py compat.py features.py \
    anomaly.py state.py stm32_link.py sim.py web.py model.json : + cp www/index.html :www/index.html + reset
```
Set `SIMULATE = True` in `config.py` to try the dashboard without the STM32. Join Wi-Fi
`ARM-MONITOR` and open http://192.168.4.1.

**ROS 2 (Jazzy):**
```bash
cp -r ros2_ws/src/arm_description ~/robot_ws/src/
cd ~/robot_ws && colcon build && source install/setup.bash
ros2 launch arm_description display.launch.py use_hardware:=true plots:=true log_dir:=~/robot_ws/arm_logs
```
or use `ros2_ws/arm.sh`.
