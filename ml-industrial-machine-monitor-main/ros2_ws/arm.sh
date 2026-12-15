#!/usr/bin/env bash
# One command to run the robot arm.
#
#   arm          start everything: RViz, sliders, link to the STM32, the
#                current / IMU / temperature graphs, and CSV logging to
#                ~/robot_ws/arm_logs (used to retrain the ESP32 ML model)
#   arm web      same, but WITHOUT the ROS sliders, so the ESP32 web
#                dashboard (Wi-Fi ARM-MONITOR, http://192.168.4.1) controls
#                the arm. The sliders would override the web controls.
#   arm log      same as 'arm' (kept for old habits)
#   arm sim      RViz + sliders only, no board needed
#   arm stop     stop everything that 'arm' started
#   arm status   show whether the board is connected and ROS is running
#
# Installed as ~/.local/bin/arm (a link to this file).

WS="$HOME/robot_ws"
LOG_DIR="$WS/arm_logs"
# Stable name for the Nucleo's USB serial port: stays the same even if the
# board shows up as ttyACM1 instead of ttyACM0 after replugging.
BOARD_GLOB="/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_*-if02"
WAIT_SECONDS=60

# Messages go to stderr so they never mix into captured output like $(find_board)
say()  { printf '\033[1;34m[arm]\033[0m %s\n' "$*" >&2; }
warn() { printf '\033[1;33m[arm]\033[0m %s\n' "$*" >&2; }
fail() { printf '\033[1;31m[arm]\033[0m %s\n' "$*" >&2; exit 1; }

find_board() {
    local p
    for p in $BOARD_GLOB; do
        [ -e "$p" ] && { echo "$p"; return 0; }
    done
    return 1
}

running_pids() {
    # Real ROS programs only: skip shells whose command text merely mentions them
    local pid out=()
    for pid in $(pgrep -f 'ros2 launch arm_description|arm_description/lib/arm_description/serial_bridge|ros2 run arm_description serial_bridge|rviz2 -d .*arm_description|joint_state_publisher_gui|arm_description/lib/arm_description/(current|imu|env)_plot' 2>/dev/null); do
        case "$(cat "/proc/$pid/comm" 2>/dev/null)" in
            bash|sh|zsh|"") ;;
            *) out+=("$pid") ;;
        esac
    done
    echo "${out[*]}"
}

stop_all() {
    local pids
    pids=$(running_pids)
    if [ -z "$pids" ]; then
        say "Nothing from the arm is running."
        return 0
    fi
    say "Stopping the running arm programs..."
    # Ctrl+C first, so the launch shuts its nodes down cleanly
    pkill -INT -f 'ros2 launch arm_description' 2>/dev/null
    for _ in $(seq 1 10); do
        [ -z "$(running_pids)" ] && break
        sleep 0.5
    done
    pids=$(running_pids)
    if [ -n "$pids" ]; then
        # shellcheck disable=SC2086
        kill $pids 2>/dev/null
        sleep 1
        pids=$(running_pids)
        # shellcheck disable=SC2086
        [ -n "$pids" ] && kill -9 $pids 2>/dev/null
    fi
    say "Stopped."
}

source_ros() {
    # ROS setup scripts reference unset variables; don't run them under 'set -u'
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash || fail "ROS 2 Jazzy not found in /opt/ros/jazzy"
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash" || fail "Workspace not built. Run: cd $WS && colcon build --symlink-install"
}

wait_for_board() {
    local port waited=0
    port=$(find_board)
    if [ -z "$port" ]; then
        warn "Board not found. Plug the Nucleo's USB cable into the laptop... (waiting up to ${WAIT_SECONDS} s, Ctrl+C to cancel)"
        while [ -z "$port" ] && [ $waited -lt $WAIT_SECONDS ]; do
            sleep 1
            waited=$((waited + 1))
            port=$(find_board)
        done
        [ -z "$port" ] && fail "No board after ${WAIT_SECONDS} s. Check the USB cable and try again."
        sleep 1  # Let the port settle after plug-in
    fi
    local dev
    dev=$(readlink -f "$port")
    if fuser "$dev" >/dev/null 2>&1; then
        warn "$dev is in use by another program:"
        fuser -v "$dev" 2>&1 | sed 's/^/        /'
        fail "Close that program (e.g. a serial monitor or STM32CubeIDE debug session) and run 'arm' again."
    fi
    echo "$port"
}

status() {
    local port pids
    if port=$(find_board); then
        say "Board:  connected ($(readlink -f "$port"))"
    else
        say "Board:  NOT connected"
    fi
    pids=$(running_pids)
    if [ -n "$pids" ]; then
        say "ROS:    running"
    else
        say "ROS:    not running"
    fi
}

start() {
    local mode="$1" port extra=()

    if [ -n "$(running_pids)" ]; then
        warn "The arm is already running. Restarting it cleanly."
        stop_all
    fi

    source_ros

    if [ "$mode" = "sim" ]; then
        say "Starting RViz and sliders only (no board)."
        exec ros2 launch arm_description display.launch.py use_hardware:=false
    fi

    port=$(wait_for_board) || exit 1
    say "Board found on $(readlink -f "$port")"

    mkdir -p "$LOG_DIR"
    extra+=("log_dir:=$LOG_DIR" "plots:=true")
    say "Recording telemetry to $LOG_DIR"
    if [ "$mode" = "web" ]; then
        extra+=("sliders:=false")
        say "Web mode: no ROS sliders. Control the arm from http://192.168.4.1 (Wi-Fi ARM-MONITOR)."
    fi

    say "Connect the servo batteries now if they aren't already (keep the arm clear: servos jump to the start pose)."
    say "Starting ROS 2. Press Ctrl+C here to stop everything."
    exec ros2 launch arm_description display.launch.py \
        use_hardware:=true port:="$port" "${extra[@]}"
}

case "${1:-start}" in
    start|"")   start normal ;;
    log)        start normal ;;
    web)        start web ;;
    sim)        start sim ;;
    stop)       stop_all ;;
    status)     status ;;
    -h|--help|help)
        sed -n '2,15p' "$(readlink -f "$0")" | sed 's/^# \{0,1\}//' ;;
    *)          fail "Unknown option '$1'. Use: arm | arm web | arm sim | arm stop | arm status" ;;
esac
