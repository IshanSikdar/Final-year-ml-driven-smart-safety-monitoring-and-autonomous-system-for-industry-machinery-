#!/usr/bin/env bash
# Retrain the ML model on every real log in ~/robot_ws/arm_logs and upload it.
# Logs where the arm never moved or the sensor was dead are skipped
# automatically; rows in E-stop / collision hold (estop 1/2) are not used
# for training. Optional: pass a collision test CSV to get detection counts.
#   ./retrain_and_upload.sh                       # train + upload
#   ./retrain_and_upload.sh ~/robot_ws/arm_logs/test_collisions.csv
set -e
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:$PATH"
LOGS=~/robot_ws/arm_logs
if [ -n "$1" ]; then
  python3 train_model.py "$LOGS" --test "$1"
else
  python3 train_model.py "$LOGS"
fi
python3 stop_main.py
mpremote connect /dev/ttyUSB0 resume cp ../device/model.json :model.json + reset
echo "Uploaded. Refresh the dashboard: the ML panel shows the new model."
