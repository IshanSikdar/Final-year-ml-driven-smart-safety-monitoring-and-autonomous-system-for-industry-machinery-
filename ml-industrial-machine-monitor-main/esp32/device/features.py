# Feature extraction shared by the ESP32 (anomaly.py) and the laptop training
# script (tools/train_model.py). Plain math only, so it runs on MicroPython.
# If you change anything here, retrain and re-upload model.json.
import math

JOINT_NAMES = ("base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "claw")

FEATURE_NAMES = (
    ["bias"]
    + ["speed_" + n for n in JOINT_NAMES]
    + ["cos_shoulder", "sin_shoulder", "cos_elbow", "sin_elbow",
       "cos_sh_el", "sin_sh_el"]
)

# Two samples further apart than this are not treated as consecutive
MAX_DT_MS = 400
DEG = math.pi / 180.0


def joint_speeds(prev_angles, angles, dt_ms):
    """Commanded speed of each joint in deg/s (0 if no usable previous sample)."""
    if prev_angles is None or dt_ms <= 0 or dt_ms > MAX_DT_MS:
        return [0.0] * 6
    k = 1000.0 / dt_ms
    return [abs(angles[i] - prev_angles[i]) * k for i in range(6)]


def make_features(angles, speeds):
    """Feature vector for the expected-current model.

    Speeds (deg/s, scaled by 1/100) model the current a moving joint needs.
    The sin/cos terms of shoulder, elbow and their sum model the gravity load,
    which depends on the arm pose (90 deg = servo centre)."""
    s = (angles[1] - 90.0) * DEG
    e = (angles[2] - 90.0) * DEG
    f = [1.0]
    for v in speeds:
        f.append(v / 100.0)
    f.append(math.cos(s))
    f.append(math.sin(s))
    f.append(math.cos(e))
    f.append(math.sin(e))
    f.append(math.cos(s + e))
    f.append(math.sin(s + e))
    return f
