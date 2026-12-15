# Collision detection ("ML") for the ESP32.
#
# Two detectors run side by side on every sample:
#   1. Baseline: fixed current limit (config.FIXED_LIMIT_A). The "old method".
#   2. Learned model (model.json): predicts the current the arm SHOULD draw
#      from its pose and joint speeds (linear regression trained on the laptop
#      with tools/train_model.py). Residual = measured - expected. A residual
#      far above normal noise (in units of sigma) means the arm is pushing
#      against something.
# If model.json is missing or untrained, the baseline decides the status.
import json

import config
from features import joint_speeds, make_features, FEATURE_NAMES


def _load_model(path):
    try:
        with open(path) as f:
            m = json.load(f)
    except (OSError, ValueError):
        return None
    if not m.get("trained"):
        return None
    if list(m.get("features", [])) != list(FEATURE_NAMES):
        print("model.json features do not match features.py: retrain")
        return None
    if len(m.get("weights", [])) != len(FEATURE_NAMES):
        return None
    return m


class Detector:
    def __init__(self, model_path=config.MODEL_PATH):
        self.model = _load_model(model_path)
        self.prev_angles = None
        self.prev_ms = None
        self.resid_ema = 0.0
        self.over = 0             # consecutive COLLISION samples

    def model_name(self):
        if self.model is None:
            return "Baseline (fixed %.2f A)" % config.FIXED_LIMIT_A
        return "Linear model v%d (%d samples, R2 %.2f)" % (
            self.model.get("version", 1), self.model.get("n_train", 0),
            self.model.get("r2", 0.0))

    def update(self, s):
        """s: dict with ms, amps, vib, temp, humid, angles[6], estop.

        Returns a dict: score, status ('OK' | 'WARNING' | 'COLLISION'),
        expected (A or None), residual, baseline status, consecutive count."""
        ms, amps, angles = s["ms"], s["amps"], s["angles"]

        # STM32 reset (ms went backwards): forget the previous sample
        if self.prev_ms is not None and ms < self.prev_ms:
            self.prev_angles = None
        dt = 0 if self.prev_ms is None else ms - self.prev_ms
        speeds = joint_speeds(self.prev_angles, angles, dt)
        self.prev_angles = angles
        self.prev_ms = ms

        # 1. Baseline
        lim = config.FIXED_LIMIT_A
        if amps > lim:
            base = "COLLISION"
        elif amps > lim * config.FIXED_WARN_FRACTION:
            base = "WARNING"
        else:
            base = "OK"

        # 2. Learned model
        expected = None
        residual = 0.0
        if s["estop"] == 1:
            # Servos are limp: the expected-current model does not apply
            self.resid_ema = 0.0
            score, status = 0.0, "OK"
        elif self.model is not None:
            w = self.model["weights"]
            x = make_features(angles, speeds)
            expected = 0.0
            for i in range(len(w)):
                expected += w[i] * x[i]
            if expected < 0.0:
                expected = 0.0
            residual = amps - expected
            a = self.model.get("ema_alpha", 0.5)
            self.resid_ema += a * (residual - self.resid_ema)
            score = self.resid_ema / self.model["sigma"]
            if score >= self.model["collision_z"]:
                status = "COLLISION"
            elif score >= self.model["warn_z"]:
                status = "WARNING"
            else:
                status = "OK"
        else:
            score = amps / lim
            status = base

        self.over = self.over + 1 if status == "COLLISION" else 0

        return {
            "score": score,
            "status": status,
            "expected": expected,
            "residual": residual,
            "baseline": base,
            "over": self.over,
        }
