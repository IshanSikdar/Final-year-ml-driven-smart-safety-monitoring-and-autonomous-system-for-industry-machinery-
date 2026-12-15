#!/usr/bin/env python3
"""Train the ESP32 expected-current model from ROS 2 CSV logs.

The model predicts how much current the arm SHOULD draw from its pose and
joint speeds (ridge linear regression on the features in
device/features.py). On the ESP32, a measured current far above this
prediction means a collision.

Usage:
    python3 train_model.py                       # all CSVs in ~/robot_ws/arm_logs
    python3 train_model.py logs/normal_*.csv     # specific files
    python3 train_model.py --test logs/hits.csv  # also check collision runs

Train ONLY on normal runs (nothing in the arm's way). Put runs where you
deliberately block the arm in --test files, to measure detection.

Writes device/model.json. Upload it to the ESP32 and reset it.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "device"))
from features import FEATURE_NAMES, JOINT_NAMES, joint_speeds, make_features  # noqa: E402

ANGLE_COLS = ["angle_%s_deg" % n for n in JOINT_NAMES]


def load_csv(path):
    """Return a list of (ms, amps, angles, estop) rows sorted by mcu_ms."""
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                ms = int(r["mcu_ms"])
                amps = float(r["current_a"])
                angles = [float(r[c]) for c in ANGLE_COLS]
                estop = int(float(r.get("estop", 0)))
            except (KeyError, ValueError, TypeError):
                continue
            if math.isnan(amps) or any(math.isnan(a) for a in angles):
                continue
            rows.append((ms, amps, angles, estop))
    return rows


def build(rows):
    """Features X, target y and estop flags, using the same code as the ESP32."""
    X, y, est = [], [], []
    prev_a, prev_ms = None, None
    for ms, amps, angles, estop in rows:
        if prev_ms is not None and ms < prev_ms:
            prev_a = None                      # STM32 reset
        dt = 0 if prev_ms is None else ms - prev_ms
        sp = joint_speeds(prev_a, angles, dt)
        X.append(make_features(angles, sp))
        y.append(amps)
        est.append(estop)
        prev_a, prev_ms = angles, ms
    return np.array(X), np.array(y), np.array(est)


def ridge(X, y, lam):
    reg = lam * np.eye(X.shape[1])
    reg[0, 0] = 0.0                            # don't shrink the bias
    return np.linalg.solve(X.T @ X + reg, X.T @ y)


def ema_scores(resid, alpha, sigma):
    out, e = np.zeros_like(resid), 0.0
    for i, r in enumerate(resid):
        e += alpha * (r - e)
        out[i] = e / sigma
    return out


def episodes(flags, gap=10):
    """Count separate events: runs of True split by >= gap False samples (1 s)."""
    n, quiet = 0, gap
    for f in flags:
        if f:
            if quiet >= gap:
                n += 1
            quiet = 0
        else:
            quiet += 1
    return n


def expand(paths):
    out = []
    for p in paths:
        p = os.path.expanduser(p)
        out += sorted(glob.glob(os.path.join(p, "*.csv"))) if os.path.isdir(p) else sorted(glob.glob(p))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*", default=["~/robot_ws/arm_logs"])
    ap.add_argument("--test", nargs="*", default=[], help="CSV runs with deliberate collisions")
    ap.add_argument("--out", default=os.path.join(HERE, "..", "device", "model.json"))
    ap.add_argument("--lam", type=float, default=0.01, help="ridge strength")
    ap.add_argument("--warn-z", type=float, default=4.0)
    ap.add_argument("--collision-z", type=float, default=7.0)
    ap.add_argument("--alpha", type=float, default=0.5, help="residual smoothing")
    ap.add_argument("--min-rows", type=int, default=300)
    a = ap.parse_args()

    files = [f for f in expand(a.logs) if f not in expand(a.test)]
    Xs, ys = [], []
    for f in files:
        rows = load_csv(f)
        if len(rows) < 20:
            print("skip %s: only %d rows" % (os.path.basename(f), len(rows)))
            continue
        X, y, est = build(rows)
        if np.ptp(y) < 0.1:
            print("skip %s: current stays at %.2f A (range < 0.1 A) - sensor not "
                  "connected, or the arm never moved?" % (os.path.basename(f), np.mean(y)))
            continue
        keep = est == 0                        # only normal running
        keep[0] = False
        Xs.append(X[keep])
        ys.append(y[keep])
        print("use  %s: %d rows" % (os.path.basename(f), keep.sum()))
    if not Xs:
        sys.exit("No usable logs. Record some with: arm log  (or log_dir:=~/robot_ws/arm_logs)")
    X, y = np.vstack(Xs), np.concatenate(ys)
    if len(y) < a.min_rows:
        sys.exit("Only %d usable rows; record at least %d (~%d s of moving the arm)."
                 % (len(y), a.min_rows, a.min_rows // 10))

    # Fit, drop outliers (accidental bumps), refit
    w = ridge(X, y, a.lam)
    r = y - X @ w
    mad = 1.4826 * np.median(np.abs(r - np.median(r)))
    inl = np.abs(r) < 4 * max(mad, 1e-3)
    w = ridge(X[inl], y[inl], a.lam)
    r = y - X @ w
    sigma = max(1.4826 * np.median(np.abs(r - np.median(r))), 0.02)
    r2 = 1 - np.var(r[inl]) / max(np.var(y[inl]), 1e-9)

    z = ema_scores(r, a.alpha, sigma)
    fp_warn = np.mean(z >= a.warn_z) * 100
    fp_col = np.mean(z >= a.collision_z) * 100

    print("\nTrained on %d samples (%d outliers dropped)" % (len(y), (~inl).sum()))
    print("R2 = %.3f   residual sigma = %.3f A" % (r2, sigma))
    print("False alarms on training data: WARNING %.2f %%, COLLISION %.2f %%" % (fp_warn, fp_col))
    for n, v in zip(FEATURE_NAMES, w):
        print("  %-14s %+.4f" % (n, v))

    for f in expand(a.test):
        rows = load_csv(f)
        if not rows:
            continue
        Xt, yt, et = build(rows)
        zt = ema_scores(yt - Xt @ w, a.alpha, sigma)
        print("\nTest %s (%d s):" % (os.path.basename(f), len(yt) // 10))
        print("  ML model       : %d collision events" % episodes(zt >= a.collision_z))
        print("  Fixed 1.5 A    : %d collision events" % episodes(yt > 1.5))
        print("  STM32 reflexes : %d (estop = 2 in the log)" % episodes(et == 2))

    model = {
        "trained": True,
        "version": 1,
        "created": time.strftime("%Y-%m-%d %H:%M"),
        "features": list(FEATURE_NAMES),
        "weights": [round(float(v), 6) for v in w],
        "sigma": round(float(sigma), 5),
        "warn_z": a.warn_z,
        "collision_z": a.collision_z,
        "ema_alpha": a.alpha,
        "n_train": int(len(y)),
        "r2": round(float(r2), 4),
        "false_alarm_pct": round(float(fp_col), 3),
    }
    out = os.path.abspath(a.out)
    with open(out, "w") as f:
        json.dump(model, f, indent=1)
    print("\nWrote %s" % out)
    print("Upload:  mpremote connect /dev/ttyUSB0 cp %s :model.json + reset" % out)


if __name__ == "__main__":
    main()
