#!/usr/bin/env python3
"""Replay a logged run through the ESP32 detector and plot the result.

    python3 plot_results.py ../../data/sample_run_20261123.csv ../../docs/images/results.png
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DEV = os.path.join(HERE, "..", "device")
sys.path.insert(0, DEV)
from train_model import load_csv  # noqa: E402
from anomaly import Detector  # noqa: E402

src, out = sys.argv[1], sys.argv[2]
rows = load_csv(src)
det = Detector(os.path.join(DEV, "model.json"))
t, meas, exp, score, status = [], [], [], [], []
t0 = rows[0][0]
for ms, amps, angles, estop in rows:
    r = det.update({"ms": ms, "amps": amps, "vib": 0, "temp": 0, "humid": 0,
                    "angles": angles, "estop": estop})
    t.append((ms - t0) / 1000.0)
    meas.append(amps)
    exp.append(r["expected"] if r["expected"] is not None else float("nan"))
    score.append(r["score"])
    status.append(r["status"])

fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
a1.plot(t, meas, lw=0.8, label="Measured current (ACS712)")
a1.plot(t, exp, lw=0.8, label="ML expected current")
a1.axhline(1.5, ls="--", c="r", lw=1, label="Fixed limit 1.5 A")
a1.set_ylabel("Current (A)")
a1.legend(loc="upper right")
a1.set_title("Real arm run: measured vs. ML-expected servo current")
a2.plot(t, score, lw=0.8, c="tab:purple", label="Anomaly score (sigma)")
a2.axhline(4, ls=":", c="orange", label="WARNING 4 sigma")
a2.axhline(7, ls="--", c="r", label="COLLISION 7 sigma")
a2.set_ylabel("Score")
a2.set_xlabel("Time (s)")
a2.legend(loc="upper right")
fig.tight_layout()
fig.savefig(out, dpi=110)
n = len(status)
print("samples", n, "WARNING %.2f%%" % (100 * status.count("WARNING") / n),
      "COLLISION %.2f%%" % (100 * status.count("COLLISION") / n))
