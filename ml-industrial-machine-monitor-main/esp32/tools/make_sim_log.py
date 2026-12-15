#!/usr/bin/env python3
"""Write fake ROS-style CSV logs from the simulator, to test the training
pipeline without the arm. NOT real data: never train the final model on it.

    python3 make_sim_log.py out_dir [--seconds 300] [--collisions]
"""
import argparse
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "device"))
from features import JOINT_NAMES  # noqa: E402
from sim import SimSTM32  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir")
    ap.add_argument("--seconds", type=int, default=300)
    ap.add_argument("--collisions", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    name = "sim_%s.csv" % ("collisions" if a.collisions else "normal")
    path = os.path.join(a.out_dir, name)
    sim = SimSTM32(seed=a.seed, collisions=a.collisions)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_time_s", "mcu_ms", "current_a", "vibration_g", "temp_c", "humidity_pct"]
                   + ["angle_%s_deg" % n for n in JOINT_NAMES]
                   + ["cmd_%s_deg" % n for n in JOINT_NAMES] + ["estop"])
        for _ in range(a.seconds * 10):
            p = sim.step().strip().split(",")[1:]
            w.writerow([0] + p[:11] + ["nan"] * 6 + [p[11]])
    print("wrote %s (%d collisions injected: %d soft, %d hard)" % (
        path, sim.hits_injected, (sim.hits_injected + 1) // 2, sim.hits_injected // 2))


if __name__ == "__main__":
    main()
