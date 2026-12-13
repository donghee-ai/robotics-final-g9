"""R4 sim test analysis: did the Isaac SO-101 follow the (fake) leader?
usage: python3 tools/analyze_teleop.py <id>   (reads results/<id>_leader.csv and results/<id>_joints.csv)
- expected joint angle = the same leader->URDF mapping as so101_teleop (default signs/offsets)
- tracking error = sim /so101/joint_states vs expected, at the delay that fits best (drive + bridge latency)
- leader pause: /so101/joint_command must stop within the 0.3 s timeout and the arm must hold
"""
import csv
import math
import os
import sys

import numpy as np

J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results")
tid = sys.argv[1]
L = list(csv.DictReader(open(os.path.join(root, f"{tid}_leader.csv"))))
lw = np.array([float(r["wall"]) for r in L])
exp = {j: np.radians(np.array([float(r[j]) for r in L])) for j in J[:5]}
exp["gripper"] = np.radians(-10.0 + 110.0 * np.array([float(r["gripper"]) for r in L]) / 100.0)
rows = list(csv.DictReader(open(os.path.join(root, f"{tid}_joints.csv"))))
st = [r for r in rows if r["kind"] == "state"]
sw = np.array([float(r["wall"]) for r in st])
sq = {j: np.array([float(r[j]) for r in st]) for j in J}
cw = np.array([float(r["wall"]) for r in rows if r["kind"] == "cmd"])
t0 = lw[0]
gap_i = int(np.argmax(np.diff(lw)))                 # the pause = largest gap between leader packets
pause = (lw[gap_i], lw[gap_i + 1])
# samples while streaming, skipping the first 2 s (ramp from the start pose) and 1 s after the pause
use = ((sw > t0 + 2.0) & (sw < pause[0])) | ((sw > pause[1] + 1.0) & (sw < lw[-1]))


def err_at(lag):
    e = {}
    for j in J:
        # leader samples within the pause would interpolate across it: only compare where both sides are streaming
        e[j] = sq[j][use] - np.interp(sw[use] - lag, lw, exp[j])
    return e


lags = np.arange(0.0, 1.0, 0.01)
rms_all = [math.sqrt(np.mean(np.concatenate([v ** 2 for v in err_at(l).values()]))) for l in lags]
best = lags[int(np.argmin(rms_all))]
e = err_at(best)
print(f"{tid}: {int(use.sum())} state samples compared, best-fit delay {best * 1000:.0f} ms")
print("joint           RMS deg   max deg")
for j in J:
    print(f"{j:14s} {math.degrees(math.sqrt(np.mean(e[j] ** 2))):8.2f} {math.degrees(np.max(np.abs(e[j]))):8.2f}")
n_cmd_pause = int(((cw > pause[0] + 0.5) & (cw < pause[1])).sum())
held = (sw > pause[0] + 0.5) & (sw < pause[1])
drift = max(math.degrees(np.ptp(sq[j][held])) for j in J) if held.any() else float("nan")
print(f"leader pause {pause[1] - pause[0]:.1f} s: joint_command msgs after 0.5 s = {n_cmd_pause}, max joint drift while holding = {drift:.2f} deg")
print("mode messages:", [(round(float(r["wall"]) - t0, 1), r["mode"]) for r in rows if r["kind"] == "mode"])
