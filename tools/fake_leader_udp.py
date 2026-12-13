"""Sim-only stand-in for leader_udp_sender.py: streams a known leader motion in LeRobot units over UDP, so the R4 path
(UDP -> so101_teleop -> /so101/joint_command -> Isaac) can be tested without the real arm.
Motion: each body joint swings +-amp deg around 0 with its own period, gripper 0..100. A pause in the middle tests the
"leader lost -> hold" behaviour. Also writes what it sent (CSV) for the tracking check.
usage: python3 tools/fake_leader_udp.py <out.csv> [duration_s] [pause_from_s pause_to_s]
"""
import csv
import json
import math
import socket
import sys
import time

BODY = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
out = sys.argv[1]
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
pause = (float(sys.argv[3]), float(sys.argv[4])) if len(sys.argv) > 4 else None
amp = {"shoulder_pan": 30, "shoulder_lift": 25, "elbow_flex": 25, "wrist_flex": 30, "wrist_roll": 45}
per = {"shoulder_pan": 8.0, "shoulder_lift": 10.0, "elbow_flex": 7.0, "wrist_flex": 6.0, "wrist_roll": 9.0}
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
t0, seq = time.time(), 0
with open(out, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["t", "wall"] + BODY + ["gripper"])
    while (t := time.time() - t0) < dur:
        if pause and pause[0] <= t < pause[1]:
            time.sleep(0.02)
            continue
        pos = {j: amp[j] * math.sin(2 * math.pi * t / per[j]) for j in BODY}
        pos["gripper"] = 50 + 50 * math.sin(2 * math.pi * t / 5.0)
        sock.sendto(json.dumps({"t": time.time(), "seq": seq, "pos": pos}).encode(), ("127.0.0.1", 9870))
        w.writerow([round(t, 3), round(time.time(), 3)] + [round(pos[j], 3) for j in BODY + ["gripper"]])
        seq += 1
        time.sleep(0.02)
print("sent", seq, "packets", flush=True)
