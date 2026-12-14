"""R4 end-to-end latency: sit between the leader sender and so101_teleop, log every leader packet, forward it unchanged.

  leader_direct_udp.py --udp-port 9871  ->  udp_tap.py (9871 -> 9870)  ->  so101_teleop
usage: python3 tools/udp_tap.py <out.csv> <seconds> [listen_port=9871] [forward_port=9870]
SIGUSR1 ends the log window early (writes the csv) and keeps forwarding (tools/omen_r4.sh measure uses it).
csv: wall (receive time), t (leader read time in the packet), seq, then the leader values (deg, gripper 0..100).
Forwarding adds well under 1 ms on the same machine. tools/analyze_r4.py <joints.csv> --leader <out.csv> uses it.
"""
import csv
import json
import signal
import socket
import sys
import time

J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
out, dur = sys.argv[1], float(sys.argv[2])
lport = int(sys.argv[3]) if len(sys.argv) > 3 else 9871
fport = int(sys.argv[4]) if len(sys.argv) > 4 else 9870
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("127.0.0.1", lport))
rx.settimeout(0.1)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rows, t_end = [], time.time() + dur
signal.signal(signal.SIGUSR1, lambda *_: globals().update(t_end=0))  # SIGUSR1: end the log window now, keep forwarding
print(f"tap UDP {lport} -> {fport} for {dur:.0f} s", flush=True)
while True:  # keep forwarding after the log window so teleop never loses the stream
    try:
        data, _ = rx.recvfrom(4096)
    except socket.timeout:
        data = None
    now = time.time()
    if data:
        tx.sendto(data, ("127.0.0.1", fport))
        if now < t_end:
            try:
                p = json.loads(data)
                rows.append([now, p["t"], p["seq"]] + [p["pos"][j] for j in J])
            except (ValueError, KeyError):
                pass
    if now >= t_end and rows is not None:
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["wall", "t", "seq"] + J)
            w.writerows(rows)
        print("rows", len(rows), flush=True)
        rows = None
