#!/usr/bin/env bash
# R4 leader path test without hardware: fake Feetech bus (pty) -> leader_direct_udp.py -> UDP receiver.
# usage: tests/test_leader_direct.sh  (checks rate and that every joint swings by the expected amount)
set -e
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
FAKE_SEG=1.2 python3 tools/fake_servo_bus.py "$tmp/leader" tests/leader_calib_example.json 12 "$tmp/truth.csv" > "$tmp/bus.log" 2>&1 &
bus=$!
sleep 1
python3 - "$tmp/rx.jsonl" <<'EOF' &
import socket, sys, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", 9871)); s.settimeout(3)
out = open(sys.argv[1], "w"); t = time.time()
while time.time() - t < 9:
    try:
        d, _ = s.recvfrom(4096); out.write(d.decode() + "\n")
    except socket.timeout:
        break
EOF
rx=$!
sleep 0.3
timeout 9 python3 tools/leader_direct_udp.py --port "$tmp/leader" --calib tests/leader_calib_example.json --udp-port 9871 --print-raw || true
wait $rx; kill $bus 2>/dev/null || true
python3 - "$tmp/rx.jsonl" <<'EOF'
import json, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
rate = len(rows) / (rows[-1]["t"] - rows[0]["t"])
print("packets", len(rows), "rate %.1f Hz" % rate)
ok = rate > 45
for j in ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]:
    v = [r["pos"][j] for r in rows]
    lo, hi = min(v), max(v)
    want = (10, 90) if j == "gripper" else (-25, 25)
    good = abs(lo - want[0]) < 1.5 and abs(hi - want[1]) < 1.5
    ok &= good
    print(f"{j:14s} min {lo:6.1f} max {hi:6.1f}  expected {want}  {'OK' if good else 'FAIL'}")
print("RESULT", "PASS" if ok else "FAIL")
EOF
rm -rf "$tmp"
