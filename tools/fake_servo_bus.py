"""Feetech bus emulator on a pseudo-terminal: answers Present_Position reads for servo IDs 1..6 with a slow motion
pattern, so tools/leader_direct_udp.py can be tested end to end without the real leader.

usage: python3 tools/fake_servo_bus.py <link path> <calib.json> <seconds> [csv]
  creates <link path> -> /dev/pts/N; each joint swings +-25 deg (gripper 10..90 %) around its range middle, one at a time
  csv: t, raw value per joint (ground truth for the test)
"""
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from leader_direct_udp import ADDR_PRESENT_POSITION, INST_READ, JOINTS, MAX_RES, checksum  # noqa: E402

link, cal_path, dur = sys.argv[1], sys.argv[2], float(sys.argv[3])
csv = open(sys.argv[4], "w") if len(sys.argv) > 4 else None
cal = json.load(open(cal_path))
by_id = {cal[j]["id"]: j for j in JOINTS}
master, slave = os.openpty()
if os.path.lexists(link):
    os.remove(link)
os.symlink(os.ttyname(slave), link)
os.set_blocking(master, False)
t0 = time.time()
SEG = float(os.environ.get("FAKE_SEG", 3.0))  # s per joint


def raw_at(j, t):
    lo, hi = cal[j]["range_min"], cal[j]["range_max"]
    k = JOINTS.index(j)
    phase = t / SEG
    active = int(phase) % len(JOINTS) == k
    s = math.sin(2 * math.pi * (phase % 1.0)) if active else 0.0
    if j == "gripper":
        return int(round(lo + (hi - lo) * (0.5 + 0.4 * s)))
    return int(round((lo + hi) / 2 + s * 25.0 * MAX_RES / 360.0))


print("FAKE_BUS_READY", os.ttyname(slave), flush=True)
buf, next_log = b"", 0.0
while time.time() - t0 < dur:
    try:
        buf += os.read(master, 256)
    except BlockingIOError:
        time.sleep(0.0003)
    while True:
        i = buf.find(b"\xff\xff")
        if i == -1 or len(buf) < i + 8:
            break
        sid, ln, inst, addr, n, chk = buf[i + 2:i + 8]
        buf = buf[i + 8:]
        if inst != INST_READ or addr != ADDR_PRESENT_POSITION or n != 2 or chk != checksum([sid, ln, inst, addr, n]):
            continue
        if sid not in by_id:
            continue  # no servo with this id: no reply
        v = raw_at(by_id[sid], time.time() - t0)
        body = [sid, 4, 0, v & 0xFF, (v >> 8) & 0xFF]
        os.write(master, bytes([0xFF, 0xFF] + body + [checksum(body)]))
    t = time.time() - t0
    if csv and t >= next_log:
        csv.write("%.3f," % t + ",".join(str(raw_at(j, t)) for j in JOINTS) + "\n")
        next_log = t + 0.02
os.remove(link)
