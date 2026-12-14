"""R4 sender without LeRobot: read the SO-101 leader (Feetech STS3215 bus) straight from USB on the Isaac Sim PC
and stream the same UDP packets as tools/leader_udp_sender.py to so101_teleop.

Use when the leader is plugged into the sim PC itself (FAQ Q8) instead of the Jetson. Standard library only
(termios), so it runs in any Python 3 without installing pyserial or LeRobot.

usage: python3 tools/leader_direct_udp.py --port /dev/ttyACM0 --calib leader_g9.json [--host 127.0.0.1] [--hz 50]
  --calib  LeRobot calibration file of the leader, copied from the Jetson:
           ~/.cache/huggingface/lerobot/calibration/teleoperators/so101_leader/<id>.json
           (without it the range middle is assumed to be 2047, the raw value LeRobot's homing writes at the middle pose:
           expect a few degrees of zero error -> use --calib for the R4 check)
Units match LeRobot 0.7.0 SOLeader(use_degrees=True): body (raw - mid) * 360 / 4095 deg, gripper 0..100 over its range.
The homing offset is stored in the servo EEPROM by lerobot-calibrate, so Present_Position already includes it.
"""
import argparse
import json
import os
import socket
import termios
import time

BODY = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINTS = BODY + ["gripper"]
ADDR_PRESENT_POSITION, MAX_RES = 56, 4095
INST_READ = 0x02


def checksum(body):
    return (~sum(body)) & 0xFF


def read_packet(sid, addr, length):
    body = [sid, 4, INST_READ, addr, length]  # LEN = number of params (2) + 2
    return bytes([0xFF, 0xFF] + body + [checksum(body)])


def parse_status(buf, sid, length):
    """Return the data bytes of the first valid status packet from servo `sid` in buf, or None."""
    i = buf.find(b"\xff\xff")
    while i != -1 and i + 5 <= len(buf):
        if buf[i + 2] == sid:
            n = buf[i + 3]
            end = i + 4 + n
            if end <= len(buf) and n == length + 2:
                pkt = buf[i + 2:end]  # id len err data... chk
                if checksum(pkt[:-1]) == pkt[-1]:
                    return pkt[3:-1]
        i = buf.find(b"\xff\xff", i + 1)
    return None


def decode_position(data):
    raw = data[0] | (data[1] << 8)
    return -(raw & 0x7FFF) if raw & 0x8000 else raw  # sign-magnitude bit 15 (never set in the calibrated range)


def to_lerobot(raw, cal):
    """raw positions {joint: int} -> LeRobot units {joint: deg | 0..100} (lerobot MotorsBus._normalize)."""
    out = {}
    for j in BODY:
        lo, hi = cal[j]["range_min"], cal[j]["range_max"]
        out[j] = (raw[j] - (lo + hi) / 2) * 360.0 / MAX_RES
    lo, hi = cal["gripper"]["range_min"], cal["gripper"]["range_max"]
    g = (min(hi, max(lo, raw["gripper"])) - lo) / (hi - lo) * 100.0
    out["gripper"] = 100.0 - g if cal["gripper"].get("drive_mode", 0) else g
    return out


class Bus:
    def __init__(self, port, baud=1_000_000):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            a = termios.tcgetattr(self.fd)
            speed = getattr(termios, f"B{baud}")
            a[0] = 0                                                       # iflag: raw
            a[1] = 0                                                       # oflag
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL           # cflag: 8N1
            a[3] = 0                                                       # lflag: no echo, no canonical
            a[4] = a[5] = speed
            a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
            termios.tcsetattr(self.fd, termios.TCSANOW, a)
        except (termios.error, AttributeError):
            pass  # pseudo-terminal used by the bus emulator: speed does not apply
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read_position(self, sid, timeout=0.02):
        os.write(self.fd, read_packet(sid, ADDR_PRESENT_POSITION, 2))
        buf, t_end = b"", time.time() + timeout
        while time.time() < t_end:
            try:
                chunk = os.read(self.fd, 64)
            except BlockingIOError:
                chunk = b""
            if chunk:
                buf += chunk
                data = parse_status(buf, sid, 2)
                if data is not None:
                    return decode_position(data)
            else:
                time.sleep(0.0005)
        return None

    def close(self):
        os.close(self.fd)


def load_calibration(path):
    if not path:
        print("WARNING: no --calib: assuming range middle 2047 and gripper range 2047..3100", flush=True)
        cal = {j: {"id": i + 1, "range_min": 1023, "range_max": 3071} for i, j in enumerate(BODY)}
        cal["gripper"] = {"id": 6, "range_min": 2047, "range_max": 3100, "drive_mode": 0}
        return cal
    with open(path) as f:
        cal = json.load(f)
    missing = [j for j in JOINTS if j not in cal]
    if missing:
        raise SystemExit(f"{path}: missing joints {missing}")
    return cal


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--calib", default="")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--udp-port", type=int, default=9870)
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--print-raw", action="store_true", help="print raw servo values (check the calibration)")
    a = ap.parse_args()
    cal = load_calibration(a.calib)
    bus = Bus(a.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest, period, seq, misses = (a.host, a.udp_port), 1.0 / a.hz, 0, 0
    last = {}
    print(f"leader on {a.port} -> UDP {dest} at {a.hz} Hz, Ctrl+C to stop", flush=True)
    try:
        while True:
            t0 = time.time()
            raw, ok = {}, True
            for j in JOINTS:
                v = bus.read_position(cal[j]["id"])
                if v is None:
                    misses += 1
                    if j not in last:
                        ok = False
                        continue
                    v = last[j]  # one missed reply: reuse the previous value
                raw[j] = last[j] = v
            if ok:
                pos = to_lerobot(raw, cal)
                sock.sendto(json.dumps({"t": t0, "seq": seq, "pos": pos}).encode(), dest)
                seq += 1
                if seq % int(a.hz * 2) == 0:
                    txt = " ".join(f"{k[:5]} {v:7.1f}" for k, v in pos.items())
                    if a.print_raw:
                        txt += "  raw " + " ".join(str(raw[j]) for j in JOINTS)
                    print(txt + (f"  missed {misses}" if misses else ""), flush=True)
            elif seq == 0 and time.time() % 2 < period:
                print("no reply from the leader servos yet (port, power, baud 1M?)", flush=True)
            time.sleep(max(0.0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()


if __name__ == "__main__":
    main()
