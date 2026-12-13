"""R4 sender: read the real SO-101 leader with LeRobot 0.7.0 and stream its joints to the sim PC over UDP.
Runs on the machine the leader is plugged into (Jetson, inside the LeRobot environment). No ROS needed there.

usage: python leader_udp_sender.py --port /dev/ttyACM0 --id leader_g9 --host <sim PC IP> [--udp-port 9870] [--hz 50]
packet (JSON): {"t": wall s, "seq": n, "pos": {"shoulder_pan": deg, ..., "wrist_roll": deg, "gripper": 0..100}}
Units are LeRobot's (SOLeader use_degrees=True): conversion to URDF radians is done by the so101_teleop node.
The leader must already be calibrated (lerobot-calibrate, same --id): this script never starts calibration.
"""
import argparse
import json
import socket
import time

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="leader serial port, e.g. /dev/ttyACM0")
    ap.add_argument("--id", required=True, help="calibration id used with lerobot-calibrate, e.g. leader_g9")
    ap.add_argument("--host", required=True, help="IP of the PC running Isaac Sim + so101_teleop")
    ap.add_argument("--udp-port", type=int, default=9870)
    ap.add_argument("--hz", type=float, default=50.0)
    a = ap.parse_args()
    leader = SO101Leader(SO101LeaderConfig(port=a.port, id=a.id))
    leader.connect(calibrate=False)  # calibrate=True would start the interactive calibration on a mismatch
    if not leader.is_calibrated:
        leader.disconnect()
        raise SystemExit(f"leader '{a.id}' is not calibrated: run lerobot-calibrate first")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest, period, seq = (a.host, a.udp_port), 1.0 / a.hz, 0
    print(f"streaming leader '{a.id}' to {dest} at {a.hz} Hz, Ctrl+C to stop", flush=True)
    try:
        while True:
            t0 = time.time()
            pos = {k.removesuffix(".pos"): float(v) for k, v in leader.get_action().items()}
            sock.sendto(json.dumps({"t": t0, "seq": seq, "pos": pos}).encode(), dest)
            seq += 1
            if seq % int(a.hz * 2) == 0:
                print(" ".join(f"{k[:5]} {v:7.1f}" for k, v in pos.items()), flush=True)
            time.sleep(max(0.0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        leader.disconnect()


if __name__ == "__main__":
    main()
