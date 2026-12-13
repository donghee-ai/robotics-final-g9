"""Compare /clock with the ground-truth stamp (world.current_time) over time: does /clock stall? args: seconds [period]"""
import sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseStamped
rclpy.init(); n = rclpy.create_node("probe_clock"); st = {"clock": None, "gt": None, "nclock": 0, "ngt": 0}
def on_clock(m): st["clock"] = m.clock.sec + m.clock.nanosec * 1e-9; st["nclock"] += 1
def on_gt(m): st["gt"] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; st["ngt"] += 1
n.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
n.create_subscription(PoseStamped, "/sim/ground_truth/duckie_pose", on_gt, 10)
dur, per = float(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
t0 = nxt = time.time()
while time.time() - t0 < dur:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() >= nxt:
        nxt += per
        print(f"wall {time.time()-t0:6.1f}  clock {st['clock']}  gt {st['gt']}  msgs clock {st['nclock']} gt {st['ngt']}", flush=True)
