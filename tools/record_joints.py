"""Record /so101/joint_command, /so101/joint_states and /so101/mode (wall time) to CSV for <seconds>.
usage: python3 tools/record_joints.py <out.csv> <seconds>"""
import csv, sys, time
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
rclpy.init(); n = rclpy.create_node("record_joints"); rows = []
def rec(kind):
    def cb(m):
        if isinstance(m, String):
            rows.append([time.time(), kind, m.data] + [""] * 6)
        else:
            d = dict(zip(m.name, m.position))
            rows.append([time.time(), kind, ""] + [d.get(j, "") for j in J])
    return cb
n.create_subscription(JointState, "/so101/joint_command", rec("cmd"), 50)
n.create_subscription(JointState, "/so101/joint_states", rec("state"), 50)
n.create_subscription(String, "/so101/mode", rec("mode"), 10)
t0 = time.time()
while time.time() - t0 < float(sys.argv[2]):
    rclpy.spin_once(n, timeout_sec=0.05)
with open(sys.argv[1], "w", newline="") as f:
    w = csv.writer(f); w.writerow(["wall", "kind", "mode"] + J); w.writerows(rows)
print("rows", len(rows))
