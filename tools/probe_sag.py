"""Hold one joint command and compare it with /so101/joint_states (gravity sag check). args: deg values for 6 joints"""
import math, sys, time
import rclpy
from sensor_msgs.msg import JointState
J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
cmd = [math.radians(float(a)) for a in sys.argv[1:7]]
rclpy.init(); n = rclpy.create_node("probe_sag"); last = {}
n.create_subscription(JointState, "/so101/joint_states", lambda m: last.update(dict(zip(m.name, m.position))), 10)
pub = n.create_publisher(JointState, "/so101/joint_command", 10)
t0 = time.time()
while time.time() - t0 < 8.0:
    pub.publish(JointState(name=J, position=cmd)); rclpy.spin_once(n, timeout_sec=0.05)
for j, c in zip(J, cmd):
    print(f"{j:14s} cmd {math.degrees(c):7.2f}  meas {math.degrees(last.get(j, float('nan'))):7.2f}  err {math.degrees(last.get(j, float('nan')) - c):6.2f}")
