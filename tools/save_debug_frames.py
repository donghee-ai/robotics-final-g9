"""Save /duckie/line_debug frames every N sim seconds (for checking the line detector and for the report).
usage: python3 tools/save_debug_frames.py <outdir> [period_s]"""
import os, sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from PIL import Image as PImage

out = sys.argv[1]; period = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
os.makedirs(out, exist_ok=True)
rclpy.init()
n = Node("debug_saver", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
nxt = [0.0]
def cb(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if t >= nxt[0]:
        PImage.fromarray(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)).save(os.path.join(out, f"dbg_{t:07.2f}.png"))
        nxt[0] = t + period
n.create_subscription(Image, "/duckie/line_debug", cb, 2)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
