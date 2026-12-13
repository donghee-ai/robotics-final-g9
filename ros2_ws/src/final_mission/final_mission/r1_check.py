"""R1 check: LED service (red/green/blue), low-level wheels, high-level cmd_vel, camera topic.
Measures each step with /duckie/wheel_states and the ground-truth pose (measurement only), writes results/R1_check.json.
Expected (diff drive, r = 0.0318 m, L = 0.102 m):
  left wheel only +w    -> turns right (yaw decreases), right wheel only +w -> turns left
  cmd_vel v=0.10        -> wL = wR = v/r = 3.14 rad/s, moves forward 0.10 m/s
  cmd_vel w=1.0 rad/s   -> wR = -wL = L*w/2/r = 1.60 rad/s, yaw increases (left)
"""
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64

from final_interfaces.srv import SetLed


def yaw_of(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class R1Check(Node):
    def __init__(self):
        super().__init__("r1_check")
        self.pose = self.wheels = None
        self.images, self.img_shape = [], None
        self.create_subscription(PoseStamped, "/sim/ground_truth/duckie_pose", self.on_pose, 10)
        self.create_subscription(JointState, "/duckie/wheel_states", self.on_wheels, 10)
        self.create_subscription(Image, "/duckie/camera/image_raw", self.on_img, 5)
        self.cmd = self.create_publisher(Twist, "/duckie/cmd_vel", 10)
        self.wl = self.create_publisher(Float64, "/duckie/wheel_left_cmd", 10)
        self.wr = self.create_publisher(Float64, "/duckie/wheel_right_cmd", 10)
        self.led = self.create_client(SetLed, "/duckie_led_control")

    def on_pose(self, m):
        self.pose = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))

    def on_wheels(self, m):
        self.wheels = list(m.velocity)

    def on_img(self, m):
        self.images.append(self.get_clock().now().nanoseconds * 1e-9)
        self.img_shape = (m.height, m.width, m.encoding)

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, sim_s, pub=None):
        t0 = self.sim_now()
        while self.sim_now() - t0 < sim_s:
            if pub:
                pub()
            rclpy.spin_once(self, timeout_sec=0.02)

    def hold(self, name, sim_s, pub):
        self.spin_for(0.3)
        p0 = self.pose
        speeds = []
        t0 = self.sim_now()
        while self.sim_now() - t0 < sim_s:
            pub()
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.sim_now() - t0 > sim_s / 2 and self.wheels:
                speeds.append(self.wheels)
        p1 = self.pose
        self.stop()
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        dyaw = (p1[2] - p0[2] + 180) % 360 - 180
        mean = [round(sum(s[i] for s in speeds) / len(speeds), 2) for i in range(2)] if speeds else None
        r = dict(step=name, duration_s=sim_s, wheel_rad_s_measured=mean, moved_m=round(dist, 3),
                 speed_m_s=round(dist / sim_s, 3), yaw_change_deg=round(dyaw, 1), yaw_rate_rad_s=round(math.radians(dyaw) / sim_s, 3))
        self.get_logger().info(json.dumps(r))
        return r

    def stop(self):
        self.cmd.publish(Twist())
        self.spin_for(0.6, lambda: self.cmd.publish(Twist()))

    def twist(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        return lambda: self.cmd.publish(t)

    def run(self):
        while self.pose is None or not self.led.service_is_ready():
            rclpy.spin_once(self, timeout_sec=0.1)
        out = dict(led=[], motion=[])
        for c in ["red", "green", "blue", "purple", "off"]:  # "purple" must be rejected
            req = SetLed.Request()
            req.color = c
            fut = self.led.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            res = fut.result()
            out["led"].append(dict(color=c, success=res.success, message=res.message))
            self.get_logger().info(f"LED {c}: {res.success} {res.message}")
            self.spin_for(1.0)
            if c in ("red", "green", "blue"):
                time.sleep(1.5)  # wall time so a GUI capture can see each colour
        out["motion"].append(self.hold("low_left_only_+4", 1.5, lambda: (self.wl.publish(Float64(data=4.0)), self.wr.publish(Float64(data=0.0)))))
        out["motion"].append(self.hold("low_right_only_+4", 1.5, lambda: (self.wl.publish(Float64(data=0.0)), self.wr.publish(Float64(data=4.0)))))
        out["motion"].append(self.hold("high_forward_v0.10", 2.0, self.twist(0.10, 0.0)))
        out["motion"].append(self.hold("high_rotate_w+1.0", 2.0, self.twist(0.0, 1.0)))
        out["motion"].append(self.hold("high_rotate_w-1.0", 2.0, self.twist(0.0, -1.0)))
        out["motion"].append(self.hold("high_stop", 1.0, self.twist(0.0, 0.0)))
        if len(self.images) > 1:
            span = self.images[-1] - self.images[0]
            out["camera"] = dict(frames=len(self.images), shape=self.img_shape, rate_hz_sim=round((len(self.images) - 1) / span, 1) if span else None)
        root = os.environ.get("ROBOTICS_FINAL_ROOT", os.path.expanduser("~/robotics_final"))
        os.makedirs(os.path.join(root, "results"), exist_ok=True)
        with open(os.path.join(root, "results", "R1_check.json"), "w") as f:
            json.dump(out, f, indent=1)
        self.get_logger().info("R1 RESULT " + json.dumps(out))


def main():
    rclpy.init()
    node = R1Check()
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
