"""R4: real SO-101 leader arm -> Isaac Sim SO-101 (teleoperation mode).

The leader is read on the machine it is plugged into (tools/leader_udp_sender.py, LeRobot 0.7.0) and streamed here over UDP
as LeRobot units: body joints in degrees (0 = middle of the calibrated range, same zero as so101_new_calib.urdf), gripper 0..100.
This node maps them to URDF radians, clamps to the URDF limits, limits the speed, and publishes /so101/joint_command.

Mode: publishes /so101/mode "teleop" while running (so101_waypoints stops commanding), "waypoint" on exit.
Safety: no packet for `timeout` s -> stop commanding (the sim arm holds the last target); first packets ramp from the current
sim pose at max_speed instead of jumping.

Calibration that ONLY the real arm can confirm (R4 "same direction"): `signs` and `offsets_deg` per body joint, and the
gripper map `grip_deg_at_0` / `grip_deg_at_100`. Defaults assume LeRobot and URDF agree (sign +1, offset 0).
"""
import json
import math
import os
import signal
import socket
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from final_mission.so101_waypoints import MODE_QOS

BODY = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINTS = BODY + ["gripper"]


def urdf_limits(path):
    lim = {}
    for j in ET.parse(path).getroot().findall("joint"):
        if j.get("name") in JOINTS:
            e = j.find("limit")
            lim[j.get("name")] = (float(e.get("lower")), float(e.get("upper")))
    return lim


def leader_to_rad(pos, signs, offsets_deg, grip0, grip100):
    """LeRobot leader units -> URDF radians (not clamped). pos: {joint: deg (body) | 0..100 (gripper)}"""
    q = {j: math.radians(signs[i] * pos[j] + offsets_deg[i]) for i, j in enumerate(BODY)}
    q["gripper"] = math.radians(grip0 + (grip100 - grip0) * pos["gripper"] / 100.0)
    return q


class SO101Teleop(Node):
    def __init__(self):
        super().__init__("so101_teleop")
        p = self.declare_parameter
        root = os.environ.get("ROBOTICS_FINAL_ROOT", os.path.expanduser("~/robotics_final"))
        self.limits = urdf_limits(p("urdf", os.path.join(root, "third_party/SO-ARM100/Simulation/SO101/so101_new_calib.urdf")).value)
        self.signs = list(p("signs", [1.0, 1.0, 1.0, 1.0, 1.0]).value)
        self.offsets = list(p("offsets_deg", [0.0, 0.0, 0.0, 0.0, 0.0]).value)
        self.grip0 = p("grip_deg_at_0", -10.0).value      # leader gripper 0 (closed end of its range) -> URDF lower limit
        self.grip100 = p("grip_deg_at_100", 100.0).value  # leader gripper 100 -> URDF upper limit
        self.timeout = p("timeout", 0.3).value            # s without a packet -> stop commanding
        self.vmax = p("max_speed", 2.0).value              # rad/s per joint
        rate = p("rate_hz", 50.0).value
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", p("udp_port", 9870).value))
        self.sock.setblocking(False)
        self.latest, self.t_rx, self.cmd, self.sim_q = None, None, None, None
        self.lost_warned, self.n_rx = False, 0
        self.cmd_pub = self.create_publisher(JointState, "/so101/joint_command", 10)
        self.mode_pub = self.create_publisher(String, "/so101/mode", MODE_QOS)
        self.create_subscription(JointState, "/so101/joint_states", self.on_state, 10)
        self.dt = 1.0 / rate
        self.create_timer(self.dt, self.tick)       # wall-clock node (use_sim_time false): leader time is real time
        self.create_timer(1.0, lambda: self.mode_pub.publish(String(data="teleop")))  # repeated for late subscribers
        self.mode_pub.publish(String(data="teleop"))
        self.get_logger().info(f"teleop: waiting for leader packets on UDP {self.sock.getsockname()[1]}")

    def on_state(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in JOINTS):
            self.sim_q = {j: msg.position[idx[j]] for j in JOINTS}

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def receive(self):
        while True:  # drain: keep only the newest packet
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            try:
                pos = json.loads(data)["pos"]
                if all(j in pos for j in JOINTS):
                    self.latest, self.t_rx = pos, self.now()
                    self.n_rx += 1
            except (ValueError, KeyError, TypeError):
                self.get_logger().warn("bad leader packet ignored", throttle_duration_sec=2.0)

    def tick(self):
        self.receive()
        if self.latest is None or self.sim_q is None:
            return
        if self.now() - self.t_rx > self.timeout:
            if not self.lost_warned:
                self.get_logger().warn(f"no leader packet for {self.timeout} s: holding the last target")
                self.lost_warned = True
            self.cmd = None  # re-ramp from the sim pose when the stream comes back
            return
        if self.lost_warned:
            self.get_logger().info("leader stream back")
            self.lost_warned = False
        target = leader_to_rad(self.latest, self.signs, self.offsets, self.grip0, self.grip100)
        prev = self.cmd if self.cmd is not None else self.sim_q
        step = self.vmax * self.dt
        self.cmd = {}
        for j in JOINTS:
            lo, hi = self.limits[j]
            t = min(hi, max(lo, target[j]))
            self.cmd[j] = prev[j] + max(-step, min(step, t - prev[j]))
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = [float(self.cmd[j]) for j in JOINTS]
        self.cmd_pub.publish(msg)


def main():
    # rclpy's own SIGINT handler shuts the context down before KeyboardInterrupt reaches us, so the "waypoint" hand-back
    # was never sent (run T-01: the waypoint node stayed in teleop mode). Handle SIGINT/SIGTERM ourselves instead.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # explicit handlers: a process started with `&` from a script inherits SIGINT = ignored, and Python then keeps it
    # ignored (run T-02: pkill -INT did nothing)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = SO101Teleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # stop the timers first: spin_once below would otherwise run the 1 s "teleop" re-publish after "waypoint",
        # and the latched last value leaves the waypoint node stuck in teleop (12-14 OMEN R4-MODE run)
        for t in node.timers:
            t.cancel()
        node.mode_pub.publish(String(data="waypoint"))  # hand the arm back to the waypoint node
        t_end = time.time() + 0.5
        while time.time() < t_end:  # let the latched message reach the subscribers before the publisher disappears
            rclpy.spin_once(node, timeout_sec=0.05)
        node.get_logger().info("teleop stopped -> mode waypoint")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
