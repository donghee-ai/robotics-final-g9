"""R3: SO-101 waypoint pick-and-place in Isaac Sim (fixed cube position, no vision, no ACT).

Waypoints are solved once with IK (so101_kinematics.py) from layout.json (written by sim/mission_scene.py),
then executed in joint space with cubic interpolation (zero velocity at every waypoint).
Command : /so101/joint_command (sensor_msgs/JointState, rad), only while /so101/mode == "waypoint"
Trigger : /mission/load_cmd (std_msgs/Bool data=true) -- or param run_on_start:=true for the R3 stand-alone test
Done    : /mission/loaded (Bool true), published once per run
"""
import json
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from final_mission.so101_kinematics import ARM_JOINTS, SO101Kinematics

JOINTS = ARM_JOINTS + ["gripper"]
# /so101/mode is latched: a node that starts later still gets the current mode at once (no window where both the
# waypoint node and the teleop node command the arm)
MODE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
GRIP_CLOSED = -0.10   # rad; closed target is past contact so the jaw keeps squeezing


def find_root():
    return os.environ.get("ROBOTICS_FINAL_ROOT", os.path.expanduser("~/robotics_final"))


class SO101Waypoints(Node):
    def __init__(self):
        super().__init__("so101_waypoints")
        root = find_root()
        self.run_on_start = self.declare_parameter("run_on_start", False).value
        self.vmax = self.declare_parameter("joint_speed", 0.9).value     # rad/s used to size each segment
        self.rate = self.declare_parameter("rate_hz", 50.0).value
        # gripper_frame_link sits where the two jaws meet when closed, i.e. on the fixed (inner) jaw. The moving jaw opens
        # outward (away from the base), so the cube centre must be `grasp_inset` outward of that frame. Runs tune-B2..B4:
        # inset 0 / 12.5 mm (half cube only) put the fixed jaw tip on the cube top edge; 20 mm (half cube + jaw) grasps.
        self.inset = self.declare_parameter("grasp_inset", 0.02).value
        # jaw opening for approach/release. 43 deg left the jaw tips only ~cube width apart: in tune-B3 they landed on the
        # cube top (joint errors up to 5 deg at 'grasp' vs <1 deg in free air) -> wider default
        self.grip_open = self.declare_parameter("grip_open", 1.4).value
        # grasp height of gripper_frame_link relative to the cube centre. +2 mm held the cube only by its top third
        # (I-02: slipped out on lift) -> lower
        self.grasp_dz = self.declare_parameter("grasp_dz", -0.006).value
        # grasp check from the joint sensor only: holding the cube the jaw stops at the cube width, empty it closes to
        # GRIP_CLOSED. Checked when the lift ends; on failure retry once, then go home and publish loaded=false.
        # measured: holding +4.4 deg (tune-B6), empty -5.7 deg = GRIP_CLOSED (tune-B7) -> threshold halfway
        self.grip_hold_min = self.declare_parameter("grip_hold_min", -0.01).value
        self.max_attempts = self.declare_parameter("max_attempts", 2).value
        self.attempts, self.failed = 0, False
        urdf = self.declare_parameter("urdf", os.path.join(root, "third_party/SO-ARM100/Simulation/SO101/so101_new_calib.urdf")).value
        layout = json.load(open(self.declare_parameter("layout", os.path.join(root, "sim/layout.json")).value))
        self.kin = SO101Kinematics(urdf)
        self.waypoints = self.plan(layout)
        self.mode = "waypoint"
        self.busy, self.done = False, False
        self.traj, self.t0 = None, None
        self.current = None
        self.cmd_pub = self.create_publisher(JointState, "/so101/joint_command", 10)
        self.loaded_pub = self.create_publisher(Bool, "/mission/loaded", 10)
        self.create_subscription(JointState, "/so101/joint_states", self.on_state, 10)
        self.create_subscription(Bool, "/mission/load_cmd", self.on_load_cmd, 10)
        self.create_subscription(String, "/so101/mode", self.on_mode, MODE_QOS)
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.print_table()

    # ------------------------------------------------------------ planning
    def to_base(self, layout, xyz):
        return np.asarray(xyz, float) - np.asarray(layout["arm_base"], float)

    def solve(self, layout, xyz, seed, roll):
        q, err, _ = self.kin.ik(self.to_base(layout, xyz), seed, roll=roll)
        if err > 0.004:
            self.get_logger().warn(f"IK error {err * 1000:.1f} mm at {np.round(xyz, 3)}")
        return q, err

    @staticmethod
    def radial_shift(xy, d):
        """Move a world xy point by d metres along the horizontal ray from the pan axis (world origin): + outward."""
        r = math.hypot(xy[0], xy[1])
        return xy[0] * (r + d) / r, xy[1] * (r + d) / r

    def plan(self, L):
        h = L["stand_h"]
        cube_z = h + L["cube_size"] / 2
        bin_top = L["bin_floor_z"] + 0.045
        cx, cy = self.radial_shift(L["cube_xy"], -self.inset)
        bx, by = self.radial_shift(L["bin_xy"], -self.inset)
        home = dict(L["so101_home"])
        seed = {j: 0.0 for j in ARM_JOINTS}
        # wrist_roll that lines the jaws up with the cube faces: cube yaw relative to the pan direction
        roll = 0.0
        specs = [  # name, xyz (world), gripper, note
            ("pre_grasp", (cx, cy, cube_z + 0.06), self.grip_open, "6 cm above the cube, jaws open"),
            ("grasp", (cx, cy, cube_z + self.grasp_dz), self.grip_open, "jaws around the cube"),
            ("close", (cx, cy, cube_z + self.grasp_dz), GRIP_CLOSED, "close the jaw"),
            ("lift", (cx, cy, cube_z + 0.08), GRIP_CLOSED, "lift 8 cm"),
            ("transit", (bx, by, bin_top + 0.07), GRIP_CLOSED, "pan over the cargo bin, high"),
            ("pre_place", (bx, by, bin_top + 0.025), GRIP_CLOSED, "cube bottom just above the bin walls"),
            ("release", (bx, by, bin_top + 0.025), self.grip_open, "open: cube drops ~4 cm into the bin"),
            ("retreat", (bx, by, bin_top + 0.09), self.grip_open, "move up, clear of the bin"),
        ]
        wps = [dict(name="home", q=dict(home), xyz=None, note="start / end pose", err=0.0)]
        prev = seed
        for name, xyz, grip, note in specs:
            q, err = self.solve(L, xyz, prev, roll)
            q["gripper"] = grip
            wps.append(dict(name=name, q=q, xyz=xyz, note=note, err=err))
            prev = q
        wps.append(dict(name="home_end", q=dict(home), xyz=None, note="back home", err=0.0))
        return wps

    def print_table(self):
        lines = ["waypoint table (deg):", "name        " + " ".join(f"{j[:11]:>11}" for j in JOINTS) + "   IK err mm"]
        for w in self.waypoints:
            lines.append(f"{w['name']:<11} " + " ".join(f"{math.degrees(w['q'][j]):11.1f}" for j in JOINTS) + f"   {w['err'] * 1000:6.2f}")
        self.get_logger().info("\n".join(lines))
        with open(os.path.join(find_root(), "sim", "waypoints_table.txt"), "w") as f:
            f.write("\n".join(lines) + "\n")

    # ------------------------------------------------------------ execution
    def on_mode(self, msg):
        if msg.data == self.mode:
            return
        self.mode = msg.data
        self.get_logger().info(f"mode -> {self.mode}")
        if self.busy and self.mode != "waypoint":  # operator took over: abort, never resume mid-trajectory (it would jump)
            self.busy, self.traj = False, None
            self.get_logger().warn("pick-and-place aborted by mode change (no /mission/loaded)")

    def on_state(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in JOINTS):
            self.current = {j: msg.position[idx[j]] for j in JOINTS}
            if self.run_on_start and self.mode == "waypoint" and not self.busy and not self.done:
                self.start()

    def on_load_cmd(self, msg):
        if not msg.data:
            return
        if self.mode != "waypoint":
            self.get_logger().warn(f"load_cmd ignored in mode {self.mode}")
            return
        if self.busy or self.done:  # one load per mission: duplicates are ignored
            self.get_logger().warn("load_cmd ignored (busy or already done)")
            return
        self.start()

    def start(self, waypoints=None):
        if self.current is None:
            self.get_logger().warn("no /so101/joint_states yet")
            return
        self.attempts += waypoints is None
        self._last_seg = None
        pts = [dict(name="now", q=dict(self.current))] + (waypoints or self.waypoints)
        segs, t = [], 0.0
        for a, b in zip(pts[:-1], pts[1:]):
            dq = max(abs(b["q"][j] - a["q"][j]) for j in JOINTS)
            dur = max(0.8, dq / self.vmax) + (0.6 if b["name"] in ("close", "release") else 0.0)  # settle time for the jaw
            segs.append((t, t + dur, a["q"], b["q"], b["name"]))
            t += dur
        self.traj, self.t0, self.busy = segs, self.now(), True
        self.get_logger().info(f"pick-and-place started: {len(segs)} segments, {t:.1f} s")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def grip_ok(self):
        """Called when the lift has ended. False -> a new trajectory (retry or home) has been started."""
        g = self.current["gripper"]
        held = g >= self.grip_hold_min
        self.get_logger().info(f"grasp check: gripper {math.degrees(g):.1f} deg (hold >= {math.degrees(self.grip_hold_min):.1f}) -> "
                               f"{'held' if held else 'EMPTY'} (attempt {self.attempts}/{self.max_attempts})")
        if held:
            return True
        if self.attempts < self.max_attempts:
            self.start()
        else:
            self.failed = True
            self.start([self.waypoints[-1]])
        return False

    def tick(self):
        if not self.busy or self.mode != "waypoint":
            return
        t = self.now() - self.t0
        for t0, t1, qa, qb, name in self.traj:
            if t <= t1:
                s = min(1.0, max(0.0, (t - t0) / (t1 - t0)))
                s = 3 * s * s - 2 * s * s * s          # cubic with zero end velocities
                q = {j: qa[j] + (qb[j] - qa[j]) * s for j in JOINTS}
                if getattr(self, "_last_seg", None) != name:
                    self._last_seg = name
                    self.get_logger().info(f"-> {name}")
                    if name == "transit" and not self.grip_ok():
                        return
                break
        else:
            q = self.traj[-1][3]
            self.busy, self.done = False, True
            self.loaded_pub.publish(Bool(data=not self.failed))
            self.get_logger().info(f"pick-and-place finished -> /mission/loaded {not self.failed}")
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = [float(q[j]) for j in JOINTS]
        self.cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = SO101Waypoints()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
