"""Test recorder for the report's test tables (A-xx drive, B-xx pick-and-place, I-xx integrated mission).

Uses the simulator ground truth ONLY for measurement (allowed by the guide, 1.1 "Ground truth").
Writes results/<trial_id>.json and results/<trial_id>_timeline.csv, then exits.
  mode=drive   : ends 2 s after line_status ARRIVED or FAILED (or timeout)
  mode=arm     : ends 3 s after /mission/loaded (or timeout)
  mode=mission : ends 3 s after /mission/state DONE or STOP (or timeout)
"""
import csv
import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TrialLogger(Node):
    def __init__(self):
        super().__init__("trial_logger")
        root = os.environ.get("ROBOTICS_FINAL_ROOT", os.path.expanduser("~/robotics_final"))
        self.trial = self.declare_parameter("trial_id", "T-00").value
        self.mode = self.declare_parameter("mode", "mission").value
        self.timeout = self.declare_parameter("timeout", 180.0).value
        self.outdir = os.path.join(root, "results")
        os.makedirs(self.outdir, exist_ok=True)
        self.L = json.load(open(os.path.join(root, "sim", "layout.json")))
        self.duck = self.cube = None
        self.max_dev, self.events, self.rows = 0.0, [], []
        self.t_start, self.t_end_at, self.stop_pose, self.stop_at = None, None, None, None
        self.create_subscription(PoseStamped, "/sim/ground_truth/duckie_pose", self.on_duck, 10)
        self.create_subscription(PoseStamped, "/sim/ground_truth/cube_pose", self.on_cube, 10)
        self.create_subscription(String, "/duckie/line_status", lambda m: self.on_event("line_status", m.data), 10)
        self.create_subscription(String, "/mission/state", lambda m: self.on_event("mission_state", m.data), 10)
        self.create_subscription(Bool, "/mission/arrived", lambda m: self.on_event("arrived", str(m.data)), 10)
        self.create_subscription(Bool, "/mission/loaded", lambda m: self.on_event("loaded", str(m.data)), 10)
        # No timers: in runs A-01 and B-02 (1st) the 0.1 s sim-time timer stopped firing after the end event, so the
        # logger never finished (killed 900 s later). Recording and end checks now run in the 20 Hz ground-truth callback.
        self.last, self.next_row, self.t_gt, self.lag_warned = {}, 0.0, None, False

    def now(self):
        # Time = stamp of the last ground-truth message (world.current_time in the scene), not /clock: in runs A-01,
        # B-02 (1st) and I-05 the logger's clock stopped advancing after the end event while the scene kept running.
        return self.t_gt if self.t_gt is not None else self.get_clock().now().nanoseconds * 1e-9

    def path_dist(self, x, y):
        L = self.L
        sx, s_top = L["line_start"]
        ax, ay = L["arc_start"]
        cx, cy = L["arc_center"]
        d1 = abs(x - sx) if ay <= y <= s_top else math.hypot(x - sx, y - min(max(y, ay), s_top))
        ang = math.atan2(y - cy, x - cx) % (2 * math.pi)
        d2 = abs(math.hypot(x - cx, y - cy) - L["arc_r"]) if math.pi <= ang <= 1.5 * math.pi else 9.0
        x0, x1 = cx, L["line_end_x"]
        d3 = abs(y - L["line_y"]) if x0 <= x <= x1 else math.hypot(x - min(max(x, x0), x1), y - L["line_y"])
        return min(d1, d2, d3)

    def on_duck(self, m):
        self.t_gt = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        lag = self.t_gt - self.get_clock().now().nanoseconds * 1e-9
        if lag > 1.0 and not self.lag_warned:  # evidence for the stalled-clock problem
            self.lag_warned = True
            self.get_logger().warn(f"/clock is {lag:.1f} s behind ground truth at t={self.t_gt:.2f}")
        p = m.pose.position
        self.duck = (p.x, p.y, math.degrees(yaw_of(m.pose.orientation)))
        if self.t_start is None:
            self.t_start = self.now()
        if self.stop_pose is None and self.last.get("line_status") not in (None, "IDLE"):
            self.max_dev = max(self.max_dev, self.path_dist(p.x, p.y))
        self.tick()

    def on_cube(self, m):
        p = m.pose.position
        self.cube = (p.x, p.y, p.z)

    def on_event(self, key, val):
        if self.last.get(key) == val:
            return
        self.last[key] = val
        t = self.now()
        self.events.append(dict(t=round(t, 3), key=key, value=val))
        self.get_logger().info(f"[t={t:7.2f}] {key} = {val}")
        if key == "line_status" and val in ("ARRIVED", "FAILED") and self.stop_pose is None:
            self.stop_at = t + 1.0  # stop pose = 1 s after the stop event, when the robot has settled
        end = (self.mode == "drive" and key == "line_status" and val in ("ARRIVED", "FAILED")) or \
              (self.mode == "arm" and key == "loaded") or \
              (self.mode == "mission" and key == "mission_state" and val in ("DONE", "STOP"))
        if end and self.t_end_at is None:
            self.t_end_at = t + (2.0 if self.mode == "drive" else 3.0)

    def tick(self):
        t = self.now()
        if self.stop_at is not None and self.stop_pose is None and t >= self.stop_at:
            self.stop_pose = self.duck
        if self.duck and self.cube and t >= self.next_row:
            self.next_row = t + 0.1
            self.rows.append([round(t, 2), *[round(v, 4) for v in self.duck], *[round(v, 4) for v in self.cube],
                              self.last.get("line_status", ""), self.last.get("mission_state", "")])
        if self.t_start and (t - self.t_start > self.timeout or (self.t_end_at and t >= self.t_end_at)):
            self.finish(timeout=self.t_end_at is None)

    def cube_in_bin(self):
        if not (self.duck and self.cube):
            return None, None
        x, y, yaw = self.duck
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        bx, by = x - self.L["bin_offset"] * c, y - self.L["bin_offset"] * s   # bin centre behind base_link
        dx, dy = self.cube[0] - bx, self.cube[1] - by
        lx, ly = c * dx + s * dy, -s * dx + c * dy                          # cube in the bin frame
        half = self.L["bin_inner"] / 2 - self.L["cube_size"] / 2
        inside = abs(lx) <= half and abs(ly) <= half and self.cube[2] < self.L["bin_floor_z"] + 0.03
        return inside, dict(local_x=round(lx, 4), local_y=round(ly, 4), z=round(self.cube[2], 4), half_free=round(half, 4))

    def finish(self, timeout):
        res = dict(trial_id=self.trial, mode=self.mode, start=self.L.get("start"), start_pose=self.L.get("start_pose"),
                   timed_out=timeout, max_line_deviation_m=round(self.max_dev, 4), events=self.events)
        if self.stop_pose:
            x, y, yaw = self.stop_pose
            res["stop_pose"] = dict(x=round(x, 4), y=round(y, 4), yaw_deg=round(yaw, 2),
                                    err_along_m=round(x - self.L["dock_x"], 4), err_lateral_m=round(y - self.L["line_y"], 4),
                                    err_yaw_deg=round(yaw, 2))
        inside, detail = self.cube_in_bin()
        res["cube_in_bin"], res["cube_detail"] = inside, detail
        res["final_cube_xyz"] = [round(v, 4) for v in self.cube] if self.cube else None
        ev = {e["value"]: e["t"] for e in self.events if e["key"] == "mission_state"}
        if self.t_start:
            res["phase_times_s"] = {k: round(v - self.t_start, 2) for k, v in ev.items()}
        with open(os.path.join(self.outdir, f"{self.trial}.json"), "w") as f:
            json.dump(res, f, indent=1)
        with open(os.path.join(self.outdir, f"{self.trial}_timeline.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "duck_x", "duck_y", "duck_yaw_deg", "cube_x", "cube_y", "cube_z", "line_status", "mission_state"])
            w.writerows(self.rows)
        self.get_logger().info("RESULT " + json.dumps({k: v for k, v in res.items() if k != "events"}))
        raise SystemExit


def main():
    rclpy.init()
    node = TrialLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
