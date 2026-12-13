"""R2: camera-only line following for the Duckiebot.

Input : /duckie/camera/image_raw (sensor_msgs/Image, rgb8) -- the ONLY input used for driving
Output: /duckie/cmd_vel (Twist), /duckie/line_status (String), /mission/arrived (Bool, once), /duckie/line_debug (Image)
Enable: /mission/drive_enable (Bool) from the mission manager (or param autostart:=true for stand-alone tests)

Per frame:
  1. ROI = lower part of the image (rows roi_top..roi_bottom, fraction of height)
  2. black mask = gray < black_ratio * median(gray of ROI) (relative: robust to lighting; floor ~220 -> ~121,
     line ~70 in, mast shadow ~170 out), capped at black_thr_max ; red mask = HSV hue in [0,10]U[170,179], S > 100, V > 80
  3. connected components: drop blobs wider than max_blob_w, keep the blob nearest the previous line position;
     line centre cx = column centroid of that blob; e = (cx - W/2) / (W/2) in [-1, 1]
  4. omega = -k_steer * e  (ROS: angular.z > 0 turns left), v = v_max * (1 - 0.6 |e|)
  5. red stop line: once seen -> v = v_slow; when its centroid row >= stop_row -> stop, publish /mission/arrived
  6. no line (black pixels < min_px): do NOT drive forward; rotate in place toward the side the line was last
     seen (SEARCH). If not found within search_timeout s (first acquisition) or relost_timeout s (line lost after
     following it) -> FAILED (stopped).
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


class LineFollower(Node):
    def __init__(self):
        super().__init__("line_follower")
        p = self.declare_parameter
        self.autostart = p("autostart", False).value
        self.roi_top = p("roi_top", 0.55).value
        self.roi_bottom = p("roi_bottom", 0.98).value
        self.black_ratio = p("black_ratio", 0.55).value
        self.black_thr_max = p("black_thr_max", 130).value
        self.min_px = p("min_px", 150).value
        self.red_min_px = p("red_min_px", 60).value
        self.k_steer = p("k_steer", 2.2).value
        self.v_max = p("v_max", 0.12).value
        self.v_slow = p("v_slow", 0.04).value
        # stop when the red line centroid reaches this row (fraction of H). Camera 0.137 m high, pitch 35 deg, f = 168 px:
        # docked, the stop line is 0.068 m ahead of the camera -> row 0.882; 0.87 leaves ~4 mm for the slow-speed stop.
        # (0.80 stopped 13 mm short in run tune-A4, matching the 17 mm the geometry predicts)
        self.stop_row = p("stop_row", 0.87).value
        self.search_w = p("search_w", 0.9).value             # rad/s while searching
        self.search_timeout = p("search_timeout", 10.0).value
        self.lost_grace = p("lost_grace", 0.25).value        # s of missing line before SEARCH
        self.max_blob_w = p("max_blob_w", 0.45).value         # a blob wider than this (fraction of W) is not the line
        # Line lost after following it for >= follow_min s: search only relost_timeout s (~78 deg at the measured 0.68 rad/s)
        # then FAILED. Without this (run A-07, 40 cm gap) the robot turned ~130 deg, found the line it came along and
        # followed it back, endlessly. The first acquisition (start D: 3.2 s search) keeps search_timeout.
        self.follow_min = p("follow_min", 2.0).value
        self.relost_timeout = p("relost_timeout", 2.0).value
        self.follow_since, self.lost_after_follow = None, False
        self.prev_cx = None
        self.enabled = self.autostart
        self.state = "IDLE" if not self.enabled else "SEARCH"
        self.last_side = 1.0                                  # +1: line last seen on the left
        self.lost_since = None
        self.search_since = None
        self.red_seen = False
        self.cmd_pub = self.create_publisher(Twist, "/duckie/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/duckie/line_status", 10)
        self.arrived_pub = self.create_publisher(Bool, "/mission/arrived", 10)
        self.dbg_pub = self.create_publisher(Image, "/duckie/line_debug", 2)
        self.create_subscription(Image, "/duckie/camera/image_raw", self.on_image, 2)
        self.create_subscription(Bool, "/mission/drive_enable", self.on_enable, 10)
        self.get_logger().info(f"line_follower ready (autostart={self.autostart})")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_enable(self, msg):
        if msg.data and self.state == "IDLE":
            self.enabled, self.state = True, "SEARCH"
            self.get_logger().info("drive enabled")
        elif not msg.data and self.enabled:
            self.enabled = False
            self.set_state("IDLE")
            self.drive(0.0, 0.0)

    def set_state(self, s):
        if s != self.state:
            self.get_logger().info(f"state {self.state} -> {s}")
            self.state = s

    def drive(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def on_image(self, msg):
        h, w = msg.height, msg.width
        img = np.frombuffer(msg.data, np.uint8).reshape(h, w, -1)[:, :, :3]
        r0, r1 = int(self.roi_top * h), int(self.roi_bottom * h)
        roi = img[r0:r1]
        gray = roi.mean(axis=2)
        thr = min(self.black_thr_max, self.black_ratio * float(np.median(gray)))
        black = gray < thr
        hsv = cv2.cvtColor(np.ascontiguousarray(roi), cv2.COLOR_RGB2HSV)
        hue, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        red = ((hue <= 10) | (hue >= 170)) & (sat > 100) & (val > 80)
        black &= ~red
        black = self.pick_line_blob(black, w)
        n_black, n_red = int(black.sum()), int(red.sum())
        cx = float(np.nonzero(black)[1].mean()) if n_black >= self.min_px else None
        if cx is not None:
            self.prev_cx = cx
        red_row = (float(np.nonzero(red)[0].mean()) + r0) / h if n_red >= self.red_min_px else None
        self.publish_debug(img, r0, r1, black, red, cx, red_row, msg.header)
        self.step(cx, w, red_row)

    def pick_line_blob(self, black, w):
        """Keep one connected dark blob: the line. Other dark things in view (shaded side of the arm stand in run
        tune-A3) pulled the plain centroid off the line. Reject blobs wider than max_blob_w of the image, then take the
        blob nearest to where the line was last frame (image centre at start)."""
        n, labels, stats, cents = cv2.connectedComponentsWithStats(black.astype(np.uint8), connectivity=8)
        ref = self.prev_cx if self.prev_cx is not None else w / 2
        best, best_d = 0, None
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < self.min_px // 3 or stats[i, cv2.CC_STAT_WIDTH] > self.max_blob_w * w:
                continue
            d = abs(cents[i][0] - ref)
            if best_d is None or d < best_d:
                best, best_d = i, d
        return labels == best if best else np.zeros_like(black)

    def step(self, cx, w, red_row):
        t = self.now()
        if not self.enabled or self.state in ("ARRIVED", "FAILED"):
            if self.state in ("ARRIVED", "FAILED"):
                self.drive(0.0, 0.0)
            self.status_pub.publish(String(data=self.state))
            return
        if red_row is not None and self.state in ("FOLLOW", "SLOW"):
            self.red_seen = True
            if red_row >= self.stop_row:
                self.drive(0.0, 0.0)
                self.set_state("ARRIVED")
                self.arrived_pub.publish(Bool(data=True))
                self.get_logger().info(f"stop line at row {red_row:.3f} >= {self.stop_row} -> ARRIVED")
                self.status_pub.publish(String(data=self.state))
                return
        if cx is not None:
            if self.follow_since is None:
                self.follow_since = t
            e = (cx - w / 2) / (w / 2)
            self.last_side = 1.0 if e < 0 else -1.0
            self.lost_since = self.search_since = None
            v = (self.v_slow if self.red_seen else self.v_max) * (1.0 - 0.6 * min(1.0, abs(e)))
            self.set_state("SLOW" if self.red_seen else "FOLLOW")
            self.drive(v, -self.k_steer * e)
        else:
            if self.lost_since is None:
                self.lost_since = t
                self.lost_after_follow = self.follow_since is not None and t - self.follow_since >= self.follow_min
            if t - self.lost_since < self.lost_grace and self.state in ("FOLLOW", "SLOW"):
                self.drive(0.0, 0.0)  # brief dropout: hold still, never drive forward blind
            else:
                if self.search_since is None:
                    self.search_since = t
                    self.follow_since = None  # only a real search ends the follow stretch (not a sub-grace dropout)
                self.set_state("SEARCH")
                limit = self.relost_timeout if self.lost_after_follow else self.search_timeout
                if t - self.search_since > limit:
                    self.drive(0.0, 0.0)
                    self.set_state("FAILED")
                    why = "line lost while following" if self.lost_after_follow else "line not found"
                    self.get_logger().error(f"{why}: not found within {limit} s of search -> FAILED")
                else:
                    self.drive(0.0, self.search_w * self.last_side)
        self.status_pub.publish(String(data=self.state))

    def publish_debug(self, img, r0, r1, black, red, cx, red_row, header):
        if self.dbg_pub.get_subscription_count() == 0:
            return
        out = img.copy()
        roi = out[r0:r1]
        roi[black] = (0, 255, 255)
        roi[red] = (255, 0, 255)
        out[r0, :] = out[r1 - 1, :] = (0, 0, 255)
        h, w = out.shape[:2]
        out[:, w // 2] = (255, 255, 255)
        if cx is not None:
            out[r0:r1, max(0, int(cx) - 1):int(cx) + 2] = (0, 255, 0)
        sr = int(self.stop_row * h)
        out[min(h - 1, sr), :] = (255, 128, 0)
        if red_row is not None:
            out[min(h - 1, int(red_row * h)), :] = (255, 0, 0)
        m = Image(header=header, height=h, width=w, encoding="rgb8", is_bigendian=0, step=w * 3, data=out.tobytes())
        self.dbg_pub.publish(m)


def main():
    rclpy.init()
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():  # after Ctrl+C the context may already be shut down
            node.drive(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
