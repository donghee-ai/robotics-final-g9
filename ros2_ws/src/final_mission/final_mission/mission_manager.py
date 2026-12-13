"""R6: mission manager (state machine) for the integrated mission.

WAIT_READY --(camera image + arm joint states received)--> DRIVING   (/mission/drive_enable true, LED off)
DRIVING    --(/mission/arrived)--> LOADING   (LED green, /mission/load_cmd true)
LOADING    --(/mission/loaded)---> DONE      (LED blue)
DRIVING    --(line_status FAILED or drive timeout)--> STOP (LED red)
LOADING    --(load timeout)--> STOP (LED red)
Each signal is handled once, and only in the state that expects it; anything else is logged and ignored.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String

from final_interfaces.srv import SetLed


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")
        self.drive_timeout = self.declare_parameter("drive_timeout", 120.0).value
        self.load_timeout = self.declare_parameter("load_timeout", 60.0).value
        self.state, self.t_state = "WAIT_READY", None
        self.have_image = self.have_arm = False
        self.led_cli = self.create_client(SetLed, "/duckie_led_control")
        self.state_pub = self.create_publisher(String, "/mission/state", 10)
        self.enable_pub = self.create_publisher(Bool, "/mission/drive_enable", 10)
        self.load_pub = self.create_publisher(Bool, "/mission/load_cmd", 10)
        self.create_subscription(Bool, "/mission/arrived", self.on_arrived, 10)
        self.create_subscription(Bool, "/mission/loaded", self.on_loaded, 10)
        self.create_subscription(String, "/duckie/line_status", self.on_line_status, 10)
        self.create_subscription(Image, "/duckie/camera/image_raw", self.on_image, 1)
        self.create_subscription(JointState, "/so101/joint_states", self.on_arm, 1)
        self.create_timer(0.2, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, new, reason):
        self.get_logger().info(f"[t={self.now():7.2f}] {self.state} -> {new} ({reason})")
        self.state, self.t_state = new, self.now()
        self.state_pub.publish(String(data=new))

    def led(self, color):
        if not self.led_cli.service_is_ready():
            self.get_logger().warn(f"LED service not ready, colour {color} skipped")
            return
        req = SetLed.Request()
        req.color = color
        self.led_cli.call_async(req)

    def on_image(self, _):
        self.have_image = True

    def on_arm(self, _):
        self.have_arm = True

    def on_arrived(self, msg):
        if not msg.data:
            return
        if self.state != "DRIVING":
            self.get_logger().warn(f"/mission/arrived ignored in state {self.state}")
            return
        self.led("green")
        self.go("LOADING", "arrived at the stop line")
        self.load_pub.publish(Bool(data=True))

    def on_loaded(self, msg):
        if not msg.data:  # the arm gave up (cube not held after retries)
            if self.state == "LOADING":
                self.fail("arm reported grasp failure")
            return
        if self.state != "LOADING":
            self.get_logger().warn(f"/mission/loaded ignored in state {self.state}")
            return
        self.led("blue")
        self.go("DONE", "waypoint loading finished")

    def on_line_status(self, msg):
        if self.state == "DRIVING" and msg.data == "FAILED":
            self.fail("line lost: search timed out")

    def fail(self, reason):
        self.enable_pub.publish(Bool(data=False))
        self.led("red")
        self.go("STOP", reason)

    def tick(self):
        self.state_pub.publish(String(data=self.state))
        if self.state == "WAIT_READY":
            if self.have_image and self.have_arm and self.led_cli.service_is_ready():
                self.led("off")
                self.go("DRIVING", "camera, arm and LED service ready")
            return
        if self.state == "DRIVING":
            self.enable_pub.publish(Bool(data=True))  # repeated: a late-starting follower still gets it
            if self.now() - self.t_state > self.drive_timeout:
                self.fail(f"no arrival within {self.drive_timeout} s")
        elif self.state == "LOADING" and self.now() - self.t_state > self.load_timeout:
            self.fail(f"no /mission/loaded within {self.load_timeout} s")


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
