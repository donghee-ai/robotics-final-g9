#!/usr/bin/env python3
"""Isaac Sim 5.x only: its Python 3.11 cannot import final_interfaces (Humble build, Python 3.10), so the scene
cannot serve /duckie_led_control itself. This node serves it with system ROS 2 and forwards valid colours to the
scene on /duckie/led_color (std_msgs/String). Same request/response as the scene service."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from final_interfaces.srv import SetLed

COLORS = ("red", "green", "blue", "off")


class LedRelay(Node):
    def __init__(self):
        super().__init__("duckie_led_relay")
        self.pub = self.create_publisher(String, "/duckie/led_color", 10)
        self.create_service(SetLed, "/duckie_led_control", self.on_led)

    def on_led(self, req, res):
        c = req.color.strip().lower()
        res.success = c in COLORS
        if res.success:
            self.pub.publish(String(data=c))
            res.message = f"LED -> {c}"
        else:
            res.message = f"unknown colour {req.color!r}, use red|green|blue|off"
        self.get_logger().info(res.message)
        return res


def main():
    rclpy.init()
    rclpy.spin(LedRelay())


if __name__ == "__main__":
    main()
