"""Dead-man joystick control for the Ranger base."""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy


def command(msg, axes, button, linear, angular):
    twist = Twist()
    if not 0 <= button < len(msg.buttons) or msg.buttons[button] != 1:
        return twist
    if any(i < 0 or i >= len(msg.axes) or not abs(msg.axes[i]) <= 1 for i in axes):
        return twist
    x, y, yaw = (msg.axes[i] for i in axes)
    scale = linear / max(1.0, math.hypot(x, y))
    twist.linear.x, twist.linear.y, twist.angular.z = x * scale, y * scale, yaw * angular
    return twist


class Teleop(Node):
    def __init__(self):
        super().__init__("ranger_teleop")
        self.axes = self.declare_parameter("axes", [1, 0, 3]).value
        self.deadman = self.declare_parameter("enable_button", 4).value
        self.linear = self.declare_parameter("max_speed", 0.4).value
        self.angular = self.declare_parameter("max_yaw_rate", 0.8).value
        if len(self.axes) != 3 or not 0 < self.linear <= 1.667 or not 0 < self.angular <= 3.14:
            raise ValueError("Invalid axes or speed limits")
        self.pub = self.create_publisher(Twist, "cmd_vel", 1)
        self.create_subscription(Joy, "joy", self.receive, qos_profile_sensor_data)
        self.last = None
        self.create_timer(0.05, self.watchdog)

    def receive(self, msg):
        self.last = self.get_clock().now()
        self.pub.publish(command(msg, self.axes, self.deadman, self.linear, self.angular))

    def watchdog(self):
        if (
            self.last is not None
            and not 0 <= (self.get_clock().now() - self.last).nanoseconds < 300_000_000
        ):
            self.pub.publish(Twist())
            self.last = None


def main(args=None):
    rclpy.init(args=args)
    node = Teleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
