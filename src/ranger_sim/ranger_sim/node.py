"""Wall-clock ROS 2 simulator for exercising Nav2 without a hardware driver."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import TransformBroadcaster

from ranger_sim.model import BEAMS, MAX_RANGE, WHEELS, World, integrate, wheel_commands


class Simulator(Node):
    def __init__(self):
        super().__init__("ranger_sim")
        self.world = World(self.declare_parameter("map_yaml", "").value)
        self.pose = (0.0, 0.0, 0.0)
        if not self.world.clear(0, 0):
            raise ValueError("Simulation requires a free start at the map coordinates (0, 0)")
        self.velocity = (0.0, 0.0, 0.0)
        self.last_command = self.last_tick = self.get_clock().now()
        self.tf = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, "odom", 10)
        self.laser = self.create_publisher(LaserScan, "scan", 5)
        self.joints = self.create_publisher(JointState, "joint_states", 5)
        self.state = JointState()
        self.state.name = [
            f"{wheel}_{joint}_joint" for wheel in WHEELS for joint in ("steering", "wheel")
        ]
        self.state.position = [0.0] * 8
        self.create_subscription(Twist, "cmd_vel", self.command, 1)
        self.create_timer(0.02, self.update)
        self.create_timer(0.1, self.scan)

    def command(self, msg):
        velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
        if (
            all(map(math.isfinite, velocity))
            and math.hypot(*velocity[:2]) <= 1.667
            and abs(velocity[2]) <= 3.14
        ):
            self.velocity = velocity
        else:
            self.velocity = (0.0, 0.0, 0.0)
        self.last_command = self.get_clock().now()

    def update(self):
        now = self.get_clock().now()
        dt = min(0.1, (now - self.last_tick).nanoseconds * 1e-9)
        self.last_tick = now
        if (now - self.last_command).nanoseconds > 500_000_000:
            self.velocity = (0.0, 0.0, 0.0)
        candidate = integrate(self.pose, self.velocity, dt)
        if self.world.clear(*candidate[:2]):
            self.pose = candidate
        else:
            self.velocity = (0.0, 0.0, 0.0)
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        pose = odom.pose.pose
        pose.position.x, pose.position.y, yaw = self.pose
        pose.orientation.z = math.sin(yaw / 2)
        pose.orientation.w = math.cos(yaw / 2)
        twist = odom.twist.twist
        twist.linear.x, twist.linear.y, twist.angular.z = self.velocity
        self.odom.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = self.pose[:2]
        tf.transform.rotation = pose.orientation
        self.tf.sendTransform(tf)
        self.state.header.stamp = odom.header.stamp
        for i, (angle, speed) in enumerate(wheel_commands(*self.velocity)):
            if speed:
                self.state.position[2 * i] = angle
                self.state.position[2 * i + 1] += speed * dt
        self.joints.publish(self.state)

    def scan(self):
        msg = LaserScan()
        msg.header.frame_id = "laser"
        msg.header.stamp = self.last_tick.to_msg()
        msg.angle_min = -math.pi
        msg.angle_increment = 2 * math.pi / BEAMS
        msg.angle_max = math.pi - msg.angle_increment
        msg.scan_time = 0.1
        msg.range_min = self.world.resolution
        msg.range_max = MAX_RANGE
        msg.ranges = self.world.scan(*self.pose).tolist()
        self.laser.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Simulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
