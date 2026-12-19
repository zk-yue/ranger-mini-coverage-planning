"""Translate planar Twist into independent ros2_control steering and drive commands."""

import math

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster

from four_wheel_steering_msgs.msg import FourWheelSteering
from ranger_coverage.runtime import run
from ranger_gazebo.feedback import WheelFeedback, axle_command
from ranger_sim.model import WHEELS, wheel_commands

STEERING = [f"{wheel}_steering_joint" for wheel in WHEELS]
DRIVE = [f"{wheel}_wheel_joint" for wheel in WHEELS]
# Symmetric steering axes and tire radius from the AgileX SolidWorks export (meters).
WHEELBASE = 0.35829
TRACK = 0.36
WHEEL_RADIUS = 0.0935
STEER_LIMIT = 2.1
SPEED_LIMIT = 20.0


def targets(velocity, angles):
    """Choose the shortest feasible turn. Reverse drive when crossing a steering limit."""
    positions, speeds = [], []
    commands = wheel_commands(*velocity, wheelbase=WHEELBASE, track=TRACK, radius=WHEEL_RADIUS)
    for (angle, speed), measured in zip(commands, angles, strict=True):
        if abs(speed) < 1e-5:
            positions.append(measured)
            speeds.append(0.0)
            continue
        options = [(angle, speed)]
        reverse = angle - math.copysign(math.pi, angle)
        if abs(reverse) <= STEER_LIMIT:
            options.append((reverse, -speed))
        goal, rate = min(options, key=lambda pair, measured=measured: abs(pair[0] - measured))
        positions.append(goal)
        speeds.append(rate)
    # Uniform saturation preserves the commanded instantaneous center of rotation.
    scale = max(1.0, max(map(abs, speeds)) / SPEED_LIMIT)
    error = max(abs(a - b) for a, b in zip(positions, angles, strict=True))
    gain = max(0.0, min(1.0, (0.30 - error) / 0.20))
    return positions, [v * gain / scale for v in speeds]


class BaseController(Node):
    def __init__(self):
        super().__init__("ranger_base")
        self.command = (0.0, 0.0, 0.0)
        self.angles = None
        self.last_command = self.last_feedback = None
        self.steering = self.create_publisher(Float64MultiArray, "steering_controller/commands", 1)
        self.drive = self.create_publisher(Float64MultiArray, "drive_controller/commands", 1)
        if self.declare_parameter("axle_control", False).value:
            self.create_subscription(FourWheelSteering, "cmd_four_wheel_steering", self.axles, 1)
        else:
            self.create_subscription(Twist, "cmd_vel", self.receive, 1)
        self.wheels = WheelFeedback(self, WHEELBASE, TRACK, WHEEL_RADIUS)
        self.imu = self.create_publisher(Imu, "imu", 10)
        self.create_subscription(Imu, "gazebo/imu", self.inertial, qos_profile_sensor_data)
        self.create_subscription(JointState, "joint_states", self.feedback, qos_profile_sensor_data)
        self.create_timer(0.01, self.update)

        # Fortress uses scoped sensor names. Export the same frames as the planar simulator.
        self.tf = TransformBroadcaster(self)
        self.scan = self.create_publisher(LaserScan, "scan", 5)
        self.create_subscription(LaserScan, "gazebo/scan", self.laser, qos_profile_sensor_data)
        if not self.declare_parameter("ekf", False).value:
            self.create_subscription(Odometry, "odom", self.odometry, qos_profile_sensor_data)

    def inertial(self, msg):
        msg.header.frame_id = "base_link"
        msg.angular_velocity_covariance[8] = 0.002**2
        self.imu.publish(msg)

    def axles(self, msg):
        self.receive(
            axle_command(msg.front_steering_angle, msg.rear_steering_angle, msg.speed, WHEELBASE)
        )

    def receive(self, msg):
        velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
        if (
            all(map(math.isfinite, velocity))
            and math.hypot(*velocity[:2]) <= 1.667
            and abs(velocity[2]) <= 3.14
        ):
            self.command = velocity
        else:
            self.command = (0.0, 0.0, 0.0)
        self.last_command = self.get_clock().now()

    def feedback(self, msg):
        pos = dict(zip(msg.name, msg.position, strict=False))
        if all(math.isfinite(pos.get(j, math.nan)) for j in STEERING):
            self.angles = [pos[j] for j in STEERING]
            self.last_feedback = self.get_clock().now()
            speeds = dict(zip(msg.name, msg.velocity, strict=False))
            if all(math.isfinite(speeds.get(j, math.nan)) for j in DRIVE):
                self.wheels.update(msg.header.stamp, self.angles, [speeds[j] for j in DRIVE])

    def update(self):
        now = self.get_clock().now()
        if any(
            t is None or not 0 <= (now - t).nanoseconds < 500_000_000
            for t in (self.last_feedback, self.last_command)
        ):
            self.drive.publish(Float64MultiArray(data=[0.0] * 4))
            return
        angles, speeds = targets(self.command, self.angles)
        self.steering.publish(Float64MultiArray(data=angles))
        self.drive.publish(Float64MultiArray(data=speeds))

    def laser(self, msg):
        msg.header.frame_id = "laser"
        self.scan.publish(msg)

    def odometry(self, msg):
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        pose = msg.pose.pose
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.rotation = pose.orientation
        self.tf.sendTransform(transform)


def main(args=None):
    run(BaseController, args)
