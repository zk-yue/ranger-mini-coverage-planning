"""Virtual axle commands and inverse kinematics for measured wheel feedback."""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from four_wheel_steering_msgs.msg import FourWheelSteeringStamped
from ranger_sim.model import integrate


def axle_command(front, rear, speed, base):
    """Resolve signed rear axle speed into a twist about the chassis center."""
    cmd = Twist()
    if (
        not all(map(math.isfinite, (front, rear, speed)))
        or max(abs(front), abs(rear)) > math.pi / 2 + 1e-6
    ):
        return cmd
    if abs(front - rear) < 1e-6:
        cmd.linear.x = speed * math.cos(rear)
        cmd.linear.y = speed * math.sin(rear)
    elif abs(math.cos(front)) > 1e-5:
        cmd.linear.x = speed * math.cos(rear)
        front_vy = cmd.linear.x * math.tan(front)
        rear_vy = speed * math.sin(rear)
        cmd.linear.y = (front_vy + rear_vy) / 2
        cmd.angular.z = (front_vy - rear_vy) / base
    return cmd


def wheel_twist(angles, rates, base, track, radius):
    """Least squares for the four contact velocities on a symmetric chassis."""
    vx = vy = moment = 0.0
    offsets = [(x, y) for x in (base / 2, -base / 2) for y in (track / 2, -track / 2)]
    for a, w, (x, y) in zip(angles, rates, offsets, strict=True):
        dx, dy = radius * w * math.cos(a), radius * w * math.sin(a)
        vx += dx
        vy += dy
        moment += x * dy - y * dx
    return vx / 4, vy / 4, moment / (base**2 + track**2)


class WheelFeedback:
    def __init__(self, node, base, track, radius):
        self.geometry = (base, track, radius)
        self.previous = None
        self.pose = (0.0, 0.0, 0.0)
        self.odom = node.create_publisher(Odometry, "wheel/odom", 10)
        self.state = node.create_publisher(FourWheelSteeringStamped, "odom_steer", 10)

    def update(self, stamp, angles, rates):
        t = stamp.sec + stamp.nanosec * 1e-9
        dt = t - self.previous[0] if self.previous else 0
        vx, vy, w = wheel_twist(angles, rates, *self.geometry)
        if 0 < dt < 0.5:
            self.pose = integrate(self.pose, (vx, vy, w), dt)
        elif dt < 0:
            self.pose = (0.0, 0.0, 0.0)
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        x, y, yaw = self.pose
        p = msg.pose.pose
        p.position.x, p.position.y = x, y
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        v = msg.twist.twist
        v.linear.x, v.linear.y, v.angular.z = vx, vy, w
        for i in (0, 7, 35):
            msg.twist.covariance[i] = 0.005
            msg.pose.covariance[i] = 0.05
        self.odom.publish(msg)
        state = FourWheelSteeringStamped(header=msg.header)
        front_y, rear_y = vy + w * self.geometry[0] / 2, vy - w * self.geometry[0] / 2
        sign = -1.0 if vx < -1e-6 or (abs(vx) <= 1e-6 and rear_y < 0) else 1.0
        data = state.data
        data.speed = sign * math.hypot(vx, rear_y)
        data.front_steering_angle = math.atan2(sign * front_y, sign * vx)
        data.rear_steering_angle = math.atan2(sign * rear_y, sign * vx)
        if 0 < dt < 0.5:
            prev = self.previous[1]
            data.acceleration = (data.speed - prev.speed) / dt
            data.jerk = (data.acceleration - prev.acceleration) / dt
            for axle in ("front", "rear"):
                field = axle + "_steering_angle"
                delta = math.remainder(getattr(data, field) - getattr(prev, field), math.pi)
                setattr(data, field + "_velocity", delta / dt)
        self.previous = (t, data)
        self.state.publish(state)
