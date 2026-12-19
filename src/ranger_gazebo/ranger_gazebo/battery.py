"""Accelerated distance-based battery and contactless charging pads for the Gazebo lab."""

import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from ranger_coverage.runtime import run


class Battery:
    def __init__(self, stations, range_m, initial, rate):
        if (
            not stations
            or not 0 < initial <= 1
            or not all(math.isfinite(x) and x > 0 for x in (range_m, rate))
        ):
            raise ValueError("Invalid battery configuration")
        self.stations = stations
        self.range_m = range_m
        self.rate = rate
        self.level = initial
        self.previous = None
        self.still = 0.0

    def update(self, stamp, point, angular_rate, requested):
        if self.previous is None:
            self.previous = (stamp, point)
        tick, old = self.previous
        self.previous = (stamp, point)
        dt = stamp - tick
        distance = math.dist(point, old)
        self.level = max(0.0, self.level - distance / self.range_m)
        on_pad = any(math.dist(point, p) <= 0.24 for p in self.stations)
        if (
            requested
            and on_pad
            and 0 < dt < 0.5
            and distance / dt < 0.015
            and abs(angular_rate) < 0.04
        ):
            self.still += dt
        else:
            self.still = 0.0
        if self.still >= 0.6:
            self.level = min(1.0, self.level + dt * self.rate)
            return (
                BatteryState.POWER_SUPPLY_STATUS_FULL
                if self.level >= 1
                else BatteryState.POWER_SUPPLY_STATUS_CHARGING
            )
        return BatteryState.POWER_SUPPLY_STATUS_DISCHARGING


class LabBattery(Node):
    def __init__(self):
        super().__init__("lab_battery")
        pads = self.declare_parameter("stations", rclpy.Parameter.Type.DOUBLE_ARRAY).value
        self.battery = Battery(
            list(zip(pads[::2], pads[1::2], strict=True)),
            self.declare_parameter("range_m", 10.0).value,
            self.declare_parameter("initial_fraction", 1.0).value,
            self.declare_parameter("charge_per_second", 0.12).value,
        )
        self.requested = False
        self.last = -1.0
        self.pub = self.create_publisher(BatteryState, "battery_state", 5)
        self.create_subscription(Odometry, "odom", self.update, qos_profile_sensor_data)
        self.create_subscription(
            String,
            "coverage_planner/mission_state",
            self.phase,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def phase(self, msg):
        self.requested = json.loads(msg.data)["phase"] in ("charging", "docking")

    def update(self, msg):
        t = msg.header.stamp
        stamp = t.sec + t.nanosec * 1e-9
        p = msg.pose.pose.position
        status = self.battery.update(stamp, (p.x, p.y), msg.twist.twist.angular.z, self.requested)
        if 0 <= stamp - self.last < 0.09:
            return
        self.last = stamp
        state = BatteryState()
        state.header.stamp = t
        state.header.frame_id = "base_link"
        state.present = True
        state.percentage = self.battery.level
        state.power_supply_status = status
        state.voltage = state.temperature = state.current = math.nan
        state.charge = state.capacity = state.design_capacity = math.nan
        self.pub.publish(state)


def main(args=None):
    run(LabBattery, args)
