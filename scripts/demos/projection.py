"""Feed a synthetic rotating cloud through ROS 2 pointcloud_to_laserscan."""

import math
import os
import subprocess
import time

import numpy as np
import rclpy
from art import AMBER, MINT, MUTED, Canvas, save
from rclpy.qos import qos_profile_sensor_data
from ros2run.api import get_executable_path
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header


def cloud(phase):
    # Vertical layers of a rectangular room and an overhead beam outside the scan band.
    xs = np.arange(-2.6, 2.61, 0.10)
    ys = np.arange(-1.9, 1.91, 0.1)
    walls = [
        (x, y, z)
        for z in np.arange(-0.55, 0.72, 0.14)
        for x, y in [(x, y) for x in xs for y in (-1.9, 1.9)]
        + [(x, y) for y in ys for x in (-2.6, 2.6)]
    ]
    beam = [(x, y, z) for x in xs for y in (-0.3, 0.3) for z in (0.6, 0.74)]
    points = np.array(walls + beam)
    points[:, 0] -= 0.65 * math.cos(phase)
    points[:, 1] -= 0.45 * math.sin(phase)
    c, s = math.cos(phase), math.sin(phase)
    return points @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def render(points, scan, phase):
    c = Canvas()
    c.header("02", "Cloud to scan", "-0.10  TO  +0.20 m")
    c.text(154, 83, "PointCloud2", 16, MUTED, anchor="mm")
    c.text(484, 83, "LaserScan", 16, MUTED, anchor="mm")
    c.arrow(303, 214, 0, 30, MUTED)
    for x, y, z in sorted(points, key=lambda p: p[2]):
        kept = -0.1 <= z <= 0.2
        c.dot(
            162 + 32 * x, 218 - 19 * y - 62 * z, 1.65 if kept else 1.2, MINT if kept else "#A27950"
        )
    for r in (32, 64, 96, 122):
        c.dot(482, 222, r, None, "#29475C")
    for k, r in enumerate(scan.ranges):
        if math.isfinite(r):
            a = scan.angle_min + scan.angle_increment * k
            end = (482 + 32 * r * math.cos(a), 222 - 32 * r * math.sin(a))
            if k % 8 == 0:
                c.line([(482, 222), end], "#2D6976")
            c.dot(*end, 2, MINT)
    c.robot(482, 222, 0)
    c.footer((AMBER, "Outside height band"), (MINT, "Selected returns"), phase / math.tau)
    return c.finish()


def main():
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="99")
    executable = get_executable_path(
        package_name="pointcloud_to_laserscan", executable_name="pointcloud_to_laserscan_node"
    )
    rclpy.init()
    node = rclpy.create_node("cloud_recorder", namespace="/readme")
    scans = []
    node.create_subscription(LaserScan, "scan", scans.append, qos_profile_sensor_data)
    pub = node.create_publisher(PointCloud2, "cloud_in", 1)
    args = [
        executable,
        "--ros-args",
        "-r",
        "__ns:=/readme",
        "-p",
        "min_height:=-0.1",
        "-p",
        "max_height:=0.2",
        "-p",
        "range_min:=0.2",
        "-p",
        "range_max:=20.0",
    ]
    proc = subprocess.Popen(args)
    frames = []
    try:
        for i in range(48):
            phase = math.tau * i / 48
            points = cloud(phase)
            stamp = node.get_clock().now().to_msg()
            msg = create_cloud_xyz32(
                Header(stamp=stamp, frame_id="lidar"), points.astype(np.float32)
            )
            deadline = time.monotonic() + 10
            while not scans or scans[-1].header.stamp != stamp:
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise TimeoutError("Missing laser projection")
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.15)
            assert sum(map(math.isfinite, scans[-1].ranges)) > 80
            frames.append(render(points, scans[-1], phase))
    finally:
        proc.terminate()
        proc.wait(timeout=10)
        node.destroy_node()
        rclpy.try_shutdown()
    save("projection", frames, 120, 0)


if __name__ == "__main__":
    main()
