"""Read-only playback of archived experiment grids and tracks in RViz2."""

import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as Route
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import MarkerArray

from ranger_coverage.markers import overlays
from ranger_coverage.runtime import run


def experiment(name):
    if name not in ("costmap", "room"):
        raise ValueError("Unknown experiment")
    file = Path(get_package_share_directory("ranger_coverage")) / "history" / f"{name}.json"
    data = json.loads(file.read_text())
    rows = data["free"]
    # The offline experiment used top-down image coordinates. The ROS grid used
    # bottom-up costmap rows. Both are centered locally for read-only comparison.
    image = name == "room"
    if image:
        rows.reverse()
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = data["step"]
    grid.info.width = len(rows[0])
    grid.info.height = len(rows)
    grid.info.origin.position.x = -grid.info.width * data["step"] / 2
    grid.info.origin.position.y = -grid.info.height * data["step"] / 2
    grid.data = [0 if cell else 100 for row in rows for cell in row]

    def center(row, col):
        if image:
            row = grid.info.height - 1 - row
        return (
            grid.info.origin.position.x + (col + 0.5) * data["step"],
            grid.info.origin.position.y + (row + 0.5) * data["step"],
        )

    stations = sorted({center(row, col) for _, _, row, col, _ in data["docks"]})
    poses = []
    for row, col, dr, dc in data["route"]:
        if image:
            dr = -dr
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x, pose.pose.position.y = center(row, col)
        yaw = math.atan2(dr, dc)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        poses.append(pose)
    return grid, poses, stations


class Playback(Node):
    def __init__(self):
        super().__init__("history_playback")
        grid, self.poses, stations = experiment(
            self.declare_parameter("experiment", "costmap").value
        )
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", qos)
        self.track = self.create_publisher(Route, "coverage_path", qos)
        grid.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(grid)
        self.markers = self.create_publisher(MarkerArray, "coverage_markers", qos)
        self.markers.publish(overlays(grid.header, stations))
        self.route = Route(header=grid.header)
        self.timer = self.create_timer(0.05, self.advance)

    def advance(self):
        i = len(self.route.poses)
        self.route.poses.extend(self.poses[i : i + 4])
        self.route.header.stamp = self.get_clock().now().to_msg()
        self.track.publish(self.route)
        if len(self.route.poses) == len(self.poses):
            self.timer.cancel()


def main(args=None):
    run(Playback, args)
