"""Collect headless ROS 2 simulation data for the README animations."""

import argparse
import gzip
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as Route
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

OUTPUT = Path("build/demos").resolve()
GOAL = (9.35, 4.2)
DOMAINS = {"slam": 94, "navigation": 95, "mission": 97, "localization": 98}


def scene(name):
    """Draw two original worlds in bottom-left grid coordinates, 20 pixels per meter."""
    if name == "mission":
        grid = np.full((80, 110), 255, np.uint8)
        origin = -1.825
    else:
        grid = np.full((140, 240), 255, np.uint8)
        origin = -1.5
        grid[:73, 76:83] = 0
        grid[66:, 156:163] = 0
        grid[97:113, 27:54] = 0
        grid[119:, 106:131] = 0
        grid[25:49, 204:218] = 0
        grid[42:53, 110:125] = 0
    grid[:3] = grid[-3:] = grid[:, :3] = grid[:, -3:] = 0
    h, w = grid.shape
    folder = OUTPUT / name
    folder.mkdir(exist_ok=True, parents=True)
    (folder / "scene.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + grid[::-1].tobytes())
    metadata = dict(
        image="scene.pgm",
        resolution=0.05,
        origin=[origin, origin, 0.0],
        free_thresh=0.196,
        occupied_thresh=0.65,
        negate=0,
    )
    (folder / "scene.yaml").write_text(yaml.safe_dump(metadata))
    (folder / "mission.yaml").write_text(
        "coverage_planner:\n  ros__parameters:\n    spacing: 1.4\n"
    )
    if name == "mission":
        # The demonstration only needs a loose arrival tolerance at these widely spaced goals.
        nav = yaml.safe_load(Path("src/ranger_bringup/config/nav2.yaml").read_text())
        ctrl = nav["controller_server"]["ros__parameters"]
        for plugin in ("general_goal_checker", "FollowPath"):
            ctrl[plugin]["xy_goal_tolerance"] = 0.2
        ctrl["general_goal_checker"]["yaw_goal_tolerance"] = 0.42
        (folder / "nav2.yaml").write_text(yaml.safe_dump(nav))
    return folder


def points(msg):
    return [(p.pose.position.x, p.pose.position.y) for p in msg.poses]


class Recorder(Node):
    def __init__(self):
        super().__init__("demo_recorder")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.frames = []
        self.maps = []
        self.route = []
        self.plan = []
        self.odom = None
        self.scan = None
        self.particles = []
        self.create_subscription(OccupancyGrid, "map", self.update_map, latched)
        self.create_subscription(
            Route, "coverage_path", lambda m: setattr(self, "route", points(m)), latched
        )
        self.create_subscription(Route, "plan", lambda m: setattr(self, "plan", points(m)), 5)
        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "odom", m.pose.pose), 1)
        self.create_subscription(LaserScan, "scan", lambda m: setattr(self, "scan", m), 1)
        self.command = self.create_publisher(Twist, "cmd_vel", 1)

    def update_particles(self, msg):
        self.particles = [(p.pose.position.x, p.pose.position.y) for p in msg.particles]

    def update_map(self, msg):
        pos = msg.info.origin.position
        self.maps.append(
            dict(
                origin=[pos.x, pos.y],
                res=msg.info.resolution,
                w=msg.info.width,
                data=list(msg.data),
            )
        )

    def snapshot(self):
        if self.scan is None or not self.maps:
            return
        try:
            t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        except TransformException:
            return
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        ranges = [round(v, 3) if math.isfinite(v) else None for v in self.scan.ranges]
        self.frames.append(
            dict(
                pose=[t.translation.x, t.translation.y, yaw],
                scan=ranges,
                grid=len(self.maps) - 1,
                completed=self.log.read_text().count("Succeeded processing waypoint")
                if self.log
                else 0,
                plan=self.plan,
                particles=self.particles,
            )
        )

    def wait(self, ready, timeout=30):
        end = time.monotonic() + timeout
        while not ready():
            if time.monotonic() > end:
                raise TimeoutError("Timed out waiting for the simulator or Nav2")
            rclpy.spin_once(self, timeout_sec=0.05)

    def trigger(self, name):
        client = self.create_client(Trigger, name)
        self.wait(client.service_is_ready)
        future = client.call_async(Trigger.Request())
        self.wait(future.done)
        return future.result()

    def drive(self):
        # Follow a scripted path using the planar simulator's ideal odometry.
        for x, y in [
            (1.8, 0),
            (1.8, 3.55),
            (3.4, 3.55),
            (3.4, -0.1),
            (7.9, -0.1),
            (7.9, 4.2),
            GOAL,
        ]:
            start = time.monotonic()
            while True:
                p = self.odom.position
                dx, dy = x - p.x, y - p.y
                distance = math.hypot(dx, dy)
                if distance < 0.06:
                    break
                if time.monotonic() - start > 12:
                    raise TimeoutError(f"Blocked at {p}")
                speed = min(1.05, distance * 5)
                msg = Twist()
                msg.linear.x = dx * speed / distance
                msg.linear.y = dy * speed / distance
                self.command.publish(msg)
                tick = time.monotonic()
                self.wait(lambda tick=tick: time.monotonic() - tick > 0.05)
        self.command.publish(Twist())
        stop = time.monotonic() + 2.3
        self.wait(lambda: time.monotonic() > stop)

    def run(self, name, log):
        self.wait(lambda: self.odom is not None and self.maps and self.scan is not None)
        self.wait(lambda: self.trigger("/lifecycle_manager_navigation/is_active").success, 60)
        self.log = log if name == "mission" else None
        self.create_timer(0.1, self.snapshot)
        self.wait(lambda: self.frames)
        consumers = self.get_subscriptions_info_by_topic("/cmd_vel")
        if {info.node_name for info in consumers} != {"ranger_sim"}:
            raise RuntimeError(f"Unexpected cmd_vel subscribers: {consumers}")
        if name == "slam":
            self.drive()
        elif name == "localization":
            self.create_subscription(
                ParticleCloud, "particle_cloud", self.update_particles, qos_profile_sensor_data
            )
            initial = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
            self.wait(lambda: initial.get_subscription_count() > 0)
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.pose.orientation.w = 1.0
            pose.pose.covariance[0] = pose.pose.covariance[7] = 0.16
            pose.pose.covariance[35] = 0.04
            initial.publish(pose)
            self.wait(lambda: self.particles)
            self.drive()
        elif name == "navigation":
            client = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.wait(client.server_is_ready)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL
            goal.pose.pose.orientation.w = 1.0
            request = client.send_goal_async(goal)
            self.wait(request.done)
            if not request.result().accepted:
                raise RuntimeError("Nav2 rejected demo goal")
            result = request.result().get_result_async()
            self.wait(result.done, 150)
            if result.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError("Navigation failed")
        else:
            self.wait(lambda: len(self.route) == 6)
            reply = self.trigger("/coverage_planner/execute")
            if not reply.success:
                raise RuntimeError(reply.message)
            self.wait(lambda: "Coverage complete" in log.read_text(), 200)
            self.snapshot()
        return dict(frames=self.frames, maps=self.maps, route=self.route, goal=GOAL)


def capture(name):
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(DOMAINS[name]))
    folder = scene(name)
    log = folder / "launch.log"
    args = [
        "ros2",
        "launch",
        "ranger_bringup",
        "ranger.launch.py",
        "mode:=mapping" if name == "slam" else "mode:=navigation",
        "simulation:=true",
        f"map:={folder}/scene.yaml",
    ]
    if name == "mission":
        args.extend(
            [
                "enable_execution:=true",
                f"coverage_file:={folder}/mission.yaml",
                f"params_file:={folder}/nav2.yaml",
            ]
        )
    rclpy.init()
    node = Recorder()
    try:
        time.sleep(1)
        if set(node.get_node_names()) != {node.get_name()}:
            raise RuntimeError("Use an empty ROS domain")
        with log.open("w") as output:
            proc = subprocess.Popen(
                args, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
            )
            try:
                data = node.run(name, log)
                with gzip.open(folder / "data.json.gz", "wt") as target:
                    json.dump(data, target, allow_nan=False)
                print(name, len(data["frames"]), "frames", len(data["maps"]), "maps")
            finally:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(15)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("demo", choices=DOMAINS)
    capture(parser.parse_args().demo)
