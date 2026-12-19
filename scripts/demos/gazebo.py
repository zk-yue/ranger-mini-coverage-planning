"""Capture live Fortress cameras, joint feedback and a Nav2 goal on an isolated simulator."""

import argparse
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from art import AMBER, MINT, MUTED, WHITE, Canvas, S, save
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as Route
from PIL import Image
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image as Camera
from sensor_msgs.msg import Imu, JointState, Joy, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from ranger_gazebo.controller import DRIVE, STEERING

OUTPUT = Path("build/demos/gazebo")
GOAL = (0.74, 0.58)
# Stage duration in simulation seconds, vx, vy, yaw rate.
STAGES = [
    ("Forward", 1.90, 0.34, 0.0, 0.0),
    ("Lateral", 2.15, 0.0, 0.31, 0.0),
    ("Pivot", 1.93, 0.0, 0.0, 0.86),
    ("Arc", 1.75, -0.22, 0.075, 0.66),
]


def picture(msg, size=None):
    image = Image.frombytes(
        "RGB", (msg.width, msg.height), bytes(msg.data), "raw", msg.encoding[:3].upper()
    )
    return image.resize(size, Image.Resampling.LANCZOS) if size else image


def draw_map(c, grid, pose, scan, path, coverage, mode):
    x, y, yaw = pose
    info = grid.info
    pixels = np.asarray(grid.data).reshape(-1, info.width)[::-1]
    palette = np.array([[12, 25, 42], [34, 64, 85], [151, 183, 204]], np.uint8)
    # Cartographer uses probabilities even for free space. Keep unknown cells dark.
    layer = Image.fromarray(palette[np.where(pixels < 0, 0, 1 + (pixels >= 50))])
    scale = 26

    def xy(a, b):
        return 927 + a * scale, 181 - b * scale

    ax, ay = xy(info.origin.position.x, info.origin.position.y + info.height * info.resolution)
    layer = layer.resize(
        (
            round(info.width * scale * info.resolution * S),
            round(info.height * scale * info.resolution * S),
        ),
        Image.Resampling.NEAREST,
    )
    c.image.paste(layer, (round(ax * S), round(ay * S)))
    if coverage:
        c.line([xy(p.pose.position.x, p.pose.position.y) for p in coverage.poses], "#6193CE", 1.6)
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r):
            continue
        angle = scan.angle_min + scan.angle_increment * i + yaw
        pt = xy(x + r * math.cos(angle), y + r * math.sin(angle))
        if i % 24 == 0:
            c.line([xy(x, y), pt], "#377877", 0.8)
        c.dot(*pt, 1.2, MINT)
    if path:
        c.line([xy(p.pose.position.x, p.pose.position.y) for p in path.poses], AMBER, 3)
    c.dot(*xy(*GOAL), 6, AMBER)
    c.dot(*xy(x, y), 5, WHITE)
    if coverage:
        c.text(768, 322, "Coverage preview", 18, "#83B5F5", "bold")
        c.text(1080, 322, f"{len(coverage.poses)} poses", 17, WHITE, anchor="rm")
    else:
        mapper = "Cartographer" if mode == "cartographer" else "SLAM Toolbox"
        c.text(768, 322, mapper, 20, WHITE, "bold")
    c.text(768, 359, "Laser returns", 17, MINT)
    c.text(1080, 359, f"{len(scan.ranges)} beams", 17, WHITE, anchor="rm")
    c.text(768, 396, "Nav2 goal", 17, AMBER)
    c.text(1080, 396, f"{GOAL[0]:.2f}, {GOAL[1]:.2f} m", 17, WHITE, anchor="rm")
    c.text(768, 433, "Distance", 17, MUTED)
    c.text(1080, 433, f"{math.hypot(x - GOAL[0], y - GOAL[1]):.2f} m", 17, WHITE, anchor="rm")


def draw_wheels(c, msg):
    pos = dict(zip(msg.name, msg.position, strict=True))
    vel = dict(zip(msg.name, msg.velocity, strict=True))
    for x, text in [(762, "WHEEL"), (873, "STEER"), (1002, "rad/s")]:
        c.text(x, 273, text, 16, MUTED)
    for j, wheel in enumerate(("FL", "FR", "RL", "RR")):
        y = 307 + j * 37
        angle = pos[STEERING[j]]
        c.text(763, y, wheel, 19, WHITE)
        c.line(
            [
                (825 - 13 * math.cos(angle), y + 13 * math.sin(angle)),
                (825 + 13 * math.cos(angle), y - 13 * math.sin(angle)),
            ],
            MINT,
            5,
        )
        c.text(935, y, f"{math.degrees(angle):+.0f}°", 19, MINT, anchor="rm")
        c.text(1070, y, f"{vel[DRIVE[j]]:+.2f}", 19, AMBER, anchor="rm")


def banner(photos):
    """Show one full turn of the actual base in the fixed oblique camera."""
    frames = []
    width, height = 564 * S, 352 * S
    fade = np.clip(np.linspace(0, 5, width), 0, 1)
    mask = Image.fromarray((255 * fade).astype(np.uint8)[None, :]).resize((width, height))
    for photo in photos:
        c = Canvas(1152, 352)
        # Fixed crop around the world origin on the 1440 x 810 sensor.
        crop = photo.crop((0, 121, 846, 649))
        c.image.paste(crop.resize((width, height)), (588 * S, 0), mask)
        for j in range(3):
            x = 60 + j * 16
            c.poly([(x, 96), (x + 10, 96), (x + 21, 72), (x + 11, 72)], MINT)
        c.text(128, 85, "4WIS  /  4WID", 21, MINT)
        c.text(55, 164, "Ranger Mini", 72, WHITE, "bold")
        c.text(61, 234, "SLAM, navigation and coverage planning", 23, "#B9CDE0", "regular")
        c.box(62, 279, 74, 3, MINT)
        c.text(153, 280, "ROS 2 HUMBLE   ·   GAZEBO FORTRESS", 17, MUTED)
        frames.append(c.finish())
    save("ranger", frames, 80, 0)


def draw_fusion(c, feedback):
    wheel, imu, estimate, truth = feedback
    linear = wheel.twist.twist.linear
    p, q = estimate.pose.pose.position, truth.pose.pose.position
    readings = [
        ("Wheel speed", f"{math.hypot(linear.x, linear.y):.2f} m/s", MINT),
        ("IMU yaw rate", f"{imu.angular_velocity.z:+.2f} rad/s", AMBER),
        ("EKF X", f"{p.x:+.3f} m", WHITE),
        ("EKF Y", f"{p.y:+.3f} m", WHITE),
        ("Gazebo offset", f"{math.hypot(p.x - q.x, p.y - q.y) * 100:.1f} cm", MINT),
    ]
    for i, (label, value, color) in enumerate(readings):
        c.text(764, 275 + i * 41, label, 18, MUTED)
        c.text(1080, 275 + i * 41, value, 18, color, anchor="rm")


def render(data, mode, feedback):
    frames = []
    titles = {
        "base": "ros2_control",
        "fusion": "Joy input   /   Wheel + IMU fusion",
        "mapping": "SLAM + Nav2",
        "navigation": "AMCL + Nav2",
        "cartographer": "Cartographer + Nav2",
    }
    chosen = np.linspace(0, len(data) - 1, min(100, len(data)), dtype=int)
    for n, i in enumerate(chosen):
        tag, photo, top, js, pose, grid, scan, path, coverage = data[i]
        c = Canvas(1104, 508)
        c.text(24, 32, "GAZEBO   /   RANGER MINI", 18, MINT)
        c.text(370, 32, titles[mode], 18, MUTED)
        c.text(1080, 32, tag, 23, WHITE, "bold", anchor="rm")
        c.image.paste(photo.resize((720 * S, 405 * S)), (20 * S, 60 * S))
        if mode in ("base", "fusion"):
            c.image.paste(top.resize((320 * S, 180 * S)), (762 * S, 60 * S))
            if mode == "fusion":
                draw_fusion(c, feedback[i])
            else:
                draw_wheels(c, js)
        else:
            draw_map(c, grid, pose, scan, path, coverage, mode)
        c.box(20, 484, 1064, 3, "#263B51")
        c.box(20, 484, 1064 * (n + 1) / len(chosen), 3, MINT)
        frames.append(c.finish())
    save("gazebo-" + mode, frames, 80)


class Capture(Node):
    def __init__(self, mode):
        super().__init__("fortress_capture")
        self.mode = mode
        self.latest = {}
        self.samples = []
        self.feedback = []
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        topics = {
            "demo/oblique": Camera,
            "demo/overhead": Camera,
            "joint_states": JointState,
            "odom": Odometry,
            "scan": LaserScan,
        }
        if mode in ("mapping", "navigation", "cartographer"):
            topics.update({"map": OccupancyGrid, "plan": Route})
        if mode == "fusion":
            topics.update({"wheel/odom": Odometry, "imu": Imu, "ground_truth": Odometry})
            self.joy = self.create_publisher(Joy, "joy", 1)
        if mode == "navigation":
            topics["coverage_path"] = Route
        for topic, kind in topics.items():
            qos = qos_profile_sensor_data
            if topic in ("map", "coverage_path"):
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(
                kind, topic, lambda m, key=topic: self.latest.update({key: m}), qos
            )
        self.velocity = self.create_publisher(Twist, "cmd_vel", 1)
        self.last = -1

    def wait(self, predicate, timeout=45):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > end:
                raise TimeoutError(f"Missing simulated data, received {list(self.latest)}")
            rclpy.spin_once(self, timeout_sec=0.05)

    def now(self):
        stamp = self.latest["odom"].header.stamp
        return stamp.sec + stamp.nanosec * 1e-9

    def sample(self, tag, force=False):
        if not force and self.now() - self.last < 0.09:
            return
        d = self.latest
        pose = None
        if self.mode == "fusion":
            self.feedback.append((d["wheel/odom"], d["imu"], d["odom"], d["ground_truth"]))
        elif self.mode != "base":
            try:
                t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
            except TransformException:
                return
            pose = t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)
        self.last = self.now()
        self.samples.append(
            (
                tag,
                picture(d["demo/oblique"], (720, 405)),
                picture(d["demo/overhead"], (320, 180)),
                d["joint_states"],
                pose,
                d.get("map"),
                d["scan"],
                d.get("plan"),
                d.get("coverage_path"),
            )
        )

    def pivot(self):
        msg = Twist()
        msg.angular.z = 0.36
        start = self.now()
        previous = angle = 0.0
        steps = 64
        while len(self.samples) < steps:
            if self.now() - start > 25:
                raise TimeoutError("The robot did not complete the banner turn")
            self.velocity.publish(msg)
            tick = self.now()
            self.wait(lambda tick=tick: self.now() - tick >= 0.03, 5)
            q = self.latest["odom"].pose.pose.orientation
            yaw = 2 * math.atan2(q.z, q.w)
            angle += math.remainder(yaw - previous, math.tau)
            previous = yaw
            # Wait for steering to align before sampling at even yaw increments.
            if angle >= 0.12 + math.tau * len(self.samples) / steps:
                self.samples.append(picture(self.latest["demo/oblique"]))
        self.velocity.publish(Twist())

    def drive(self):
        for label, duration, vx, vy, w in STAGES:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, w
            step = self.now()
            while self.now() - step < duration:
                if self.mode == "fusion":
                    self.joy.publish(
                        Joy(
                            axes=[vy / 0.4, vx / 0.4, 0.0, min(1.0, w / 0.8)],
                            buttons=[0, 0, 0, 0, 1],
                        )
                    )
                else:
                    self.velocity.publish(msg)
                tick = self.now()
                self.wait(lambda tick=tick: self.now() - tick > 0.032, 5)
                self.sample(label)
            print(label, self.latest["odom"].pose.pose, flush=True)
        # Leave the command stream idle to exercise the simulated-time watchdog.
        end = self.now() + 0.8
        self.wait(lambda: self.now() > end, 5)
        js = self.latest["joint_states"]
        if not all(abs(js.velocity[js.name.index(j)]) < 0.05 for j in DRIVE):
            raise RuntimeError("Drive wheels still moving after the command timeout")
        self.sample("Stopped", True)

    def navigate(self):
        service = self.create_client(Trigger, "lifecycle_manager_navigation/is_active")
        self.wait(service.service_is_ready)
        for _ in range(60):
            result = service.call_async(Trigger.Request())
            self.wait(result.done)
            if result.result().success:
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("Nav2 not active")
        self.wait(lambda: "map" in self.latest)
        if self.mode == "navigation":
            self.wait(lambda: "coverage_path" in self.latest and self.latest["coverage_path"].poses)
        client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.wait(client.server_is_ready)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL
        goal.pose.pose.orientation.w = 1.0
        request = client.send_goal_async(goal)
        self.wait(request.done)
        if not request.result().accepted:
            raise RuntimeError("Goal rejected")
        response = request.result().get_result_async()
        self.create_timer(0.1, lambda: self.sample("NavigateToPose"))
        self.wait(response.done, 60)
        if response.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError("Navigation did not complete")
        self.sample("Goal reached", True)
        print("Nav2 succeeded", self.samples[-1][4], flush=True)

    def collect(self):
        self.wait(
            lambda: all(
                k in self.latest
                for k in ("odom", "joint_states", "scan", "demo/oblique", "demo/overhead")
            )
        )
        self.wait(
            lambda: self.count_subscribers("drive_controller/commands") == 1
            and self.count_subscribers("steering_controller/commands") == 1
        )
        if {s.node_name for s in self.get_subscriptions_info_by_topic("cmd_vel")} != {
            "ranger_base"
        }:
            raise RuntimeError("Unexpected cmd_vel consumer")
        if self.mode == "banner":
            self.pivot()
        elif self.mode in ("base", "fusion"):
            if self.mode == "fusion":
                self.wait(
                    lambda: all(k in self.latest for k in ("ground_truth", "imu", "wheel/odom"))
                    and self.joy.get_subscription_count() > 0
                )
                if [s.node_name for s in self.get_subscriptions_info_by_topic("joy")] != [
                    "ranger_teleop"
                ]:
                    raise RuntimeError("Unexpected joystick consumer")
            self.drive()
            if self.mode == "fusion":
                point = self.latest["ground_truth"].pose.pose.position
                if math.hypot(point.x, point.y) < 0.35:
                    raise RuntimeError("Joystick drive did not move the base")
        else:
            self.navigate()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "mode", choices=["banner", "base", "mapping", "navigation", "cartographer", "fusion"]
    )
    mode = parser.parse_args().mode
    os.environ.update(
        ROS_DOMAIN_ID="84", ROS_LOCALHOST_ONLY="1", IGN_PARTITION=f"demo_{os.getpid()}"
    )
    launch_args = {
        "banner": ["mode:=base"],
        "fusion": ["mode:=base", "control:=external_joy", "ekf:=true"],
        "cartographer": ["mode:=mapping", "backend:=cartographer"],
    }.get(mode, [f"mode:={mode}"])
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Capture(mode)
    try:
        time.sleep(1)
        if set(node.get_node_names()) != {node.get_name()}:
            raise RuntimeError("Domain 84 must be empty")
        with (OUTPUT / f"{mode}.log").open("w") as log:
            proc = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "--noninteractive",
                    "ranger_gazebo",
                    "gazebo.launch.py",
                    "gui:=false",
                    "cameras:=true",
                    *launch_args,
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                node.collect()
            finally:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                    raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if mode == "banner":
        banner(node.samples)
    else:
        render(node.samples, mode, node.feedback)


if __name__ == "__main__":
    main()
