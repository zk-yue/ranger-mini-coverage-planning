"""Exercise installed ROS 2 launch files on localhost without sending motion commands."""

import os
import signal
import subprocess
import time
from contextlib import contextmanager

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray


@contextmanager
def bringup(mode):
    args = ["ros2", "launch", "ranger_bringup", "ranger.launch.py", f"mode:={mode}"]
    if mode != "preview":
        args.append("simulation:=true")
    process = subprocess.Popen(args, start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                raise


def check(mode, process):
    node = rclpy.create_node("ranger_smoke")
    seen = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = {"map": (OccupancyGrid, latched)}
    if mode != "mapping":
        topics["coverage_path"] = Path, latched
        topics["coverage_markers"] = MarkerArray, latched
    if mode != "preview":
        topics.update({"scan": (LaserScan, 1), "odom": (Odometry, 1)})
    for topic, (message, qos) in topics.items():
        node.create_subscription(
            message, topic, lambda msg, key=topic: seen.update({key: msg}), qos
        )
    deadline = time.monotonic() + 50

    def wait_for(condition, description):
        while not condition():
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"{mode}: waiting for {description}, observed {list(seen)}")
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        wait_for(lambda: topics.keys() <= seen.keys(), "published topics")
        grid = seen["map"]
        assert grid.info.width * grid.info.height == len(grid.data) > 0
        if mode != "mapping":
            path = seen["coverage_path"]
            assert path.header.frame_id == grid.header.frame_id == "map"
            assert len(path.poses) > 1
            assert {m.ns for m in seen["coverage_markers"].markers} == {
                "connectors",
                "stations",
                "charging",
            }
        if mode == "preview":
            client = node.create_client(Trigger, "/coverage_planner/execute")
            wait_for(client.service_is_ready, "preview guard")
            future = client.call_async(Trigger.Request())
            wait_for(future.done, "preview response")
            assert not future.result().success and future.result().message == "Execution disabled"
        else:
            assert len(seen["scan"].ranges) == 360
            assert seen["odom"].child_frame_id == "base_link"
            lifecycle = node.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
            wait_for(lifecycle.service_is_ready, "Nav2 lifecycle manager")
            while True:
                state = lifecycle.call_async(Trigger.Request())
                wait_for(state.done, "active Nav2")
                if state.result().success:
                    break
                time.sleep(0.25)
        print(f"PASS {mode}: {grid.info.width} x {grid.info.height}", flush=True)
    finally:
        node.destroy_node()


def main():
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    for mode, domain in zip(("preview", "navigation", "mapping"), (91, 92, 93), strict=True):
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        rclpy.init()
        try:
            with bringup(mode) as process:
                check(mode, process)
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
