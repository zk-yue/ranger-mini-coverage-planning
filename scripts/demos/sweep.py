"""Record the full bounded coverage route in the Gazebo lab."""

import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from gazebo import OUTPUT, Capture, picture
from nav_msgs.msg import Path as Route
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from sensor_msgs.msg import Image as Camera
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Sweep(Capture):
    def __init__(self, recharge):
        super().__init__("coverage")
        self.recharge = recharge
        self.folder = OUTPUT / ("recharge" if recharge else "coverage")
        self.log = self.folder / "launch.log"
        if recharge:
            self.create_subscription(
                BatteryState,
                "battery_state",
                lambda m: self.latest.update(battery=m),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                String,
                "coverage_planner/mission_state",
                lambda m: self.latest.update(state=json.loads(m.data)),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        self.create_subscription(
            Camera, "demo/survey", lambda m: self.latest.update(survey=m), qos_profile_sensor_data
        )
        self.create_subscription(
            Route,
            "coverage_path",
            lambda m: self.latest.update(route=m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def trigger(self, name):
        client = self.create_client(Trigger, name)
        try:
            self.wait(client.service_is_ready)
            result = client.call_async(Trigger.Request())
            self.wait(result.done)
            return result.result()
        finally:
            self.destroy_client(client)

    def collect(self):
        self.wait(
            lambda: all(
                k in self.latest for k in ("odom", "route", "survey", "scan", "joint_states")
            )
        )
        if self.recharge:
            self.wait(lambda: "battery" in self.latest and "state" in self.latest)
        route = [(m.pose.position.x, m.pose.position.y) for m in self.latest["route"].poses]
        if len(route) != 12 or len(set(route)) != 12:
            raise RuntimeError(f"Unexpected sample count {len(route)}")
        for _ in range(60):
            if self.trigger("lifecycle_manager_navigation/is_active").success:
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("Navigation unavailable")
        if {s.node_name for s in self.get_subscriptions_info_by_topic("cmd_vel")} != {
            "ranger_base"
        }:
            raise RuntimeError("Unexpected cmd_vel consumer")
        result = self.trigger("coverage_planner/execute")
        if not result.success:
            raise RuntimeError(result.message)
        # Invalidate the previous manifest before overwriting its numbered frames.
        (self.folder / "run.json").unlink(missing_ok=True)
        start = self.now()
        self.samples = []
        last = -1
        deadline = time.monotonic() + 450
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.now() - start - last < 0.20:
                continue
            last = self.now() - start
            pose = self.latest["odom"].pose.pose
            details = []
            if self.recharge:
                state = self.latest["state"]
                phase = state["phase"]
                if phase in ("failed", "canceled"):
                    raise RuntimeError(f"Mission stopped at {state}")
                done = phase == "complete"
                reached = state["completed"]
                battery = self.latest["battery"]
                details = [
                    phase,
                    state["checkpoint"],
                    state["recharges"],
                    battery.percentage,
                    battery.power_supply_status,
                ]
            else:
                log = self.log.read_text()
                done = "Coverage complete" in log
                reached = len(route) if done else log.count("Succeeded processing waypoint")
                if "missed waypoints:" in log or "Coverage canceled" in log:
                    raise RuntimeError("Mission stopped before all waypoints succeeded")
            sample = [last, pose.position.x, pose.position.y, reached, *details]
            if not self.samples or sample[3:5] != self.samples[-1][3:5]:
                print(f"{last:.1f}s  {reached}/{len(route)} {details}", flush=True)
            self.samples.append(sample)
            photo = picture(self.latest["survey"], (576, 432))
            photo.save(self.folder / f"{len(self.samples) - 1}.png", compress_level=1)
            if done:
                (self.folder / "run.json").write_text(
                    json.dumps(dict(route=route, samples=self.samples))
                )
                return
        raise TimeoutError("Coverage did not finish")


def record(recharge):
    os.environ.update(
        ROS_DOMAIN_ID="84", ROS_LOCALHOST_ONLY="1", IGN_PARTITION=f"coverage_{os.getpid()}"
    )
    config = Path(get_package_share_directory("ranger_gazebo")) / (
        "config/recharge.yaml" if recharge else "config/coverage_zone.yaml"
    )
    rclpy.init()
    node = Sweep(recharge)
    node.folder.mkdir(parents=True, exist_ok=True)
    try:
        time.sleep(1)
        if set(node.get_node_names()) != {node.get_name()}:
            raise RuntimeError("Domain 84 must be empty")
        with node.log.open("w") as log:
            proc = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "--noninteractive",
                    "ranger_gazebo",
                    "gazebo.launch.py",
                    "gui:=false",
                    "cameras:=survey",
                    "mode:=navigation",
                    "enable_execution:=true",
                    f"coverage_file:={config}",
                    f"recharge:={str(recharge).lower()}",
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--recharge", action="store_true")
    record(parser.parse_args().recharge)
