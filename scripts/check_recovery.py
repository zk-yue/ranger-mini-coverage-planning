"""Interrupt and restart a 12-point Gazebo sweep in two isolated ROS domains."""

import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger


def exercise(node, process, progress, restart):
    states = []
    battery = []
    stopped = 0

    def motion(msg):
        nonlocal stopped
        v = msg.twist.twist
        speed = max(abs(v.linear.x), abs(v.linear.y), abs(v.angular.z))
        stopped = stopped + 1 if speed < 0.01 else 0

    node.create_subscription(Odometry, "odom", motion, qos_profile_sensor_data)

    def observe(msg):
        state = json.loads(msg.data)
        states.append(state)
        print(state, flush=True)

    node.create_subscription(
        String,
        "coverage_planner/mission_state",
        observe,
        QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(
        BatteryState,
        "battery_state",
        lambda m: battery.append(m.percentage),
        qos_profile_sensor_data,
    )

    def wait(condition, timeout=10):
        deadline = time.monotonic() + timeout
        while not condition():
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"Launch exited or timed out at {states[-1:]}")
            rclpy.spin_once(node, timeout_sec=0.1)
            if states and states[-1]["phase"] == "failed":
                raise RuntimeError("Mission failed")

    def call(name):
        client = node.create_client(Trigger, name)
        try:
            wait(client.service_is_ready)
            result = client.call_async(Trigger.Request())
            wait(result.done)
            return result.result()
        finally:
            node.destroy_client(client)

    def planner(name):
        result = call("coverage_planner/" + name)
        if not result.success:
            raise RuntimeError(result.message)

    wait(lambda: states and battery, 60)
    if states[-1]["total"] != 12 or states[-1]["phase"] != "idle":
        raise RuntimeError("Expected idle lab preview")
    wait(lambda: call("lifecycle_manager_navigation/is_active").success, 30)
    if [s.node_name for s in node.get_subscriptions_info_by_topic("cmd_vel")] != ["ranger_base"]:
        raise RuntimeError("Unexpected velocity subscribers")
    if not restart:
        planner("save_path")
        planner("execute")
        wait(lambda: states[-1]["completed"] >= 2, 90)
        planner("cancel")
        wait(lambda: states[-1]["phase"] == "canceled")
        # A cancellation request is acknowledged before the Nav2 action terminates.
        wait(lambda: call("coverage_planner/load_path").success)
        stopped = 0
        wait(lambda: stopped >= 10)
        saved = json.loads(progress.read_text())
        if saved["finished"] or saved["completed"] != 2:
            raise RuntimeError(f"Incorrect checkpoint {saved}")
        return

    planner("load_path")
    planner("resume")
    wait(lambda: states[-1]["phase"] == "complete" and battery[-1] == 1.0, 450)
    saved = json.loads(progress.read_text())
    phases = [s["phase"] for s in states]
    confirmed = list(dict.fromkeys(s["completed"] for s in states if s["phase"] != "idle"))
    if (
        confirmed != list(range(2, 13))
        or "charging" not in phases
        or "docking" not in phases
        or not saved["finished"]
        or saved["completed"] != 12
        or saved["recharges"] < 1
        or battery[-1] != 1.0
    ):
        raise RuntimeError(f"Unexpected recovery result {saved}")


def run(directory, restart):
    domain = 88 if restart else 87
    os.environ.update(
        ROS_LOCALHOST_ONLY="1",
        ROS_DOMAIN_ID=str(domain),
        IGN_PARTITION=f"ranger_recovery_{os.getpid()}_{domain}",
    )
    progress = directory / "progress.json"
    log = directory / f"launch-{domain}.log"
    print(f"Gazebo log at {log}", flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node("ranger_recovery_test")
    try:
        time.sleep(1)
        if node.get_node_names() != [node.get_name()]:
            raise RuntimeError(f"ROS domain {domain} is occupied")
        with log.open("w") as output:
            process = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "--noninteractive",
                    "ranger_gazebo",
                    "gazebo.launch.py",
                    "gui:=false",
                    "mode:=navigation",
                    "enable_execution:=true",
                    "recharge:=true",
                    "search:=dstar",
                    f"route_file:={directory / 'route.json'}",
                    f"checkpoint_file:={progress}",
                ],
                start_new_session=True,
                stdout=output,
                stderr=subprocess.STDOUT,
            )
            try:
                exercise(node, process, progress, restart)
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=25)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
                        raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    root = Path("build").resolve()
    root.mkdir(exist_ok=True)
    output = Path(tempfile.mkdtemp(dir=root, prefix="recovery-"))
    run(output, restart=False)
    run(output, restart=True)
    print("PASS interrupted, resumed, recharged and docked at 12/12")
