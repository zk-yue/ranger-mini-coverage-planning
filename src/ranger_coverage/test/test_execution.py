"""Check the interface between Nav2 results, the battery monitor and the sweep."""

from unittest.mock import Mock

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

from ranger_coverage.node import CoveragePlanner


@pytest.fixture
def planner(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "90")
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "range_m:=10.0",
            "-p",
            "stations:=[1.5, 1.5]",
            "-p",
            "use_sim_time:=true",
            "-p",
            "enable_execution:=true",
        ]
    )
    node = CoveragePlanner()
    try:
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.width = 5
        grid.info.height = 3
        grid.info.resolution = 1.0
        grid.data = [0] * 15
        node.on_map(grid)
        assert len(node.path.poses) == 3
        node.client = Mock()
        node.on_odom(Odometry())
        node.odom.pose.pose.position.x = node.odom.pose.pose.position.y = 1.5
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def success(planner, missed=()):
    result = Mock()
    result.exception.return_value = None
    result.result.return_value.status = GoalStatus.STATUS_SUCCEEDED
    result.result.return_value.result.missed_waypoints = missed
    planner.on_result(result)


def test_missed_waypoint_stops_sweep(planner):
    assert not planner.execute(None, Trigger.Response()).success
    planner.on_battery(BatteryState(present=True, percentage=0.9))
    assert planner.execute(None, Trigger.Response()).success
    assert not planner.execute(None, Trigger.Response()).success
    success(planner, [0])
    assert not planner.busy and planner.mission.phase == "failed"
    assert planner.mission.completed == 0
    planner.client.send_goal_async.assert_called_once()


def test_stale_data_cancels_and_late_success_is_ignored(planner):
    planner.on_battery(BatteryState(present=True, percentage=0.9))
    assert planner.execute(None, Trigger.Response()).success
    planner.goal = Mock()
    planner.get_clock = Mock()
    planner.get_clock.return_value.now.return_value = Time(seconds=2)
    planner.monitor()
    planner.goal.cancel_goal_async.assert_called_once()
    success(planner)
    assert not planner.busy and planner.mission.phase == "failed"
    assert planner.mission.completed == 0


def test_cancel_while_charging_prevents_departure(planner):
    planner.on_battery(BatteryState(present=True, percentage=0.2))
    assert planner.execute(None, Trigger.Response()).success
    success(planner)
    assert planner.busy and planner.mission.phase == "charging"
    assert planner.cancel(None, Trigger.Response()).success
    planner.on_battery(
        BatteryState(
            present=True, percentage=1.0, power_supply_status=BatteryState.POWER_SUPPLY_STATUS_FULL
        )
    )
    planner.monitor()
    assert not planner.busy and planner.mission.phase == "canceled"
    planner.client.send_goal_async.assert_called_once()


def test_charge_timeout_and_cached_full_message(planner):
    planner.on_battery(BatteryState(present=True, percentage=0.2))
    assert planner.execute(None, Trigger.Response()).success
    success(planner)
    planner.on_battery(
        BatteryState(
            present=True, percentage=1.0, power_supply_status=BatteryState.POWER_SUPPLY_STATUS_FULL
        )
    )
    # The sample is no newer than the docking request.
    planner.monitor()
    assert planner.busy and planner.mission.phase == "charging"
    now = planner.wait_since + rclpy.duration.Duration(seconds=31)
    planner.get_clock = Mock()
    planner.get_clock.return_value.now.return_value = now
    planner.battery.header.stamp = planner.odom.header.stamp = now.to_msg()
    planner.battery.percentage = 0.5
    planner.monitor()
    assert not planner.busy and planner.mission.phase == "failed"
    planner.client.send_goal_async.assert_called_once()


def test_checkpoint_survives_controller_reset_and_refuses_completed(planner, tmp_path):
    planner.checkpoint_file = str(tmp_path / "progress.json")
    planner.route_file = str(tmp_path / "route.json")
    planner.on_battery(BatteryState(present=True, percentage=1.0))
    assert planner.save_path(None, Trigger.Response()).success
    assert planner.execute(None, Trigger.Response()).success
    success(planner)
    assert planner.cancel(None, Trigger.Response()).success
    success(planner)
    assert planner.load_path(None, Trigger.Response()).success
    assert planner.mission.completed == 0
    assert planner.resume(None, Trigger.Response()).success
    assert planner.mission.completed == 1 and planner.mission.phase == "charging"
    planner.mission.phase = "complete"
    planner.checkpoint()
    planner.busy = False
    assert not planner.resume(None, Trigger.Response()).success


def test_costmap_republish_does_not_cancel_unchanged_route(planner):
    planner.costmap = True
    planner.on_battery(BatteryState(present=True, percentage=1.0))
    assert planner.execute(None, Trigger.Response()).success
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = 5
    grid.info.height = 3
    grid.info.resolution = 1.0
    grid.data = [1] * 15
    planner.on_map(grid)
    assert not planner.cancel_requested
    grid.data[9] = 100
    planner.on_map(grid)
    assert planner.cancel_requested
    success(planner)
    assert not planner.busy


def test_repeat_only_after_success_and_never_after_cancel(planner):
    planner.mission = None
    planner.repeat = True
    assert planner.execute(None, Trigger.Response()).success
    success(planner)
    assert planner.busy and planner.client.send_goal_async.call_count == 2
    assert planner.cancel(None, Trigger.Response()).success
    success(planner)
    assert not planner.busy and planner.client.send_goal_async.call_count == 2
    assert planner.execute(None, Trigger.Response()).success
    success(planner, [1])
    assert not planner.busy and planner.client.send_goal_async.call_count == 3


def test_unknown_fill_disables_execution_even_with_execution_enabled(planner):
    planner.fill_unknown = True
    planner.on_battery(BatteryState(present=True, percentage=1.0))
    assert not planner.execute(None, Trigger.Response()).success
    planner.client.send_goal_async.assert_not_called()
