"""Publish a latched coverage preview and execute one reviewed plan on request."""

import json
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from ranger_coverage import storage
from ranger_coverage.dstar import DStarLite
from ranger_coverage.markers import overlays
from ranger_coverage.mission import Mission
from ranger_coverage.planner import Grid, fill_enclosed_unknown, plan
from ranger_coverage.runtime import run


class CoveragePlanner(Node):
    def __init__(self):
        super().__init__("coverage_planner")
        self.declare_parameters(
            "",
            [
                ("sweep_axis", "horizontal"),
                ("search", "bfs"),
                ("dock_policy", "network"),
                ("route_file", "~/.ros/ranger/route.json"),
                ("checkpoint_file", ""),
                ("use_costmap", False),
                ("fill_unknown", False),
                ("repeat", False),
                ("spacing", 0.65),
                ("clearance", 0.40),
                ("free_threshold", 20),
                ("bounds", rclpy.Parameter.Type.DOUBLE_ARRAY),
                ("fixed_yaw", rclpy.Parameter.Type.DOUBLE),
                ("start_x", 0.0),
                ("start_y", 0.0),
                ("stations", rclpy.Parameter.Type.DOUBLE_ARRAY),
                ("battery_steps", 0),
                ("range_m", 0.0),
                ("reserve", 0.11),
                ("enable_execution", False),
            ],
        )
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(Path, "coverage_path", qos)
        self.markers = self.create_publisher(MarkerArray, "coverage_markers", qos)
        self.range_m = self.get_parameter("range_m").value
        self.search = self.get_parameter("search").value
        self.repair = (
            DStarLite({}, [], diagonal=self.search == "dstar8")
            if self.search in ("dstar", "dstar8")
            else None
        )
        self.repeat = self.get_parameter("repeat").value
        self.fill_unknown = self.get_parameter("fill_unknown").value
        self.costmap = self.get_parameter("use_costmap").value
        self.route_file = self.get_parameter("route_file").value
        self.checkpoint_file = self.get_parameter("checkpoint_file").value
        storage.validate_paths(self.route_file, self.checkpoint_file)
        self.approaching_checkpoint = False
        self.cursor = 0
        self.identity = None
        self.mission = None
        self.battery = self.odom = None
        self.wait_since = None
        if self.range_m:
            if not self.get_parameter("use_sim_time").value:
                raise ValueError("Live battery mode requires Gazebo simulation time")
            self.state_pub = self.create_publisher(String, "~/mission_state", qos)
            self.create_subscription(
                BatteryState, "battery_state", self.on_battery, qos_profile_sensor_data
            )
            self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
            self.create_timer(0.1, self.monitor)
        self.path = Path()
        self.busy = False
        self.goal = None
        self.cancel_requested = False
        self.client = ActionClient(self, FollowWaypoints, "follow_waypoints")
        self.create_service(Trigger, "~/execute", self.execute)
        self.create_service(Trigger, "~/cancel", self.cancel)
        self.create_service(Trigger, "~/save_path", self.save_path)
        self.create_service(Trigger, "~/load_path", self.load_path)
        self.create_service(Trigger, "~/resume", self.resume)
        source = "global_costmap/costmap" if self.costmap else "map"
        self.create_subscription(OccupancyGrid, source, self.on_map, qos)

    def on_map(self, msg):
        path = Path()
        path.header.frame_id = msg.header.frame_id
        path.header.stamp = self.get_clock().now().to_msg()
        try:
            if not path.header.frame_id:
                raise ValueError("Map frame is empty")
            info = msg.info
            p, q = info.origin.position, info.origin.orientation
            if (
                abs(q.x) > 1e-6
                or abs(q.y) > 1e-6
                or not math.isclose(math.hypot(q.z, q.w), 1.0, abs_tol=1e-5)
            ):
                raise ValueError("Expected a normalized, planar map orientation")
            values = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
            grid = Grid(
                info.resolution,
                (p.x, p.y, 2 * math.atan2(q.z, q.w)),
                self.get_parameter("spacing").value,
                self.get_parameter("clearance").value,
                self.get_parameter("free_threshold").value,
                tuple(self.get_parameter_or("bounds").value or []),
            )
            if self.fill_unknown:
                values = fill_enclosed_unknown(values, grid.free_threshold)
            # Nav2 republishes full costmaps periodically. Ignore changes that leave
            # the thresholded collision mask unchanged.
            identity = storage.map_id(
                path.header.frame_id, grid, (values < 0) | (values > grid.free_threshold)
            )
            if self.costmap and identity == self.identity:
                return
            if self.busy:
                self.get_logger().warning("Map changed, canceling the previous plan")
                self.request_cancel()
            start = (self.get_parameter("start_x").value, self.get_parameter("start_y").value)
            coords = self.get_parameter_or("stations").value or []
            stations = tuple(zip(coords[::2], coords[1::2], strict=True))
            result = plan(
                values,
                grid,
                start,
                () if self.range_m else stations,
                self.get_parameter("battery_steps").value,
                fixed_yaw=self.get_parameter_or("fixed_yaw").value,
                axis=self.get_parameter("sweep_axis").value,
                search=self.search,
                dock_policy=self.get_parameter("dock_policy").value,
            )
            self.grid, self.data, self.reference, self.stations = grid, values, result, stations
            self.identity = identity
            self.publish_route(path, result)
        except ValueError as exc:
            if self.busy:
                self.request_cancel()
            self.mission = None
            self.identity = None
            self.path = path
            self.publisher.publish(path)
            self.markers.publish(overlays(path.header))
            self.get_logger().error(f"Cannot plan: {exc}")

    def publish_route(self, path, result):
        self.mission = None
        if self.range_m:
            self.mission = Mission(
                self.data,
                self.grid,
                result,
                self.stations,
                self.range_m,
                self.get_parameter("reserve").value,
                self.search,
                self.repair,
                self.get_parameter("dock_policy").value,
            )
        self.route = result
        self.run_id = storage.digest(
            [
                self.identity,
                result.poses,
                self.stations,
                self.range_m,
                self.get_parameter("reserve").value,
                self.get_parameter("battery_steps").value,
                self.get_parameter("dock_policy").value,
            ]
        )
        for x, y, yaw in result.poses:
            pose = PoseStamped()
            pose.header.frame_id = path.header.frame_id
            # Zero timestamp requests the latest TF even during long missions.
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(pose)
        energy = (
            "live battery monitoring" if self.mission else f"{result.recharges} simulated recharges"
        )
        self.get_logger().info(
            f"{len(path.poses)} waypoints, {result.visited} distinct planned samples, "
            f"{result.length:.2f} m, {result.revisits} revisits, "
            f"{result.skipped} disconnected, {energy}"
        )
        self.path = path
        self.publisher.publish(path)
        if self.mission:
            self.publish_state()
        else:
            self.markers.publish(overlays(path.header, self.stations, result))

    def save_path(self, request, response):
        if not self.identity:
            response.message = "No valid path"
            return response
        try:
            storage.write(
                self.route_file,
                dict(
                    version=1,
                    id=self.identity,
                    frame=self.path.header.frame_id,
                    poses=self.route.poses,
                ),
            )
            response.success = True
            response.message = self.route_file
        except (OSError, ValueError) as exc:
            response.message = str(exc)
        return response

    def load_path(self, request, response):
        if self.busy or not self.identity:
            response.message = "Wait for an idle planner with a valid map"
            return response
        try:
            route = storage.replay(
                storage.read(self.route_file, self.identity),
                self.data,
                self.grid,
                self.reference,
                diagonal=self.search == "dstar8",
            )
            if self.get_parameter("battery_steps").value and self.reference.poses != route.poses:
                raise ValueError("Offline charging requires identical detours")
            path = Path()
            path.header.frame_id = self.path.header.frame_id
            path.header.stamp = self.get_clock().now().to_msg()
            self.publish_route(path, route)
            response.success = True
            response.message = "Loaded preview. Call execute or resume after review."
        except (OSError, ValueError) as exc:
            response.message = str(exc)
        return response

    def resume(self, request, response):
        return self.execute(request, response, resume=True)

    def checkpoint(self):
        if not self.checkpoint_file:
            return
        m = self.mission
        storage.write(
            self.checkpoint_file,
            dict(
                version=1,
                id=self.run_id,
                completed=m.completed if m else self.cursor,
                recharges=m.recharges if m else 0,
                finished=m.phase == "complete" if m else self.cursor == len(self.path.poses),
            ),
        )

    def execute(self, request, response, resume=False):
        if not self.get_parameter("enable_execution").value:
            response.message = "Execution disabled"
        elif self.fill_unknown:
            response.message = "Filled unknown space is for preview only"
        elif self.busy:
            response.message = "Mission already active"
        elif not self.path.poses:
            response.message = "No valid coverage path"
        elif not self.client.server_is_ready():
            response.message = "Nav2 follow_waypoints unavailable"
        else:
            try:
                completed = charges = 0
                if resume:
                    if not self.checkpoint_file:
                        raise ValueError("Set checkpoint_file to enable restart recovery")
                    saved = storage.read(self.checkpoint_file, self.run_id)
                    completed, charges = saved.get("completed"), saved.get("recharges")
                    if (
                        saved.get("finished") is not False
                        or type(completed) is not int
                        or not 0 < completed <= len(self.path.poses)
                        or type(charges) is not int
                        or charges < 0
                        or (not self.mission and completed == len(self.path.poses))
                    ):
                        raise ValueError("No unfinished checkpoint")
                if self.mission:
                    level = self.level()
                    p = self.odom.pose.pose.position
                    if resume:
                        self.mission.restore(completed, charges, level, (p.x, p.y))
                    else:
                        self.mission.start(level, (p.x, p.y))
                self.cursor = completed
                self.approaching_checkpoint = resume and not self.mission
                if not resume:
                    self.checkpoint()
            except (ValueError, OSError) as exc:
                response.message = str(exc)
                return response
            self.busy = True
            self.cancel_requested = False
            self.dispatch()
            response.success = True
            response.message = "Submitted to Nav2, check logs for acceptance and result"
        return response

    def on_battery(self, msg):
        self.battery = msg

    def on_odom(self, msg):
        self.odom = msg

    def level(self):
        now = self.get_clock().now().nanoseconds
        for msg in (self.battery, self.odom):
            if (
                msg is None
                or abs(now - rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds) > 1_000_000_000
            ):
                raise ValueError("Missing or stale battery or odometry")
        if not self.battery.present or not 0 < self.battery.percentage <= 1:
            raise ValueError("Invalid or empty battery")
        return self.battery.percentage

    def publish_state(self):
        m = self.mission
        state = dict(
            phase=m.phase,
            completed=m.completed,
            total=len(m.points),
            checkpoint=None if m.checkpoint is None else m.checkpoint + 1,
            recharges=m.recharges,
        )
        self.markers.publish(overlays(self.path.header, self.stations, self.route, m))
        self.state_pub.publish(String(data=json.dumps(state)))
        self.get_logger().info(f"Mission {m.phase} {m.completed}/{len(m.points)}")

    def dispatch(self):
        poses = self.path.poses
        if self.mission:
            self.publish_state()
            if self.mission.phase == "complete":
                self.complete_sweep()
                return
            if not self.mission.targets:
                self.wait_since = self.get_clock().now()
                return
            poses = [poses[i] for i in self.mission.targets]
        elif self.checkpoint_file:
            target = self.cursor - int(self.approaching_checkpoint)
            poses = [poses[target]]
        goal = FollowWaypoints.Goal(poses=poses)
        self.client.send_goal_async(goal).add_done_callback(self.on_goal)

    def monitor(self):
        if not self.busy or self.cancel_requested:
            return
        try:
            level = self.level()
            if self.wait_since is None:
                return
            if (self.get_clock().now() - self.wait_since).nanoseconds > 30_000_000_000:
                raise ValueError("Charging timeout, check pad position and battery")
            if (
                level == 1.0
                and self.battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_FULL
                and rclpy.time.Time.from_msg(self.battery.header.stamp) > self.wait_since
            ):
                self.mission.charged()
                self.checkpoint()
                self.wait_since = None
                self.dispatch()
        except (ValueError, OSError) as exc:
            self.get_logger().error(str(exc))
            self.request_cancel("failed")

    def on_goal(self, future):
        if future.exception() or not future.result().accepted:
            self.get_logger().error(f"Nav2 rejected the mission: {future.exception()}")
            self.finish("failed")
            return
        self.goal = future.result()
        self.goal.get_result_async().add_done_callback(self.on_result)
        if self.cancel_requested:
            self.goal.cancel_goal_async()

    def finish(self, phase):
        self.busy = False
        if self.mission and not self.cancel_requested:
            self.mission.phase = phase
            self.publish_state()

    def on_result(self, future):
        self.goal = None
        if future.exception():
            self.get_logger().error(str(future.exception()))
            self.finish("failed")
            return
        outcome = future.result()
        missed = list(outcome.result.missed_waypoints)
        if self.cancel_requested or outcome.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info("Coverage canceled")
            self.finish("canceled")
        elif outcome.status != GoalStatus.STATUS_SUCCEEDED or missed:
            self.get_logger().warning(f"Nav2 status {outcome.status}, missed waypoints: {missed}")
            self.finish("failed")
        elif self.mission or self.checkpoint_file:
            try:
                if self.mission:
                    self.mission.arrived(self.level())
                elif self.approaching_checkpoint:
                    self.approaching_checkpoint = False
                else:
                    self.cursor += 1
                self.checkpoint()
                if not self.mission and self.cursor == len(self.path.poses):
                    self.complete_sweep()
                else:
                    self.dispatch()
            except (ValueError, OSError) as exc:
                self.get_logger().error(str(exc))
                self.finish("failed")
        else:
            self.complete_sweep()

    def complete_sweep(self):
        self.busy = False
        if self.repeat and not self.cancel_requested:
            self.get_logger().info("Sweep complete, repeating the reviewed route")
            response = self.execute(None, Trigger.Response())
            if not response.success:
                self.get_logger().error(response.message)
                self.finish("failed")
        else:
            self.get_logger().info("Coverage complete")

    def request_cancel(self, phase="canceled"):
        if not self.cancel_requested:
            self.cancel_requested = True
            if self.mission:
                self.mission.phase = phase
                self.publish_state()
            if self.wait_since is not None:
                self.wait_since = None
                self.busy = False
            elif self.goal:
                self.goal.cancel_goal_async()

    def cancel(self, request, response):
        if self.busy:
            self.request_cancel()
            response.success = True
            response.message = "Cancellation requested"
        else:
            response.message = "No active mission"
        return response


def main(args=None):
    run(CoveragePlanner, args)
