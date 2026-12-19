"""Gazebo Fortress, four steering joints, four drive joints and optional Nav2."""

import os
import xml.etree.ElementTree as ET
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def start(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    mode = arg("mode")
    if arg("enable_execution") == "true" and mode != "navigation":
        raise ValueError("Coverage execution requires navigation mode")
    root = Path(get_package_share_directory("ranger_gazebo"))
    bringup = Path(get_package_share_directory("ranger_bringup"))
    global_filter = arg("global_ekf") == "true"
    if global_filter and (mode != "navigation" or arg("backend") != "default"):
        raise ValueError("Global fusion requires AMCL navigation")
    ekf = arg("ekf") == "true" or global_filter
    control = arg("control")
    if control != "twist" and mode != "base":
        raise ValueError("Manual controllers require mode:=base, stop navigation first")
    scene = arg("scene")
    if scene.startswith("catalog/"):
        world = root / f"{scene}.sdf"
        if mode == "navigation":
            raise ValueError("Use mapping or base for catalog examples without a registered map")
        paths = [
            Path(p) for p in os.environ.get("IGN_GAZEBO_RESOURCE_PATH", "").split(os.pathsep) if p
        ]
        needed = {
            n.text.removeprefix("model://")
            for n in ET.parse(world).iter("uri")
            if n.text and n.text.startswith("model://")
        }
        missing = sorted(
            {u.split("/")[0] for u in needed if not any((p / u).exists() for p in paths)}
        )
        if missing:
            raise ValueError("Missing models in IGN_GAZEBO_RESOURCE_PATH: " + ", ".join(missing))
        map_path = root / "config/lab.yaml"  # Not consumed by SLAM.
    elif scene == "lab":
        world = root / "worlds/lab.sdf"
        map_path = root / "config/lab.yaml"
    else:
        world = root / "scenes" / f"{scene}.sdf"
        map_path = world.with_suffix(".yaml")
        if arg("recharge") == "true" and not arg("coverage_file"):
            raise ValueError("Supply scene-specific charging stations with coverage_file")
    controllers = str(root / "config/controllers.yaml")
    description = xacro.process_file(
        str(root / "urdf/ranger.urdf.xacro"), mappings={"controllers": controllers}
    ).toxml()
    flags = ["-r"] if arg("gui") == "true" else ["-s", "-r"]
    plugin_path = os.pathsep.join(
        filter(
            None,
            [
                os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH"),
                str(Path(get_package_prefix("gz_ros2_control")) / "lib"),
            ],
        )
    )
    # Fortress resolves package:// URIs relative to the package's share parent.
    resources = os.pathsep.join(
        filter(None, [str(root.parent), os.environ.get("IGN_GAZEBO_RESOURCE_PATH")])
    )
    clock = {"use_sim_time": True}
    after_activation = []

    def controllers_ready(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError("Could not activate the Ranger ros2_control controllers")
        return after_activation

    actions = [
        ExecuteProcess(
            cmd=["ign", "gazebo", *flags, str(world)],
            additional_env={
                "IGN_GAZEBO_SYSTEM_PLUGIN_PATH": plugin_path,
                "IGN_GAZEBO_RESOURCE_PATH": resources,
            },
            output="screen",
            on_exit=Shutdown(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[clock, {"robot_description": ParameterValue(description, value_type=str)}],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-world",
                "lab",
                "-topic",
                "robot_description",
                "-name",
                "ranger",
                "-z",
                "0.01",
            ],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "steering_controller",
                "drive_controller",
                "--controller-manager-timeout",
                "60",
            ],
            on_exit=controllers_ready,
            output="screen",
        ),
        Node(
            package="ranger_gazebo",
            executable="base_controller",
            parameters=[clock, {"ekf": ekf, "axle_control": control == "axles"}],
            on_exit=Shutdown(),
            output="screen",
        ),
    ]
    if ekf:
        actions.append(
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ranger_ekf",
                parameters=[str(root / "config/ekf.yaml"), clock],
                remappings=[("odometry/filtered", "odom")],
                output="screen",
                on_exit=Shutdown(),
            )
        )
    if global_filter:
        actions.append(
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ranger_map_ekf",
                parameters=[str(root / "config/ekf.yaml"), clock],
                remappings=[("odometry/filtered", "odometry/global")],
                output="screen",
                on_exit=Shutdown(),
            )
        )
    if control in ("joy", "external_joy"):
        if control == "joy":
            after_activation.append(
                Node(
                    package="joy",
                    executable="joy_node",
                    parameters=[clock, {"autorepeat_rate": 20.0}],
                )
            )
        after_activation.append(
            Node(package="ranger_gazebo", executable="joy_control", parameters=[clock])
        )
    recharge = arg("recharge") == "true"
    default_file = root / "config/recharge.yaml" if recharge else bringup / "config/coverage.yaml"
    coverage_file = arg("coverage_file") or str(default_file)
    if recharge:
        if mode != "navigation":
            raise ValueError("Charging requires navigation mode")
        settings = yaml.safe_load(Path(coverage_file).read_text())["coverage_planner"][
            "ros__parameters"
        ]
        pads = settings["stations"]
        if not pads or settings["range_m"] <= 0:
            raise ValueError("Charging requires stations and a positive range_m")
        actions.append(
            Node(
                package="ranger_gazebo",
                executable="lab_battery",
                remappings=[("odom", "ground_truth")] if ekf else [],
                parameters=[
                    clock,
                    coverage_file,
                    {"stations": pads, "range_m": settings["range_m"]},
                ],
                output="screen",
                on_exit=Shutdown(),
            )
        )
        for i, (x, y) in enumerate(zip(pads[::2], pads[1::2], strict=True)):
            actions.append(
                Node(
                    package="ros_gz_sim",
                    executable="create",
                    arguments=[
                        "-world",
                        "lab",
                        "-file",
                        str(root / "worlds/dock.sdf"),
                        "-name",
                        f"pad_{i}",
                        "-x",
                        str(x),
                        "-y",
                        str(y),
                    ],
                )
            )
    topics = [
        "/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
        "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
        "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
        "/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
    ]
    if arg("cameras") != "false":
        survey = arg("cameras") == "survey"
        rig = "survey.sdf" if survey else "cameras.sdf"
        views = ("survey",) if survey else ("oblique", "overhead")
        actions.append(
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-world", "lab", "-file", str(root / "worlds" / rig)],
            )
        )
        topics.extend(f"/demo/{view}@sensor_msgs/msg/Image[ignition.msgs.Image" for view in views)
    actions.append(
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=topics,
            remappings=[("/scan", "/gazebo/scan"), ("/imu", "/gazebo/imu")]
            + ([("/odom", "/ground_truth")] if ekf else []),
            on_exit=Shutdown(),
            output="screen",
        )
    )
    if mode == "base" and arg("rviz") == "true":
        after_activation.append(
            Node(
                package="rviz2",
                executable="rviz2",
                parameters=[clock],
                arguments=["-d", str(bringup / "rviz/ranger.rviz"), "-f", "odom"],
            )
        )
    elif mode != "base":
        params = RewrittenYaml(
            source_file=str(bringup / "config/nav2.yaml"),
            param_rewrites={
                "set_initial_pose": "true",
                "tf_broadcast": "false" if global_filter else "true",
                "min_laser_range": "0.12",
                # A canceled FollowPath can take a full controller cycle to stop.
                "default_server_timeout": "200",
                # Short sweep legs need progress checks below the waypoint spacing.
                "required_movement_radius": "0.12",
                "update_min_d": "0.06",
            },
            convert_types=True,
        )
        after_activation.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup / "launch/ranger.launch.py")),
                launch_arguments={
                    "mode": mode,
                    "map": str(map_path),
                    **{
                        key: arg(key)
                        for key in (
                            "backend",
                            "state",
                            "search",
                            "sweep_axis",
                            "use_costmap",
                            "repeat",
                            "fill_unknown",
                            "route_file",
                            "checkpoint_file",
                        )
                    },
                    "use_sim_time": "true",
                    "rviz": arg("rviz"),
                    "enable_execution": arg("enable_execution"),
                    "params_file": params,
                    "coverage_file": coverage_file,
                }.items(),
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="base",
                choices=["base", "mapping", "navigation"],
                description="Run the chassis alone, map with SLAM Toolbox or localize with AMCL.",
            ),
            DeclareLaunchArgument(
                "control", default_value="twist", choices=["twist", "joy", "external_joy", "axles"]
            ),
            DeclareLaunchArgument(
                "backend", default_value="default", choices=["default", "cartographer"]
            ),
            DeclareLaunchArgument(
                "state", default_value="", description="Cartographer .pbstream path."
            ),
            DeclareLaunchArgument(
                "search", default_value="", choices=["", "bfs", "dstar", "dstar8"]
            ),
            DeclareLaunchArgument(
                "sweep_axis", default_value="", choices=["", "horizontal", "vertical", "auto"]
            ),
            DeclareLaunchArgument("use_costmap", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("repeat", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("fill_unknown", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("route_file", default_value=""),
            DeclareLaunchArgument("checkpoint_file", default_value=""),
            DeclareLaunchArgument(
                "scene",
                default_value="lab",
                choices=[
                    "lab",
                    *sorted(
                        "catalog/" + f.stem
                        for f in (
                            Path(get_package_share_directory("ranger_gazebo")) / "catalog"
                        ).glob("*.sdf")
                    ),
                    *sorted(
                        f.stem
                        for f in (
                            Path(get_package_share_directory("ranger_gazebo")) / "scenes"
                        ).glob("*.sdf")
                    ),
                ],
            ),
            DeclareLaunchArgument(
                "coverage_file",
                default_value="",
                description="Coverage planner settings for the lab in navigation mode.",
            ),
            DeclareLaunchArgument(
                "cameras",
                default_value="false",
                choices=["false", "true", "survey"],
                description="Enable the chassis cameras or the overhead coverage camera.",
            ),
            *[
                DeclareLaunchArgument(
                    key, default_value=default, choices=["true", "false"], description=description
                )
                for key, default, description in [
                    (
                        "recharge",
                        "false",
                        "Simulate live battery use, pad charging and coverage resumption.",
                    ),
                    ("ekf", "false", "Fuse measured wheel speeds and IMU with robot_localization."),
                    ("global_ekf", "false", "Also fuse AMCL positions in a second map-frame EKF."),
                    ("gui", "true", "Open Gazebo's 3D view."),
                    ("rviz", "false", "Open RViz2 in the odom or map frame."),
                    ("enable_execution", "false", "Allow coverage requests in navigation mode."),
                ]
            ],
            OpaqueFunction(function=start),
        ]
    )
