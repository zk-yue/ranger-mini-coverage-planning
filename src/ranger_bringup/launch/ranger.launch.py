"""Preview coverage, navigate a saved map or build a new map with Nav2."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def share(package):
    return Path(get_package_share_directory(package))


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg("mode")
    sim = arg("simulation") == "true"
    clock = arg("use_sim_time") == "true"
    cloud = arg("pointcloud") == "true"
    execute = arg("enable_execution") == "true"
    carto = arg("backend") == "cartographer"
    state = arg("state")
    if state and (not carto or not Path(state).is_file()):
        raise ValueError("Provide an existing .pbstream and backend:=cartographer")
    if carto and mode != "mapping" and not state:
        raise ValueError("Cartographer preview or localization requires state:=/path/map.pbstream")
    if sim and (clock or cloud):
        raise ValueError("The planar simulator supplies its own scan and uses wall time")
    if mode == "preview" and (cloud or sim):
        raise ValueError("Choose navigation or mapping to run sensors")
    if execute and mode != "navigation":
        raise ValueError("Coverage execution requires navigation mode")
    common = {"use_sim_time": clock}
    actions = []
    if sim:
        description = (share("ranger_sim") / "urdf/ranger.urdf").read_text()
        actions.extend(
            [
                Node(
                    package="ranger_sim",
                    executable="planar_sim",
                    parameters=[{"map_yaml": arg("map")}],
                    output="screen",
                ),
                Node(
                    package="robot_state_publisher",
                    executable="robot_state_publisher",
                    parameters=[{"robot_description": description}],
                ),
            ]
        )
    if cloud:
        actions.append(
            Node(
                package="pointcloud_to_laserscan",
                executable="pointcloud_to_laserscan_node",
                remappings=[("cloud_in", arg("cloud_topic")), ("scan", "scan")],
                parameters=[
                    common,
                    (
                        {
                            "target_frame": "velodyne",
                            "min_height": -0.65,
                            "max_height": 1.0,
                            "angle_min": -3.1415926,
                            "angle_max": 3.1415926,
                            "angle_increment": 0.003,
                            "scan_time": 0.1,
                            "range_min": 0.2,
                            "range_max": 100.0,
                            "transform_tolerance": 0.01,
                        }
                        if arg("cloud_profile") == "velodyne"
                        else {
                            "min_height": -0.1,
                            "max_height": 0.2,
                            "range_min": 0.2,
                            "range_max": 20.0,
                        }
                    ),
                ],
            )
        )
    if carto:
        if mode != "preview":
            args = [
                "-configuration_directory",
                str(share("ranger_bringup") / "config"),
                "-configuration_basename",
                "ranger_2d.lua" if mode == "mapping" else "ranger_localization.lua",
            ]
            if state:
                args.extend(
                    [
                        "-load_state_filename",
                        state,
                        "-load_frozen_state",
                        "true" if mode == "navigation" else "false",
                    ]
                )
            actions.append(
                Node(
                    package="cartographer_ros",
                    executable="cartographer_node",
                    parameters=[common],
                    arguments=args,
                    output="screen",
                )
            )
        if mode == "mapping":
            actions.append(
                Node(
                    package="cartographer_ros",
                    executable="cartographer_occupancy_grid_node",
                    parameters=[common, {"resolution": 0.05}],
                    output="screen",
                )
            )
        else:
            actions.append(
                Node(
                    package="cartographer_ros",
                    executable="cartographer_pbstream_map_publisher",
                    parameters=[common],
                    arguments=["-pbstream_filename", state, "-resolution", "0.05"],
                    output="screen",
                )
            )
    if mode == "preview" and not carto:
        actions.extend(
            [
                Node(
                    package="nav2_map_server",
                    executable="map_server",
                    name="map_server",
                    parameters=[common, {"yaml_filename": arg("map")}],
                ),
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_preview",
                    parameters=[common, {"autostart": True, "node_names": ["map_server"]}],
                ),
            ]
        )
    elif mode != "preview":
        params = arg("params_file")
        if sim:
            params = RewrittenYaml(
                source_file=params, param_rewrites={"set_initial_pose": "true"}, convert_types=True
            )
        launch_file = "navigation_launch.py" if carto else "bringup_launch.py"
        bringup = share("nav2_bringup") / "launch" / launch_file
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup)),
                launch_arguments={
                    "slam": str(mode == "mapping"),
                    "map": arg("map"),
                    "params_file": params,
                    "use_sim_time": arg("use_sim_time"),
                    "use_composition": "False",
                }.items(),
            )
        )
    if mode != "mapping":
        overrides = {"enable_execution": execute}
        for key in ("repeat", "fill_unknown"):
            if arg(key) == "true":
                overrides[key] = True
        for key in ("search", "sweep_axis", "route_file", "checkpoint_file"):
            if arg(key):
                overrides[key] = arg(key)
        if arg("use_costmap") == "true":
            if mode != "navigation":
                raise ValueError("A Nav2 global costmap requires navigation mode")
            overrides["use_costmap"] = True
        actions.append(
            Node(
                package="ranger_coverage",
                executable="coverage_planner",
                output="screen",
                parameters=[arg("coverage_file"), common, overrides],
            )
        )
    if arg("rviz") == "true":
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                parameters=[common],
                arguments=["-d", str(share("ranger_bringup") / "rviz/ranger.rviz")],
            )
        )
    return actions


def generate_launch_description():
    root = share("ranger_bringup")
    switches = {
        "simulation": "Start the wall-clock planar simulator instead of external hardware.",
        "use_sim_time": "Use an external /clock, for example from a simulator or a bag.",
        "rviz": "Display the map, robot, scans and paths in RViz2.",
        "pointcloud": "Project cloud_topic into /scan instead of using a laser driver.",
        "enable_execution": "Allow explicit coverage requests in navigation mode.",
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="preview",
                choices=["preview", "navigation", "mapping"],
                description="Preview a saved map, navigate with AMCL or run SLAM Toolbox.",
            ),
            DeclareLaunchArgument(
                "map",
                default_value=str(root / "maps/mymap.yaml"),
                description="Absolute path to the map YAML for localization or simulation.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=str(root / "config/nav2.yaml"),
                description="Nav2 and SLAM Toolbox parameter file.",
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
                "coverage_file",
                default_value=str(root / "config/coverage.yaml"),
                description="Coverage planning parameters, including spacing and clearance.",
            ),
            DeclareLaunchArgument(
                "cloud_profile", default_value="default", choices=["default", "velodyne"]
            ),
            DeclareLaunchArgument(
                "cloud_topic",
                default_value="points",
                description="PointCloud2 input when pointcloud is enabled.",
            ),
            *[
                DeclareLaunchArgument(
                    name, default_value="false", choices=["true", "false"], description=description
                )
                for name, description in switches.items()
            ],
            OpaqueFunction(function=start),
        ]
    )
