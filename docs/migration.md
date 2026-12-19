# ROS 2 migration guide

Build the workspace using the [quick start](../README.md#quick-start). Launches below assume an isolated ROS domain and a working Fortress rendering context. Use the same environment in each terminal. Stop the previous launch before changing modes.

## Coverage

| Previous input or behavior | ROS 2 equivalent |
| --- | --- |
| Static PGM or ROS 1 global costmap | A Nav2 map YAML, or `use_costmap:=true` in navigation mode with full `/global_costmap/costmap` messages |
| Horizontal or vertical priority matrix | `sweep_axis:=horizontal`, `vertical` or `auto`. Auto minimizes waypoint count before charging detours, preferring horizontal on ties. |
| D* charge paths | [D* Lite](../src/ranger_coverage/ranger_coverage/dstar.py) with four neighbors (`search:=dstar`) or the archived axial and diagonal costs (`search:=dstar8`). The default remains BFS. |
| Straight-line or traversable station ranking | Set `dock_policy` to `euclidean` or `network` in a coverage YAML. Both budget an actual traversable detour. |
| `/coverPath` and repeated `move_base` submissions | `/coverage_path` and explicit Nav2 `FollowWaypoints` execution. After explicit execution, `repeat:=true` repeats successful sweeps until cancellation or failure. |
| Python pickles and interactive OpenCV replay | Portable JSON and RViz2. The archived grid and track are separate from executable missions. |

The sweep chooses four-connected neighbors along a row or column. Search connects dead ends to unvisited samples and routes the robot to a dock. The eight-neighbor option checks the full clearance rectangle before using a diagonal. D* Lite repairs goal or edge changes. A changed costmap collision mask cancels active coverage and publishes a new preview. Nav2 handles local obstacle avoidance during execution. Unknown cells stay blocked by default. For the historical hole-filling experiment, `fill_unknown:=true` treats enclosed unknown islands as free in the preview. Components touching the map boundary or any occupied cell, including diagonally, stay blocked. This option disables motion through the coverage services. The source map and Nav2 costmap remain unchanged.

The default is a single pass. In repeat mode each successful pass starts a fresh mission and resets the checkpoint. Charging missions wait for a full battery at the final station before the next pass. Use `/coverage_planner/cancel` to stop. A changed map, missed waypoint or failed goal stops repetition.

### Saving and recovering work

1. Launch with distinct `route_file` and `checkpoint_file` paths as in the [README](../README.md#select-a-planner-and-save-progress). Use a private directory. These files are replaced atomically.
2. Call `/coverage_planner/save_path` to save the ordered poses. After reviewing the preview, call `/coverage_planner/execute` to start a **new** mission. Starting a new mission clears previous progress in that checkpoint file.
3. To interrupt work, call `/coverage_planner/cancel` and confirm the base has stopped. Keep the JSON files. After a restart, restore the same map and planner settings. Use `/coverage_planner/load_path` if you need the saved order. Loading alone sends no motion commands.
4. Check localization, battery and the preview. Call `/coverage_planner/resume` with `std_srvs/srv/Trigger`. The robot approaches the last confirmed sample before continuing. With live charging it can finish a pending final docking or recharge before leaving a pad.

Path loading checks frame, grid geometry, collision mask, connected component and edges. Offline charging requires the identical planned detours. Checkpoints also require the same ordered poses and battery settings. Only completed coverage waypoints count. Neither a partial Nav2 goal nor a charging detour advances the cursor. Gazebo restarts at the configured spawn and battery level. A checkpoint does not restore simulator physics, battery chemistry or a partially driven trajectory.

To reproduce a full restart, run [`python3 scripts/check_recovery.py`](../scripts/check_recovery.py) from the workspace root with localhost domains 87 and 88 unused. It starts two separate Fortress and Nav2 sessions. Only the route and checkpoint files carry progress between them. Expect a few minutes of simulated driving.

### Archived tracks

In an empty domain, choose `experiment:=costmap` (165 poses) or `experiment:=room` (1,138 poses). Run RViz2 in a second terminal.

```bash
ros2 run ranger_coverage replay_history --ros-args -p experiment:=costmap
ros2 run rviz2 rviz2 -d "$PWD/src/ranger_bringup/rviz/ranger.rviz"
```

The [history files](../src/ranger_coverage/history) preserve the free mask, path coordinates, heading vectors, nearest stations and costs. Route rows hold grid row, column and their direction increments. Dock rows hold row, column, dock row, dock column and historical round-trip cost. The viewer centers the archived grid locally, inverts the image rows for the room experiment and publishes `/map`, `/coverage_path` and four station markers on `/coverage_markers`. The recordings contain no explicit activity labels. Only the new planner highlights connectors and dock detours. No ROS 1 Python modules or pickle loader are used at runtime.

## Gazebo scenes and sensors

[Ten indoor scenes](../src/ranger_gazebo/scenes) support `base`, `mapping` and `navigation`. Use `scene:=world_12_11` for the old coverage experiment or `scene:=world_create_map3` for the larger environment. Other options are `world_create_map`, `world_create_map2`, `HRI_lab`, `HRI_MAP`, `test_world`, `test_world_2nd`, `gaitech` and `room`.

The [converter](../scripts/import_worlds.py) reads saved Classic link poses, freezes box and cylinder collisions and makes aligned 5 cm occupancy maps. The old (−3, 4) spawn in `world_12_11` becomes local (0, 0). The room spawn moves clear of an obstacle. These maps describe the converted geometry. Use the separate [historical map files](../src/ranger_bringup/maps) to reproduce old map-based experiments. Old map coordinates and new scene-local coordinates can differ. Configure new charging stations at reachable samples when changing scenes.

The [additional catalog](../src/ranger_gazebo/catalog) contains 58 example scenes for base testing and mapping. For example, run `ros2 launch ranger_gazebo gazebo.launch.py scene:=catalog/empty`. The conversion removes Classic model plugins and material scripts. Of these examples, 52 reference external model directories through `model://`. Supply compatible local models through `IGN_GAZEBO_RESOURCE_PATH`. The launcher reports missing direct references. Referenced models can have further dependencies. The catalog is provided for porting experiments and has no per-scene navigation maps. Recreate both sets from the archived checkout with `python3 scripts/import_worlds.py /path/to/ros1-checkout`.

| Option | Interface |
| --- | --- |
| Default | `/cmd_vel` receives a body twist. `/imu` publishes Gazebo IMU data. `/wheel/odom` integrates measured wheel speeds and steering angles. `/odom_steer` reports virtual axle feedback. |
| `ekf:=true` | [Local EKF](../src/ranger_gazebo/config/ekf.yaml) fuses wheel twist and IMU yaw rate and publishes `/odom` plus `odom → base_link`. `/ground_truth` remains available for evaluation and charging pad detection. |
| `global_ekf:=true` | Enables the local EKF and a second map-frame filter for wheel twist, IMU and AMCL position. The global filter takes over `map → odom` from AMCL and publishes `/odometry/global`. Requires the default navigation backend. |
| `control:=joy` | Starts `joy_node` and the Ranger joystick adapter. Hold button index 4. Default limits are 0.4 m/s and 0.8 rad/s. Releasing the button, malformed input or 0.3 s without input commands zero velocity. |
| `control:=external_joy` | Accepts an existing `sensor_msgs/msg/Joy` stream. The adapter parameters are `axes`, `enable_button`, `max_speed` and `max_yaw_rate`. |
| `control:=axles` | Accepts `four_wheel_steering_msgs/msg/FourWheelSteering` on `/cmd_four_wheel_steering` in base mode. The adapter uses signed speed and front/rear virtual angles in radians. Rate, acceleration and jerk fields are feedback quantities. |
| External point cloud | Launch `ranger_bringup` with `mode:=mapping pointcloud:=true cloud_topic:=/velodyne_points cloud_profile:=velodyne`. Provide TF to the `velodyne` frame. The historical profile uses a −0.65 to 1 m height band and 0.2 to 100 m range. |

## Cartographer

SLAM Toolbox and AMCL are the defaults. For a frozen graph preview, use `backend:=cartographer state:=/absolute/path/file.pbstream` in `ranger_bringup`. The [bundled graphs](../src/ranger_bringup/states) are `mymap`, `mymap1` and `mymap_large`. Run live mapping, then call the write service from a second terminal while the first launch is still active.

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=mapping backend:=cartographer
```

```bash
mkdir -p "$HOME/ranger_maps"
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$HOME/ranger_maps/site.pbstream', include_unfinished_submaps: true}"
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename "$HOME/ranger_maps/site.pbstream" \
  -map_filestem "$HOME/ranger_maps/site" -resolution 0.05
```

Stop mapping. To localize on that graph, use the same environment and scene.

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation backend:=cartographer \
  state:="$HOME/ranger_maps/site.pbstream"
```

In mapping mode, `state` loads an unfrozen graph for continued mapping. Navigation loads a frozen graph and starts a localization trajectory. Cartographer owns `map → odom`. Verify alignment before commanding motion. Use matching scenes or physical sites for localization accuracy tests.

The local RoboStack Humble build of `cartographer_ros` 2.0.9002 linked offline and online flag definitions together. The validation environment rebuilt the upstream online entry point using declarations for flags already registered by the shared library and relocated the Cartographer Lua directory. This environment-specific binary is outside the source tree. Standard ROS 2 Humble installations should use distro packages via rosdep.
