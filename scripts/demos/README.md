# Reproducing the README animations

The [English](../../README.md) and [Chinese](../../README.zh-CN.md) pages share the GIFs in [docs/media](../../docs/media). The planning animations use computed routes and archived poses. The Ranger Mini footage comes from Gazebo Fortress cameras. The [bounded mission recordings](#coverage-planning-and-execution) remain available for local reproduction. Playback is accelerated, so use ROS timestamps for timing measurements.

## Planar and algorithm inputs

| Demo | Source | What the animation shows |
| --- | --- | --- |
| 01 · Steering | [Simulator kinematics](../../src/ranger_sim/ranger_sim/model.py) | Three body twists evaluated by `wheel_commands`. Arrows show wheel velocity in the body frame. |
| 02 · Projection | [Synthetic PointCloud2](projection.py) and the ROS 2 `pointcloud_to_laserscan_node` | A rotating cloud with an overhead beam, filtered at −0.10 to +0.20 m. The right panel plots the returned LaserScan. |
| 03 · Mapping | SLAM Toolbox, `/map`, `/scan` and TF | Successive occupancy grids and laser endpoints as the simulated base explores partitions. |
| 04 · Localization | `/particle_cloud` and TF | The AMCL particle population and the estimated base pose in the map frame. |
| 05 · Navigation | `NavigateToPose`, `/plan` and TF | Nav2 replans around partitions to reach (9.35, 4.20) m. The distance is straight-line distance to the goal. |
| 06 · Coverage | `/coverage_path` | The planned order, including repeated cells on connectors. The marker advances through the plan. |
| 07 · Charging | [Coverage planner](../../src/ranger_coverage/ranger_coverage/planner.py) | One detour from the sweep with a 100-step budget and a dock at the starting sample. A blue ring marks the interrupted cell. The model assumes immediate recharging. |
| 08 · Mission | `/coverage_planner/execute`, TF and Nav2 waypoint completion events | Six goals at 1.4 m spacing in a second simulated room. The recorder waits for the planner's final completion log. |

The first six-waypoint run timed out with the project's default goal tolerances. The mission recording uses a separate Nav2 file with 0.20 m position tolerance and 0.42 rad yaw tolerance. It lives under `build/demos/mission/`. The default [Nav2 configuration](../../src/ranger_bringup/config/nav2.yaml) retains 0.12 m and 0.25 rad. The generated worlds use original geometry and do not depend on the legacy example maps.

## Rebuild

Start from the repository root with the [ROS 2 dependencies](../../README.md#quick-start) installed. For a standard Humble installation, add the optional rendering tools and make sure the interpreter that runs the demos can import both ROS and Pillow.

```bash
source scripts/env.bash
colcon build
source install/local_setup.bash
sudo apt install -y fonts-dejavu-core python3-pip ros-humble-sensor-msgs-py ros-humble-pointcloud-to-laserscan
python3 -m pip install --target build/demo-python Pillow==11.2.1
export PYTHONPATH="$PWD/build/demo-python:$PYTHONPATH"
```

## Coverage comparisons

After the build and Pillow setup above, run the following from the repository root. This offline renderer reads installed maps and recordings without launching Gazebo or sending movement commands.

```bash
python3 scripts/demos/coverage.py
```

| Animation | Data and interpretation |
| --- | --- |
| [Sweep direction](../../docs/media/sweep-axis.gif) | The [renderer](coverage.py) calls the planner with `search="dstar8"` for horizontal, vertical and automatic sweeps. It checks the selected plan against the shorter waypoint list. Both start at the nearest valid sample to (0, 0). The separate full-lab demo uses the default BFS, which produces a different route. |
| [D* Lite](../../docs/media/dstar-repair.gif) | A synthetic 21 × 11 grid has two docks. After six moves a cell closes. The existing search updates its graph and switches to the cheaper dock. Playback interpolates between verified grid points. In ROS navigation a changed costmap collision mask stops execution for review. |
| [Converted scene](../../docs/media/scene-coverage.gif) | Automatic sweep direction and eight-neighbor connectors on the converted `world_12_11` map. The marker follows the computed plan. |
| [Archived tracks](../../docs/media/archive-tracks.gif) | The main README animation uses the same [reader](../../src/ranger_coverage/ranger_coverage/history.py) as `replay_history` to reconstruct the two grids, poses and station coordinates. Each recording advances by its own pose index. |

## Coverage planning and execution

Build the workspace and install the rendering tools above. Use a machine isolated from hardware. Keep localhost ROS domain 84 free and run one capture at a time. To reproduce the full automatic recharge mission, run both commands below.

```bash
python3 scripts/demos/sweep.py --recharge
python3 scripts/demos/render_recharge.py
```

The [recorder](sweep.py) runs the [recharge profile](../../src/ranger_gazebo/config/recharge.yaml) with the overhead camera. It records `/demo/survey`, `/odom`, `/coverage_path`, `/battery_state` and `/coverage_planner/mission_state` under `build/demos/gazebo/recharge`. The latest messages are sampled together about every 0.2 simulated seconds. The camera and ROS topics arrive asynchronously.

The [recharge renderer](render_recharge.py) checks the ordered sweep, the fixed checkpoint during detours, rising charge on the pad and a full battery at completion. It writes `docs/media/gazebo-recharge.gif`. Playback samples by distance, charging progress and phase changes so that waiting for Nav2 takes less screen time. The clock shows elapsed simulation time. The checkpoint depends on actual travel and can vary across runs.

For the full-lab demo and the uninterrupted run, use the following commands.

```bash
python3 scripts/demos/sweep.py
python3 scripts/demos/render_sweep.py
```

The [recorder](sweep.py) starts Gazebo with `cameras:=survey`, checks the 12 poses on `/coverage_path` and sends a single `/coverage_planner/execute` request. It stores the overhead frames, odometry, plan and waypoint completion events in `build/demos/gazebo/coverage`. The completion count comes from the Nav2 waypoint follower log. The recording succeeds only when the coverage node reports `Coverage complete` with no missed waypoints.

The [renderer](render_sweep.py) creates two distinct animations.

| Output | Input and interpretation |
| --- | --- |
| `coverage-lab.gif` | The coverage planner on the [lab map](../../src/ranger_gazebo/config/lab.yaml). The moving marker follows the planned order. The path has 143 waypoints for 122 distinct reachable samples, including 21 revisits. |
| `gazebo-coverage.gif` | A separate [bounded mission](../../src/ranger_gazebo/config/coverage_zone.yaml) with 12 targets. The route and the Gazebo odometry trace share the lab origin and orientation at spawn. The trace includes the approach to the first waypoint. The replay shortens waits and samples by distance and waypoint transitions. |

Sample counts measure traversal of the reachable grid component. The colored cells do not represent a physical tool footprint. The bounded recording uses the normal 0.12 m and 0.25 rad Nav2 goal tolerances. The Gazebo launch uses a 0.12 m progress radius and a 0.06 m AMCL translation update threshold for short legs. The distances reported by the planner exclude the approach to the first target.

## Gazebo Fortress

**Use a machine isolated from hardware.** After the build and Python setup above, run each capture separately. The [recorder](gazebo.py) launches the installed `ranger_gazebo` package in localhost domain 84 with its own `IGN_PARTITION`. It requires an empty domain and checks the `/cmd_vel` consumer before issuing motion commands. The GPU lidar and cameras need Ogre 2 graphics support even with `gui:=false`. The recorded runs used a working X display.

```bash
python3 scripts/demos/gazebo.py banner
python3 scripts/demos/gazebo.py base
python3 scripts/demos/gazebo.py mapping
python3 scripts/demos/gazebo.py navigation
python3 scripts/demos/gazebo.py cartographer
python3 scripts/demos/gazebo.py fusion
```

| Output in `docs/media` | Sources and completion conditions |
| --- | --- |
| `ranger.gif` | A full pivot in Gazebo, sampled by odometry yaw at 64 angles. A fixed crop of the oblique camera frames the robot. |
| `gazebo-base.gif` | Two [fixed cameras](../../src/ranger_gazebo/worlds/cameras.sdf) and eight measured joint states. The script sends forward, lateral, pivot and arc commands, then checks that all wheel rates fall below 0.05 rad/s after the command timeout. |
| `gazebo-mapping.gif` | Oblique camera, SLAM Toolbox grid, TF, lidar and Nav2 plan. The recorder waits for `NavigateToPose` to succeed at (0.74, 0.58) m within the configured tolerances. |
| `gazebo-navigation.gif` | Same goal on the lab map with AMCL and a blue `/coverage_path` overlay. Only the individual goal is dispatched. |
| `gazebo-cartographer.gif` | Live `backend:=cartographer` mapping, Gazebo camera, TF, lidar and Nav2. The run requires a successful `NavigateToPose` action. See [Cartographer setup](../../docs/migration.md#cartographer). |
| `gazebo-fusion.gif` | Simulated joystick input via `control:=external_joy` with `ekf:=true`. The filter fuses wheel twist and IMU yaw rate. Position offset uses the latest `/odom` and `/ground_truth` messages, sampled asynchronously. The recorder checks motion and wheel stop after input times out. |

For the dashboard demos the recorder samples the latest messages approximately every 0.1 simulated seconds. Camera frames and telemetry are asynchronous. It saves the final GIF after shutdown and writes launch logs to `build/demos/gazebo/<mode>.log`. If Nav2 initialization times out, check the lifecycle manager and map server logs. A Fast DDS `change_state` response timeout occurred during one run and cleared on relaunch.

The captures used Fortress 6.16 and the Humble `gz_ros2_control` 0.7.15 plugin with the [upstream Humble shutdown fix](https://github.com/ros-controls/gz_ros2_control/blob/humble/gz_ros2_control/src/gz_ros2_control_plugin.cpp). In the local isolated environment, the plugin destructor no longer calls `remove_node` a second time. The binary stays outside version control. Use current Humble packages on a new machine. If an older plugin aborts on shutdown with a node removal error, update it before recording.

## Planar captures

The recorder launches the built-in simulator and issues motion commands in localhost ROS domains 94 (mapping), 95 (navigation), 97 (waypoints) and 98 (localization). Projection runs in domain 99. Keep these domains free. Run each capture separately and allow several minutes for the full set.

```bash
set -e
for demo in slam localization navigation mission; do
  python3 scripts/demos/record.py "$demo"
done
python3 scripts/demos/chassis.py
python3 scripts/demos/projection.py
python3 scripts/demos/routes.py
```

Each successful capture writes compressed JSON to `build/demos/<demo>/data.json.gz`. Check the adjacent `launch.log` if a goal times out. AMCL sampling and controller timing can vary between runs. Once the captures exist, rerun only [routes.py](routes.py) to restyle the map animations. [chassis.py](chassis.py) builds the planar steering GIF independently. [projection.py](projection.py) starts and stops the ROS converter itself. No display server is required.
