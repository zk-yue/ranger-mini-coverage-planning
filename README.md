# Coverage Path Planning for the AgileX Ranger Mini

<p align="center">
  <b>English</b> &nbsp; / &nbsp; <a href="README.zh-CN.md">简体中文</a> &emsp; · &emsp; <a href="#demos">Demos</a> &emsp; · &emsp; <a href="#quick-start">Quick start</a> &emsp; · &emsp; <a href="scripts/demos/README.md">Reproduce the GIFs</a>
</p>

This ROS 2 Humble project plans **full-coverage watering routes** for the **AgileX Ranger Mini**, a mobile robot with four-wheel independent steering and drive (4WIS4WID). The robot sweeps parallel rows, detours around obstacles and returns to sections it has yet to cover.

<p align="center">
  <a href="docs/media/archive-tracks.gif"><img src="docs/media/archive-tracks.gif" width="100%" alt="Coverage paths for a watering mission on a room map and a costmap"></a>
</p>

**Archived trajectory playback** · Room (left, 1,138 poses) and costmap (right, 165 poses). Orange squares mark the four charging stations in each scene. [Replay in RViz2](docs/migration.md#archived-tracks)

The [planner](src/ranger_coverage/ranger_coverage/planner.py) uses a map, starting position, pass spacing and clearance to build a route. It can compare horizontal and vertical sweeps and select the one with fewer waypoints. After you review the plan, Nav2 follows the waypoints. With `ros2_control` steering and driving each wheel independently, the robot can shift sideways between rows.

In Gazebo, the robot reserves enough charge to return to a station. If the next leg would use that reserve, it saves its place, recharges and returns to the checkpoint to resume coverage. Saved checkpoints also support recovery after a restart. The simulation tests navigation and charging. Sprinkler actuation and water distribution require separate validation.

## Demos

### Which sweep direction needs fewer waypoints?

[![Which sweep direction needs fewer waypoints?](docs/media/sweep-axis.gif)](docs/media/sweep-axis.gif)

Both sweeps cover all 122 reachable lab samples. With `search:=dstar8`, `sweep_axis:=auto` selects the vertical plan. Revisits drop from 32 to 14 and planned length falls from 101.3 m to 87.8 m. Orange marks connectors. The two plans advance one waypoint per frame.

<table>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/coverage.gif"><img src="docs/media/coverage.gif" width="100%" alt="Coverage planning — The planner connects 94 reachable samples using 130 waypoints."></a>
      <br><strong>Coverage planning</strong><br>
      The planner connects 94 reachable samples using 130 waypoints.
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/charging.gif"><img src="docs/media/charging.gif" width="100%" alt="Return and resume — The planner budgets a trip to the dock, then resumes at the interruption point."></a>
      <br><strong>Offline recharge planning</strong><br>
      The planner budgets a trip to the dock, then resumes at the interruption point.
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/dstar-repair.gif"><img src="docs/media/dstar-repair.gif" width="100%" alt="D* Lite route repair"></a>
      <br><strong>D* Lite route repair</strong><br>
      A gate closes on a synthetic grid. D* Lite repairs the route from the current cell and selects dock B.
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/scene-coverage.gif"><img src="docs/media/scene-coverage.gif" width="100%" alt="Coverage in a converted scene"></a>
      <br><strong>Coverage in a converted scene</strong><br>
      On the converted <code>world_12_11</code> map, 516 planned waypoints cover 510 reachable samples.
    </td>
  </tr>
</table>

[Reproduce the comparisons](scripts/demos/README.md#coverage-comparisons) · [Reproduce the planar demos](scripts/demos/README.md#planar-captures)

### How the planner covers a map

1. **Sample free space.** Round the spacing to whole map pixels. Exclude unknown cells and obstacles. Check the square footprint over the entire length of each four-connected edge using a summed-area table.
2. **Sweep and reconnect.** Start at the valid sample nearest the requested position. The default sweep follows grid rows. At dead ends, breadth-first search finds a shortest connector to an unvisited sample. Disconnected samples are reported separately.
3. **Plan dock returns if needed.** A multi-source search estimates the steps to the nearest dock. The planner reserves the return trip and resumes at the interruption point after a simulated recharge.

<details>
<summary><strong>Lab coverage plan and Gazebo results</strong></summary>

[![Lab coverage plan and Gazebo results](docs/media/coverage-lab.gif)](docs/media/coverage-lab.gif)

On the [12 × 8 m lab map](src/ranger_gazebo/config/lab.yaml), the default planner covers 122 reachable samples in 143 waypoints. Mint marks first visits and orange marks revisits. The table separates the full-map plan from the central aisle run in Gazebo.

| Example | Reachable samples | Waypoints | Revisits | Planned length | Validation |
| --- | ---: | ---: | ---: | ---: | --- |
| Full lab | 122 / 122 | 143 | 21 | 92.30 m | Plan checked against the map |
| Central aisle | 12 / 12 | 12 | 0 | 7.15 m | All 12 goals succeeded in Gazebo |

</details>

## Quick start

Follow the installation steps below on a new machine. Run these commands in the workspace root. The first launch only previews the full lab route.

```bash
source scripts/env.bash
colcon build
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 IGN_PARTITION=ranger_lab
ros2 launch ranger_bringup ranger.launch.py rviz:=true \
  map:="$PWD/src/ranger_gazebo/config/lab.yaml"
```

Look for 143 waypoints in the log and a green `/coverage_path` in RViz2. The `/coverage_markers` overlay shows connectors in red, charging trips in yellow and configured stations in orange. Omit `rviz:=true` for a terminal-only preview.

<details>
<summary><strong>First installation on Ubuntu 22.04</strong></summary>

Install ROS Base or Desktop using the [ROS 2 Humble instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Run the following from the workspace root.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
sudo apt install -y ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro build-essential
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

In each new terminal, run `source scripts/env.bash` to load Humble and the built workspace. For a custom ROS environment, activate it first or put the activation commands in the Git-ignored `.ros-local.bash`. Rebuild after editing source or configuration. Plain `colcon build` avoids editable-install incompatibilities between newer setuptools and older colcon versions.

</details>

### Execute the 12-waypoint Gazebo sweep

Stop the preview with Ctrl+C. Keep the same isolated environment in terminal 1. Check that no hardware shares this ROS domain.

Run the following command for automatic recharge and checkpoint recovery.

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation rviz:=true \
  recharge:=true enable_execution:=true
```

For the uninterrupted sweep in the same zone, use this launch command instead.

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation rviz:=true \
  coverage_file:="$PWD/src/ranger_gazebo/config/coverage_zone.yaml" \
  enable_execution:=true
```

Wait for Nav2 to activate and check the 12-waypoint route. The launch waits for an explicit request. Start the sweep from terminal 2.

```bash
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 IGN_PARTITION=ranger_lab
ros2 service call /coverage_planner/execute std_srvs/srv/Trigger '{}'
```

Check terminal 1 for `Coverage complete`. To cancel, call `ros2 service call /coverage_planner/cancel std_srvs/srv/Trigger '{}'`. Avoid sending other navigation goals during the sweep.

The [zone profile](src/ranger_gazebo/config/coverage_zone.yaml) limits sample centers with `bounds: [xmin, ymin, xmax, ymax]` in map coordinates. It sets `fixed_yaw: 0.0` radians for every target so the four-wheel steering base can move sideways. Nav2 may turn or leave the rectangle between goals. These bounds do not enforce a safety boundary. Omit both keys for a full-map sweep with headings along the route.

### How recharge and recovery work

The [recharge profile](src/ranger_gazebo/config/recharge.yaml) sets a 10 m range, 74% initial charge and 12 percentage points of charge per simulated second. The [battery node](src/ranger_gazebo/ranger_gazebo/battery.py) integrates translation from Gazebo ground truth (`/odom` by default, `/ground_truth` with EKF). Charging requires a request and 0.6 s at rest within 0.24 m of a pad center. This accelerated model assumes aligned lab map and odometry coordinates. It omits battery chemistry and mechanical contacts.

After each successful sweep waypoint, the planner budgets the next leg, a traversable grid route from there to the nearest pad and an 11% margin. Actual Nav2 travel can be longer, so arrival charge can fall below that margin. Once full, the robot follows the return waypoints in reverse to the checkpoint. To keep progress across restarts, set `checkpoint_file` and use `resume` as described below. Missed goals, navigation failure, stale telemetry or a 30 s charging timeout stop the mission.

Run either command in terminal 2 to watch progress or charge. `checkpoint` uses one-based waypoint numbers. `recharges` counts mid-sweep stops only. `complete` means the robot has covered the route and charged fully at the final stop.

```bash
ros2 topic echo /coverage_planner/mission_state --qos-durability transient_local
ros2 topic echo /battery_state --field percentage
```

### Select a planner and save progress

Stop the previous launch and keep the isolated environment above. Run this example in terminal 1. The default planner uses a static map, horizontal sweeps and BFS.

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation recharge:=true \
  search:=dstar8 sweep_axis:=auto enable_execution:=true \
  route_file:="$HOME/.ros/ranger/aisle.json" \
  checkpoint_file:="$HOME/.ros/ranger/progress.json"
```

Choose services in terminal 2. `save_path` writes the preview. `load_path` checks the map, reachable samples and edges before replacing the preview. Use `execute` for a new run, which resets progress. After an interruption, launch with the same settings, verify localization and the route, then call `resume` to revisit the last confirmed waypoint. Startup never initiates motion.

```bash
ros2 service call /coverage_planner/save_path std_srvs/srv/Trigger '{}'
ros2 service call /coverage_planner/load_path std_srvs/srv/Trigger '{}'
```

```bash
ros2 service call /coverage_planner/resume std_srvs/srv/Trigger '{}'
```

- Set `sweep_axis` to `horizontal`, `vertical` or `auto`. Auto compares the sweep waypoint counts. `search:=dstar` uses four-neighbor D* Lite. `dstar8` uses the historical costs of 10 for axial and 14 for diagonal moves and checks the entire rectangle before permitting a diagonal.
- Add `use_costmap:=true` in navigation mode to consume the Nav2 global costmap. A change in the traversability mask cancels active motion and replans for review. Checkpoints from a different map are rejected. Set `dock_policy` in the coverage YAML to `network` or `euclidean`. Both follow collision-checked paths.
- Checkpoints store mission progress. Restarting Gazebo initializes the pose and battery from the scene settings. Resume requires at least one successful waypoint and an unfinished mission.
- Use `repeat:=true` for continuous sweeps after an explicit start. Each successful sweep resets the checkpoint. Cancel to stop. For historical map comparisons, `fill_unknown:=true` fills enclosed unknown islands in the preview and disables coverage execution.

### Historical experiments and sensors

These commands launch a converted scene, a pose graph preview, joystick control and historical playback. Choose one at a time and stop it with Ctrl+C before switching.

```bash
ros2 launch ranger_gazebo gazebo.launch.py scene:=world_12_11 mode:=navigation ekf:=true rviz:=true
ros2 launch ranger_bringup ranger.launch.py backend:=cartographer rviz:=true \
  state:="$PWD/src/ranger_bringup/states/mymap.pbstream"
ros2 launch ranger_gazebo gazebo.launch.py control:=joy
ros2 run ranger_coverage replay_history --ros-args -p experiment:=room
```

Hold button index 4 to enable joystick motion. Axes 1, 0 and 3 control forward, lateral and yaw speed. Use `control:=external_joy` for an existing `/joy` publisher or `control:=axles` for `/cmd_four_wheel_steering`. Manual modes require `base`. `ekf:=true` fuses wheel joint feedback and IMU yaw rate. AMCL or the mapping node provides global corrections. With AMCL navigation, `global_ekf:=true` adds a map-frame EKF for AMCL position, IMU and wheel feedback.

Use the [nine original maps](src/ranger_bringup/maps) or [three pose graphs](src/ranger_bringup/states) independently. The [ten converted work sites](src/ranger_gazebo/scenes) include matching maps. Of the [58 additional examples](src/ranger_gazebo/catalog), 52 require external model assets. Historical `room` and `costmap` recordings are for RViz2 playback only. See the [migration guide](docs/migration.md) for the scene list, pose graph commands and interfaces.

## Gazebo simulation

<p align="center">
  <img src="docs/media/ranger.gif" width="100%" alt="Ranger Mini · Four-wheel independent steering and drive">
</p>

The [official AgileX Ranger Mini model](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/4b4c3114c168d574bccd37fd6b29d9127875e744/ranger/ranger_mini) supplies the CAD geometry. The chassis, four steering assemblies and four wheels use the nine CAD meshes from the original workspace. This project adds the finishes, roof lidar and ROS 2 control interfaces.

The [model notes](src/ranger_gazebo/MODEL.md) document the CAD source, frame changes and inertia data. The Gazebo controller and collision geometry use a 0.35829 m wheelbase, 0.360 m steering track and 0.0935 m tire radius. The package installs the meshes locally.

Keep the same environment variables as in the quick start. Stop the previous launch with Ctrl+C, then choose one command. With `gui:=false` the Gazebo window stays closed. The GPU lidar and optional cameras still need a working Ogre 2 rendering context.

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=mapping rviz:=true
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation rviz:=true
```

Use **2D Goal Pose** in RViz2 to send a goal. In `mapping`, live scans build the map. In `navigation`, AMCL starts at the origin on the [lab map](src/ranger_gazebo/config/lab.yaml) aligned with the [Gazebo world](src/ranger_gazebo/worlds/lab.sdf). For coverage, add `enable_execution:=true` to the `navigation` launch, inspect the route and call the execution service above.

The [base node](src/ranger_gazebo/ranger_gazebo/controller.py) resolves `/cmd_vel` into four steering angles and four wheel rates. The [controllers](src/ranger_gazebo/config/controllers.yaml) run at 100 Hz in front-left, front-right, rear-left, rear-right order. Steering uses position commands (±2.1 rad) and drive uses velocity commands (±20 rad/s). The node limits drive while the wheels align and commands zero speed after 0.5 simulated seconds without a velocity command or steering feedback.

`gz_ros2_control` connects the [eight-joint model](src/ranger_gazebo/urdf/ranger.urdf.xacro) to Gazebo physics. By default `/odom` uses Gazebo ground truth. With `ekf:=true` the filter publishes `/odom` and the simulator publishes `/ground_truth`. Use `cameras:=survey` for the coverage camera on `/demo/survey` or `cameras:=true` for `/demo/oblique` and `/demo/overhead`. See the [recording guide](scripts/demos/README.md#gazebo-fortress) for capture instructions and a shutdown issue in older plugins.

### Test manual driving

Stop navigation first. Run `ros2 launch ranger_gazebo gazebo.launch.py` in terminal 1. Use terminal 2 to check the controllers and test sideways motion.

```bash
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 IGN_PARTITION=ranger_lab
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic pub --rate 20 --times 40 /cmd_vel geometry_msgs/msg/Twist '{linear: {y: 0.25}}'
```

Before publishing velocity, check for three `active` controllers and eight `claimed` command interfaces. Send manual commands only in `base` mode so they cannot compete with Nav2.

<details>
<summary><strong>Supporting demos · steering, mapping, localization and navigation</strong></summary>

### Gazebo · Cartographer and Nav2

[![Gazebo · Cartographer and Nav2](docs/media/gazebo-cartographer.gif)](docs/media/gazebo-cartographer.gif)

A Gazebo camera follows the robot while Cartographer updates the occupancy grid. The right panel overlays laser returns and the orange goal. Nav2 reports success at the end.

### Gazebo · Joystick input and EKF odometry

[![Gazebo · Joystick input and EKF odometry](docs/media/gazebo-fusion.gif)](docs/media/gazebo-fusion.gif)

Scripted Joy messages command forward, lateral, pivot and arc motion. The panel shows wheel-derived body speed, IMU yaw rate, EKF position and the distance to Gazebo ground truth. The base stops when input ends.

### Gazebo · Independent steering and drive

[![Gazebo · Independent steering and drive](docs/media/gazebo-base.gif)](docs/media/gazebo-base.gif)

Two Gazebo cameras follow forward travel, a lateral slide, a pivot and an arc. The readout shows steering angles and wheel rates from `/joint_states`. When the command stream ends, the watchdog stops the wheels.

### Gazebo · Mapping on the move

[![Gazebo · Mapping on the move](docs/media/gazebo-mapping.gif)](docs/media/gazebo-mapping.gif)

SLAM Toolbox builds the map from 720-beam scans. The white dot tracks the estimated robot position as Nav2 drives to the orange goal. The clip ends when `NavigateToPose` succeeds.

### Gazebo · AMCL and coverage preview

[![Gazebo · AMCL and coverage preview](docs/media/gazebo-navigation.gif)](docs/media/gazebo-navigation.gif)

AMCL localizes the robot on the saved lab map. Blue shows the 143-waypoint coverage preview. Orange shows the current Nav2 plan and goal. This run executes a single navigation goal.

### Planar simulation and algorithms

Select a GIF for the full-size view. These trajectory replays sample motion by distance and heading change, shortening stops.

<table>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/steering.gif"><img src="docs/media/steering.gif" width="100%" alt="Independent steering — Wheel vectors change for forward travel, lateral travel and a pivot in place."></a>
      <br><strong>Independent steering</strong><br>
      Wheel vectors change for forward travel, lateral travel and a pivot in place.
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/projection.gif"><img src="docs/media/projection.gif" width="100%" alt="Point cloud projection — A height filter selects the teal returns for a planar laser scan."></a>
      <br><strong>Point cloud projection</strong><br>
      A height filter selects the teal returns for a planar laser scan.
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/slam.gif"><img src="docs/media/slam.gif" width="100%" alt="Online mapping — Laser returns reveal rooms and partitions as the robot moves."></a>
      <br><strong>Online mapping</strong><br>
      Laser returns reveal rooms and partitions as the robot moves.
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/localization.gif"><img src="docs/media/localization.gif" width="100%" alt="AMCL localization — The orange particles represent possible robot poses on a known map."></a>
      <br><strong>AMCL localization</strong><br>
      The orange particles represent possible robot poses on a known map.
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/navigation.gif"><img src="docs/media/navigation.gif" width="100%" alt="Point-to-point navigation — Compare the orange Nav2 plan with the estimated path around two walls."></a>
      <br><strong>Point-to-point navigation</strong><br>
      Compare the orange Nav2 plan with the estimated path around two walls.
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/mission.gif"><img src="docs/media/mission.gif" width="100%" alt="Waypoint execution — Nav2 completes a six-waypoint mission in the simulator."></a>
      <br><strong>Waypoint execution</strong><br>
      Nav2 completes a six-waypoint mission in the simulator.
    </td>
  </tr>
</table>

The eight planar and algorithm examples use two purpose-built simulated worlds, a synthetic point cloud and the project's kinematics and planning code. The offline charging animation uses a step budget. The six-waypoint demo uses 1.4 m spacing and demo-only arrival tolerances of 0.20 m and 0.42 rad. See the [recording and rendering guide](scripts/demos/README.md) for inputs and settings.

</details>

## Planar simulation and map preview

```bash
ros2 launch ranger_bringup ranger.launch.py rviz:=true
```

The default **preview** loads the bundled `mymap.yaml` and publishes a path without commanding motion. Expect **510 waypoints covering 474 reachable samples**. In RViz2, the green line shows the coverage route. During navigation, the orange line shows the current Nav2 plan. Omit `rviz:=true` for headless use.

| Mode | Components | External sensors |
| --- | --- | --- |
| `preview` (default) | Map server and coverage planner | None |
| `navigation` | Map server, omnidirectional AMCL, Nav2 and coverage planner | Required unless simulating |
| `mapping` | SLAM Toolbox and Nav2, without coverage execution | Required unless simulating |

Stop the current launch with Ctrl+C before switching modes. Run `ros2 launch ranger_bringup ranger.launch.py --show-args` for all options.

### Preview a different map

```bash
ros2 launch ranger_bringup ranger.launch.py rviz:=true \
  map:="$PWD/src/ranger_bringup/maps/mymap_large.yaml"
```

Pass the absolute path to a Nav2 map YAML with `map:=...`. Keep the image path inside the YAML relative to that file for portability.

### Run a simulated coverage mission

Use the same isolated domain in both terminals. Verify that no hardware shares the domain.

```bash
# Terminal 1
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 launch ranger_bringup ranger.launch.py mode:=navigation simulation:=true \
  rviz:=true enable_execution:=true
```

Wait for Nav2 to activate. Check the robot pose and coverage path in RViz2. You can also use the goal tool for individual destinations while no mission is running.

```bash
# Terminal 2
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 service call /coverage_planner/execute std_srvs/srv/Trigger '{}'
```

To cancel an active mission, run this command in terminal 2.

```bash
ros2 service call /coverage_planner/cancel std_srvs/srv/Trigger '{}'
```

Execution is disabled by default. With checkpointing off, the planar simulator submits a single `FollowWaypoints` goal and rejects concurrent requests. A successful service response confirms submission. Look for `Coverage complete` in the planner log for the final result. A new map triggers a cancellation request. Cancel before exiting and verify that the robot has stopped. Keep a hardware emergency stop available on a real platform.

### Map and save a room

```bash
# Terminal 1
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 launch ranger_bringup ranger.launch.py mode:=mapping simulation:=true rviz:=true
```

Set goals in RViz2 to explore. The simulator uses the source map to synthesize scans. SLAM Toolbox builds its own occupancy grid from sensor data and TF. Save it from a second terminal.

```bash
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
mkdir -p "$HOME/ranger_maps"
ros2 run nav2_map_server map_saver_cli -f "$HOME/ranger_maps/site"
```

After stopping mapping, pass `mode:=navigation map:="$HOME/ranger_maps/site.yaml"` to the launch file. The planar simulator requires an 8-bit binary PGM (P5), trinary map mode, zero origin yaw and clearance around world coordinates (0, 0).

## Hardware integration

Start the base driver, sensor driver and TF publishers first. Leave simulation off and run `ros2 launch ranger_bringup ranger.launch.py mode:=navigation rviz:=true`. Set the initial pose using **2D Pose Estimate** in RViz2. Verify sensor extrinsics, footprint, speed limits, odometry and emergency stop before a low-speed single-goal test. The execution switch only gates the coverage service. Other Nav2 clients can still send motion goals.

| Interface | Type | Contract |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | Planar lidar or a level point cloud projected with `pointcloud:=true cloud_topic:=/points` and `pointcloud_to_laserscan` |
| `/odom` | `nav_msgs/Odometry` | Base driver publishes in `odom` with `base_link` as child |
| `/cmd_vel` | `geometry_msgs/Twist` | Base accepts longitudinal, lateral and yaw velocity |
| `/map` | `nav_msgs/OccupancyGrid` | Map server or SLAM, reliable with transient local durability |
| `/coverage_path` | `nav_msgs/Path` | Latest planned path, reliable with transient local durability |
| `/follow_waypoints` | `nav2_msgs/action/FollowWaypoints` | Nav2 visits the ordered poses |

The TF chain is `map → odom → base_link → laser`. AMCL, SLAM Toolbox or Cartographer publishes the first transform, the base provides the second, and the robot model supplies sensor extrinsics. Set `use_sim_time:=true` for an external simulator publishing `/clock`. The planar simulator uses wall time and centers `base_link` between the steering axes. Recheck the footprint if the hardware frame differs.

## Packages and configuration

| Package | Responsibilities |
| --- | --- |
| [four_wheel_steering_msgs](src/four_wheel_steering_msgs) | ROS 2 virtual axle commands and feedback |
| [ranger_coverage](src/ranger_coverage) | Four-connected grid sampling, collision checks, sweeping, dock detours and Nav2 dispatch |
| [ranger_gazebo](src/ranger_gazebo) | Fortress lab, eight joints, `ros2_control`, sensor bridges, charging pads, simulated battery and Nav2 launch |
| [ranger_sim](src/ranger_sim) | Wheel kinematics, joint states, odometry, TF and lidar ray casting |
| [ranger_bringup](src/ranger_bringup) | Launch files, maps, RViz2 and [Nav2 settings](src/ranger_bringup/config/nav2.yaml) |

Override `params_file:=...` or `coverage_file:=...` to supply custom settings. The [coverage defaults](src/ranger_bringup/config/coverage.yaml) use 0.65 m spacing, 0.40 m square half-width, a free threshold of 20 and a start at (0, 0). Spacing rounds to whole pixels. The planner checks every edge against occupied and unknown cells, starts at the nearest valid sample and uses breadth-first search to escape dead ends. It reports disconnected samples separately.

Coverage counts reachable samples. Nav2 replans each leg, so measure the actual swept area and choose spacing based on tool width and localization error. The ideal simulator uses a 0.36 m wheelbase, 0.34317 m track and 0.10 m wheel radius. It omits tire slip, steering actuator dynamics and sensor noise. Real deployments need a base driver.

For offline charging plans, leave `range_m` at zero and set both `stations: [x1, y1, x2, y2]` in floating-point meters and a positive integer `battery_steps`. The planner budgets one step per axial edge and 1.4 steps per diagonal edge, reserves a route to the nearest dock, resumes the interrupted sweep and returns to a dock at the end. Insufficient range clears the preview. This model assumes instant charging and controls no physical charger or sprinkler.

## Tests and contributions

```bash
source scripts/env.bash
colcon build
source install/local_setup.bash
colcon test --python-testing pytest --return-code-on-test-failure
colcon test-result --verbose
python3 scripts/smoke_test.py
```

Keep localhost domains 91–93 free for the smoke tests. They check preview protection, published topics, Nav2 activation and mapping. See [Contributing](CONTRIBUTING.md) and the [CI workflow](.github/workflows/ros2.yml).

To test restart recovery in Gazebo, keep localhost domains 87 and 88 free of other nodes and hardware. Run `python3 scripts/check_recovery.py` with a working Fortress rendering context. The [test](scripts/check_recovery.py) drives the simulated base, cancels after two goals and starts a fresh simulation. It checks saved progress, all remaining goals, a mid-sweep recharge and full charge after parking. Logs and JSON files stay under `build/recovery-*/`.

## Migration and license

The [ROS 1 baseline](https://github.com/zk-yue/4WIS4WID_robot_SLAM_and_path_planning/tree/468e11abecbe7d3a73aae392b70d2a85ff0f7b09) contains the historical Cartographer workspace, Gazebo plugins, D* experiments and binary caches. The ROS 2 workspace supports both SLAM Toolbox and Cartographer. Load `.pbstream` files with Cartographer.

The new code is licensed under [Apache-2.0](LICENSE). AgileX declares BSD for the Ranger Mini CAD package without specifying the variant. Confirm the applicable terms before redistributing its meshes. The original example maps have no explicit redistribution license. Check permissions before distributing them. See [NOTICE](NOTICE) for attribution.
