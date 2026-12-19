# AgileX Ranger Mini 全覆盖路径规划

<p align="center">
  <a href="README.md">English</a> &nbsp; / &nbsp; <b>简体中文</b> &emsp; · &emsp; <a href="#功能演示">功能演示</a> &emsp; · &emsp; <a href="#快速开始">快速开始</a> &emsp; · &emsp; <a href="scripts/demos/README.md">复现演示</a>
</p>

本项目基于 ROS 2 Humble，为 **AgileX Ranger Mini** 四轮独立转向与驱动机器人（4WIS4WID）规划**洒水作业的全覆盖路径**。机器人沿平行作业带往返行驶，遇到障碍时绕行，再回到尚未覆盖的区域。

<p align="center">
  <a href="docs/media/archive-tracks.gif"><img src="docs/media/archive-tracks.gif" width="100%" alt="洒水作业全覆盖路径回放，左侧为房间地图，右侧为代价地图"></a>
</p>

**历史轨迹回放** · 左侧为房间实验（1,138 个位姿），右侧为代价地图实验（165 个位姿）。橙色方块标出各场景的 4 个充电站。[在 RViz2 中回放](docs/migration.md#archived-tracks)

[规划器](src/ranger_coverage/ranger_coverage/planner.py)根据地图、起点、作业间距和安全距离生成覆盖路线，可自动比较横扫与纵扫，选择路点更少的方案。确认路线后，Nav2 逐点导航，`ros2_control` 独立控制四个车轮的转向和驱动，底盘可横移换行。

在 Gazebo 中，机器人会为返程预留电量。若剩余电量不足以完成下一段并安全回站，机器人会记录断点，回站充电后返回断点继续作业。启用进度保存后，重启也能续作。仿真验证的是行驶路线和回充流程，喷头控制与实际洒水面积需另行验证。

## 功能演示

### 横扫还是纵扫？

[![横扫还是纵扫？](docs/media/sweep-axis.gif)](docs/media/sweep-axis.gif)

在同一张实验室地图上，两种方向都覆盖了 122 个可达采样点。使用 `search:=dstar8` 时，`sweep_axis:=auto` 选择纵向，重访从 32 次降至 14 次，规划长度从 101.3 米缩短至 87.8 米。橙色线段表示绕障连接路径。两侧按路点序号同步播放。

<table>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/coverage.gif"><img src="docs/media/coverage.gif" width="100%" alt="覆盖规划 — 规划器通过 130 个路点串联 94 个可达采样格，遇到死路后沿可通行区域折返。"></a>
      <br><strong>覆盖规划</strong><br>
      规划器通过 130 个路点串联 94 个可达采样格，遇到死路后沿可通行区域折返。
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/charging.gif"><img src="docs/media/charging.gif" width="100%" alt="回充与续作 — 规划器预留回站步数，按橙色路径回站，再沿青色路径返回中断点继续作业。"></a>
      <br><strong>离线回充规划</strong><br>
      规划器预留回站步数，按橙色路径回站，再沿青色路径返回中断点继续作业。
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/dstar-repair.gif"><img src="docs/media/dstar-repair.gif" width="100%" alt="D* Lite 动态绕障"></a>
      <br><strong>D* Lite 动态绕障</strong><br>
      模拟栅格中，红色障碍封住通道。D* Lite 从当前位置重新计算，改选代价更低的 B 站。
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/scene-coverage.gif"><img src="docs/media/scene-coverage.gif" width="100%" alt="旧场景全覆盖规划"></a>
      <br><strong>旧场景全覆盖规划</strong><br>
      在迁移后的 <code>world_12_11</code> 地图上，516 个规划路点覆盖 510 个可达采样点。
    </td>
  </tr>
</table>

[复现规划演示](scripts/demos/README.md#coverage-comparisons) · [复现原有平面演示](scripts/demos/README.md#planar-captures)

### 全覆盖路径如何生成

1. **筛选可通行区域。** 将间距取整到地图像素，排除未知区域和障碍物。通过积分图检查四邻接边上整个方形安全区，避免只检查端点而穿过障碍物。
2. **往返扫描与补扫。** 从距离指定起点最近的有效采样点开始，默认沿栅格行往返扫描。遇到死路时，广度优先搜索寻找通往未访问点的最短连接路径。与起点不连通的采样点单独统计。
3. **按需回充续作。** 多源搜索估算到最近充电站的步数，规划器为返程预留电量，模拟回充后返回中断位置继续扫描。

RViz2 中的绿色 `/coverage_path` 表示覆盖路径。`/coverage_markers` 用红色标出脱困连接段、黄色标出回充路线、橙色方块标出充电站。

<details>
<summary><strong>实验室覆盖规划与 Gazebo 验证结果</strong></summary>

[![实验室覆盖规划与 Gazebo 验证结果](docs/media/coverage-lab.gif)](docs/media/coverage-lab.gif)

在 [12 × 8 米实验室](src/ranger_gazebo/config/lab.yaml)中，默认规划器用 143 个路点覆盖 122 个可达采样点。青色表示首次访问，橙色表示重访。下表分别列出全图规划和中央作业区的仿真结果。

| 场景 | 已规划点 / 可达点 | 路点总数 | 重访次数 | 规划长度 | 验证范围 |
| --- | ---: | ---: | ---: | ---: | --- |
| 实验室全图 | 122 / 122 | 143 | 21 | 92.30 米 | 地图规划验证 |
| 中央作业区 | 12 / 12 | 12 | 0 | 7.15 米 | Gazebo 实测完成全部 12 个目标 |

</details>

## 快速开始

首次使用先完成下方的依赖安装。在仓库根目录运行以下命令，只预览实验室全图覆盖路径。

```bash
source scripts/env.bash
colcon build
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 IGN_PARTITION=ranger_lab
ros2 launch ranger_bringup ranger.launch.py rviz:=true \
  map:="$PWD/src/ranger_gazebo/config/lab.yaml"
```

日志应显示 143 个路点，RViz2 中的绿色折线为 `/coverage_path`。无显示器时可省略 `rviz:=true`。

<details>
<summary><strong>首次安装（Ubuntu 22.04）</strong></summary>

先按 [ROS 2 Humble 官方指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置软件源并安装 ROS Base 或 Desktop。然后在仓库根目录运行以下命令。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
sudo apt install -y ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro build-essential
# 仅在系统尚未初始化 rosdep 时运行
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

每个新终端执行 `source scripts/env.bash`，加载 Humble 和已构建的工作区。使用自定义环境时先激活它，或将激活命令放进本机的 `.ros-local.bash`。该文件不进入 Git。修改源码或配置后重新构建，使用普通 `colcon build` 可避开新版 setuptools 与旧版 colcon 的 editable 安装兼容问题。

</details>

### 在 Gazebo 执行 12 路点覆盖任务

按 Ctrl+C 停止预览，在终端 1 保持相同的环境变量。请确保仿真域内没有实车驱动。

要复现自动回充与断点续作，运行下方命令。

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation rviz:=true \
  recharge:=true enable_execution:=true
```

要连续覆盖同一区域，可改用以下启动命令。两条命令任选其一。

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation rviz:=true \
  coverage_file:="$PWD/src/ranger_gazebo/config/coverage_zone.yaml" \
  enable_execution:=true
```

等 Nav2 激活后，确认路线只有 12 个路点。启动组会等待执行请求。在终端 2 发起任务。

```bash
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 IGN_PARTITION=ranger_lab
ros2 service call /coverage_planner/execute std_srvs/srv/Trigger '{}'
```

在终端 1 查看 `Coverage complete` 确认任务完成。需要中止时执行 `ros2 service call /coverage_planner/cancel std_srvs/srv/Trigger '{}'`。覆盖期间不要同时发送其他导航目标。

[作业区配置](src/ranger_gazebo/config/coverage_zone.yaml) 中的 `bounds: [xmin, ymin, xmax, ymax]` 使用地图坐标限定采样点中心。`fixed_yaw: 0.0` 将每个目标朝向设为 0 弧度，便于四轮独立转向底盘横移。Nav2 在路点间仍可能转向或驶出矩形，因此不能把该参数用作安全围栏。省略这两个参数即可按全图采样，目标朝向沿路径变化。

### 回充与续作规则

[回充配置](src/ranger_gazebo/config/recharge.yaml)设定满电续航 10 米，初始电量 74%，每仿真秒补充 12 个百分点。[电池节点](src/ranger_gazebo/ranger_gazebo/battery.py)按 Gazebo 真值累计平移距离耗电，默认读取 `/odom`，启用 EKF 后读取 `/ground_truth`。机器人请求充电、中心距充电点不超过 0.24 米且停稳 0.6 秒后，电量才会上升。该模型使用实验室对齐的地图与里程计坐标，模拟区域停靠，不模拟电池化学特性或机械触点。

每完成一个覆盖路点，规划器检查剩余续航是否足以到达下一点、沿可通行网格回到最近充电区，并留出 11% 的规划余量。Nav2 实际行程可能更长，因此到站电量可能低于这个值。充满后，机器人沿返程路点逆序回到断点。默认在内存中记录进度。设置 `checkpoint_file` 后，可在重启后通过 `resume` 恢复任务。漏点、导航失败、遥测超时或到站后 30 秒仍未充满会终止任务。

在终端 2 执行以下任一命令查看进度或电量。`checkpoint` 从 1 开始计数，`recharges` 只统计中途回充。`complete` 表示全部路点完成且末次回站充满。

```bash
ros2 topic echo /coverage_planner/mission_state --qos-durability transient_local
ros2 topic echo /battery_state --field percentage
```

### 选择规划算法并保存进度

停止前一个启动组，保持上文的隔离环境。在终端 1 启动下方任务。默认使用静态地图、水平扫掠和 BFS。

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation recharge:=true \
  search:=dstar8 sweep_axis:=auto enable_execution:=true \
  route_file:="$HOME/.ros/ranger/aisle.json" \
  checkpoint_file:="$HOME/.ros/ranger/progress.json"
```

在终端 2 按需调用服务。`save_path` 保存当前规划，`load_path` 检查地图、可达点与每条边后仅更新预览。首次执行使用 `execute`，它会重置已有进度。中途停止后，重新启动相同配置，确认定位和路径，调用 `resume`。机器人会先回到最后一个确认完成的路点。启动时不会自动运动。

```bash
ros2 service call /coverage_planner/save_path std_srvs/srv/Trigger '{}'
ros2 service call /coverage_planner/load_path std_srvs/srv/Trigger '{}'
```

```bash
ros2 service call /coverage_planner/resume std_srvs/srv/Trigger '{}'
```

- `sweep_axis` 可选 `horizontal`、`vertical` 或 `auto`。自动模式比较两种方向的路点数量。`search:=dstar` 使用四邻接 D* Lite，`dstar8` 按旧版直行 10、斜行 14 计费，斜行检查整个矩形，避免切过障碍物角点。
- 导航时添加 `use_costmap:=true` 使用 Nav2 全局代价地图。可通行掩码改变会取消在途任务并生成新预览。旧断点与新地图不匹配时无法恢复。充电配置中的 `dock_policy` 可选 `network` 或 `euclidean`。按直线距离选站时也会沿安全网格行驶。
- 断点记录任务进度。整套仿真重启后，车辆位姿与电量会按场景配置重新初始化。首次成功前和任务完成后均不能恢复。
- 启用 `repeat:=true` 后，显式启动的任务会在每轮成功完成后重置断点并继续下一轮，调用 `cancel` 即可停止。`fill_unknown:=true` 用于对比旧版填补封闭未知区域的效果，只允许预览。

### 历史实验与传感器

以下命令分别启动旧场景、历史位姿图预览、手柄控制和历史轨迹回放。每次只运行一组，切换前按 Ctrl+C。

```bash
ros2 launch ranger_gazebo gazebo.launch.py scene:=world_12_11 mode:=navigation ekf:=true rviz:=true
ros2 launch ranger_bringup ranger.launch.py backend:=cartographer rviz:=true \
  state:="$PWD/src/ranger_bringup/states/mymap.pbstream"
ros2 launch ranger_gazebo gazebo.launch.py control:=joy
ros2 run ranger_coverage replay_history --ros-args -p experiment:=room
```

手柄需按住索引 4 的使能键。轴 1、0、3 分别控制前进、横移、转向。`control:=external_joy` 接收已有的 `/joy`，`control:=axles` 接收 `/cmd_four_wheel_steering`。手动模式只用于 `base`。`ekf:=true` 融合实际四轮关节反馈和 IMU 角速度。AMCL 或建图节点负责全局校正。AMCL 导航模式下还可用 `global_ekf:=true` 启用第二个 EKF，在地图坐标系中融合 AMCL 位置、IMU 和车轮反馈。

[9 张旧地图](src/ranger_bringup/maps)和 [3 份位姿图](src/ranger_bringup/states)可独立使用。[10 个作业场景](src/ranger_gazebo/scenes)有配套地图。另有 [58 个扩展示例](src/ranger_gazebo/catalog)，其中 52 个需要外部模型。历史轨迹可选 `room` 或 `costmap`，仅供 RViz2 查看。详见[场景、位姿图与接口说明](docs/migration.md)。

## Gazebo 仿真

<p align="center">
  <img src="docs/media/ranger.gif" width="100%" alt="Ranger Mini · 四轮独立转向与驱动机器人">
</p>

车身、四个转向架和四个车轮采用 [AgileX 官方 Ranger Mini 模型](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/4b4c3114c168d574bccd37fd6b29d9127875e744/ranger/ranger_mini)，与原仓库中的九个 STL 文件一致。项目为模型添加了材质、车顶雷达和 ROS 2 控制接口。

[模型适配说明](src/ranger_gazebo/MODEL.md) 记录了坐标变换、惯性参数和网格来源。Gazebo 的控制器和碰撞模型采用 0.35829 m 轴距、0.360 m 转向轴轮距和 0.0935 m 轮胎半径。网格随包安装，无需另行下载。

启动前在终端中加载上面的环境变量。按 Ctrl+C 关闭当前仿真，再选择一条命令运行。`gui:=false` 关闭 Gazebo 窗口，GPU 雷达和可选相机仍需要可用的 Ogre 2 渲染环境。

```bash
ros2 launch ranger_gazebo gazebo.launch.py mode:=mapping rviz:=true
ros2 launch ranger_gazebo gazebo.launch.py mode:=navigation rviz:=true
```

在 RViz2 里用 **2D Goal Pose** 发送目标。`mapping` 使用实时激光建图，`navigation` 使用与 [Gazebo 场景](src/ranger_gazebo/worlds/lab.sdf) 对齐的[实验室地图](src/ranger_gazebo/config/lab.yaml)，从原点自动初始化 AMCL。要执行覆盖任务，在 `navigation` 启动命令中加 `enable_execution:=true`，检查路径后调用上文的执行服务。

[底盘控制节点](src/ranger_gazebo/ranger_gazebo/controller.py) 将 `/cmd_vel` 分解为四组轮速和转角。[控制器](src/ranger_gazebo/config/controllers.yaml) 以 100 Hz 按左前、右前、左后、右后的顺序控制四个转向位置接口（±2.1 rad）和四个驱动速度接口（±20 rad/s）。转向未对齐时限制驱动速度，速度指令或转向反馈中断 0.5 秒仿真时间后将驱动置零。

`gz_ros2_control` 连接[八关节模型](src/ranger_gazebo/urdf/ranger.urdf.xacro)与仿真物理引擎。`/odom` 默认使用 Gazebo 真值。启用 `ekf:=true` 后，`/odom` 由滤波器发布，真值移至 `/ground_truth`。`cameras:=survey` 启用作业区俯视相机 `/demo/survey`，`cameras:=true` 则发布 `/demo/oblique` 和 `/demo/overhead`。相机录制和旧版插件退出问题见[复现说明](scripts/demos/README.md#gazebo-fortress)。

### 手动测试底盘

先关闭导航，在终端 1 启动 `ros2 launch ranger_gazebo gazebo.launch.py`。用终端 2 检查控制器并测试横移。

```bash
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 IGN_PARTITION=ranger_lab
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic pub --rate 20 --times 40 /cmd_vel geometry_msgs/msg/Twist '{linear: {y: 0.25}}'
```

确认三个控制器均为 `active`，八个命令接口均为 `claimed` 后再发送速度。仅在 `base` 模式手动发速度，避免与 Nav2 同时控制底盘。

<details>
<summary><strong>配套演示 · 底盘、建图、定位与导航</strong></summary>

### Gazebo · Cartographer 建图与导航

[![Gazebo · Cartographer 建图与导航](docs/media/gazebo-cartographer.gif)](docs/media/gazebo-cartographer.gif)

左侧为 Gazebo 相机画面，右侧为 Cartographer 实时地图与激光回波。Nav2 驱动机器人向橙色目标移动，直到导航成功。

### Gazebo · 手柄输入与 EKF 融合

[![Gazebo · 手柄输入与 EKF 融合](docs/media/gazebo-fusion.gif)](docs/media/gazebo-fusion.gif)

脚本通过模拟手柄消息控制直行、横移、原地转向和弧线行驶。右侧显示车轮估计的底盘平移速度、IMU 偏航角速度、EKF 位置及其与 Gazebo 真值的位置偏差。停止发送消息后，车辆自动停下。

### Gazebo · 四轮独立转向与驱动

[![Gazebo · 四轮独立转向与驱动](docs/media/gazebo-base.gif)](docs/media/gazebo-base.gif)

斜视和俯视画面来自 Gazebo 的两台相机。机器人依次直行、横移、原地旋转、走弧线，随后停止接收指令并自动停车。右侧显示 `/joint_states` 反馈的四轮转角和驱动角速度。

### Gazebo · 边建图边导航

[![Gazebo · 边建图边导航](docs/media/gazebo-mapping.gif)](docs/media/gazebo-mapping.gif)

SLAM Toolbox 根据 720 束激光回波构建地图。白点为机器人估计位置，橙点为 Nav2 目标。到达后，`NavigateToPose` 返回成功。

### Gazebo · AMCL 定位与覆盖预览

[![Gazebo · AMCL 定位与覆盖预览](docs/media/gazebo-navigation.gif)](docs/media/gazebo-navigation.gif)

机器人在已知地图上定位并驶向单个目标。蓝线是包含 143 个路点的覆盖预览，橙色表示当前 Nav2 规划和目标。本段只执行单点导航。

### 平面仿真与算法演示

点击动图可查看原图。以下轨迹回放按行驶距离和转角采样，停顿已缩短。

<table>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/steering.gif"><img src="docs/media/steering.gif" width="100%" alt="四轮独立转向 — 观察直行、横移和原地旋转时各轮的转角与速度方向。"></a>
      <br><strong>四轮独立转向</strong><br>
      观察直行、横移和原地旋转时各轮的转角与速度方向。
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/projection.gif"><img src="docs/media/projection.gif" width="100%" alt="点云投影 — 高度过滤器选出青色点，将它们投影为二维激光扫描。"></a>
      <br><strong>点云投影</strong><br>
      高度过滤器选出青色点，将它们投影为二维激光扫描。
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/slam.gif"><img src="docs/media/slam.gif" width="100%" alt="在线建图 — 机器人沿橙色轨迹移动，激光回波逐步勾勒房间和隔墙。"></a>
      <br><strong>在线建图</strong><br>
      机器人沿橙色轨迹移动，激光回波逐步勾勒房间和隔墙。
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/localization.gif"><img src="docs/media/localization.gif" width="100%" alt="AMCL 定位 — 橙色粒子表示机器人可能的位姿，青色轨迹显示定位结果。"></a>
      <br><strong>AMCL 定位</strong><br>
      橙色粒子表示机器人可能的位姿，青色轨迹显示定位结果。
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <a href="docs/media/navigation.gif"><img src="docs/media/navigation.gif" width="100%" alt="自主导航 — 对比橙色的 Nav2 规划路线和青色的实际定位轨迹，观察机器人绕过两道隔墙。"></a>
      <br><strong>自主导航</strong><br>
      对比橙色的 Nav2 规划路线和青色的实际定位轨迹，观察机器人绕过两道隔墙。
    </td>
    <td width="50%" valign="top">
      <a href="docs/media/mission.gif"><img src="docs/media/mission.gif" width="100%" alt="路点执行 — Nav2 在仿真中依次完成六个路点，已到达的路点变为青色。"></a>
      <br><strong>路点执行</strong><br>
      Nav2 在仿真中依次完成六个路点，已到达的路点变为青色。
    </td>
  </tr>
</table>

八段平面与算法演示来自两张专用仿真地图、合成点云和项目的运动学与规划计算。其中的回充算法动图采用步数预算。六路点演示使用 1.4 m 间距和单独的到达容差（0.20 m、0.42 rad），项目默认值保持不变。详见[录制与渲染说明](scripts/demos/README.md)。

</details>

## 轻量平面仿真与地图预览

```bash
ros2 launch ranger_bringup ranger.launch.py rviz:=true
```

默认进入 **只读预览**。小地图应显示 510 个路点，覆盖 474 个可达采样格。绿色折线表示覆盖路径，橙色折线表示导航时的 Nav2 全局路径。无显示器时省略 `rviz:=true`。按 Ctrl+C 关闭当前启动组后再切换模式。

| 模式 | 提供的功能 | 需要外部传感器 |
| --- | --- | --- |
| `preview`（默认） | map_server、覆盖规划、可选 RViz2 | 无 |
| `navigation` | 已知地图、AMCL 全向定位、Nav2、覆盖规划 | 平面仿真关闭时需要 |
| `mapping` | SLAM Toolbox 在线建图、Nav2，建图期间不下发覆盖任务 | 平面仿真关闭时需要 |

### 预览其他地图

```bash
ros2 launch ranger_bringup ranger.launch.py rviz:=true \
  map:="$PWD/src/ranger_bringup/maps/mymap_large.yaml"
```

用 `map:=/absolute/path/to/map.yaml` 指定自己的 Nav2 地图。外部地图的图像路径建议相对于 YAML 文件。查看所有参数可运行 `ros2 launch ranger_bringup ranger.launch.py --show-args`。

### 在仿真中执行覆盖

为避免仿真和真车共享 `/cmd_vel`，下列命令使用独立的本机 ROS 域。两个终端都要设置相同的域，请确保该域没有真实设备。

```bash
# 终端 1
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 launch ranger_bringup ranger.launch.py mode:=navigation simulation:=true \
  rviz:=true enable_execution:=true
```

等待 Nav2 激活，在 RViz2 检查绿色路线与机器人位置。可以单独用 RViz2 的目标工具做点到点导航。执行覆盖时不要同时发送其他导航目标。

```bash
# 终端 2
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 service call /coverage_planner/execute std_srvs/srv/Trigger '{}'
```

如需中止任务，在终端 2 执行下列命令。

```bash
ros2 service call /coverage_planner/cancel std_srvs/srv/Trigger '{}'
```

执行服务默认禁用。未启用断点文件时，平面仿真每次调用提交一轮 `FollowWaypoints`，拒绝重复请求。服务的成功响应表示已提交，最终状态见规划节点日志，任务完成时打印 `Coverage complete`。任务期间收到新地图将请求取消旧任务。退出前先取消正在执行的任务，确认底盘停止。服务取消不能替代硬件急停。

### 建图和保存

```bash
# 终端 1，使用上面的仿真域
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 launch ranger_bringup ranger.launch.py mode:=mapping simulation:=true rviz:=true
```

通过 RViz2 设置导航目标，让机器人观测不同区域。仿真器读取 `map` 参数指定的环境模拟激光，SLAM Toolbox 只使用传感器和 TF 建图。另开同域终端保存地图。

```bash
source scripts/env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
mkdir -p "$HOME/ranger_maps"
ros2 run nav2_map_server map_saver_cli -f "$HOME/ranger_maps/site"
```

关闭建图后可用 `mode:=navigation map:="$HOME/ranger_maps/site.yaml"` 加载地图。平面仿真只读取原点偏航为零的 8 位 P5 PGM 三值地图，且要求世界坐标 (0, 0) 附近有足够空间。

## 接入机器人

关闭所有仿真，先启动自己的底盘、传感器和 TF 发布器，然后运行 `ros2 launch ranger_bringup ranger.launch.py mode:=navigation rviz:=true`。在 RViz2 用 **2D Pose Estimate** 指定初始位姿。实车部署前核对雷达外参、足迹、速度限制、里程计及急停，先做低速单点验证。覆盖执行开关只限制本项目的执行服务，Nav2 仍会处理其他客户端的目标。

| 接口 | 类型 | 约定 |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | 雷达提供，或用 `pointcloud:=true cloud_topic:=/points` 从水平安装的点云雷达投影，需安装 `pointcloud_to_laserscan` |
| `/odom` | `nav_msgs/Odometry` | 底盘提供，父坐标系 `odom`，子坐标系 `base_link` |
| `/cmd_vel` | `geometry_msgs/Twist` | 底盘接收，支持纵向、横向及绕 Z 轴角速度 |
| `/map` | `nav_msgs/OccupancyGrid` | 地图服务器或 SLAM 提供，可靠、Transient Local |
| `/coverage_path` | `nav_msgs/Path` | 规划器输出，可靠、Transient Local，保留最新路径 |
| `/follow_waypoints` | `nav2_msgs/action/FollowWaypoints` | Nav2 执行路径中的有序路点 |

TF 链为 `map → odom → base_link → laser`。AMCL、SLAM Toolbox 或 Cartographer 发布第一段，底盘提供第二段，机器人模型提供雷达外参。外部仿真发布 `/clock` 时设置 `use_sim_time:=true`。平面仿真使用墙钟，车辆几何中心为 `base_link`。若实车坐标原点不同，需要重新核定足迹。

## 规划与配置

- [four_wheel_steering_msgs](src/four_wheel_steering_msgs) 定义虚拟前后轴指令和反馈。
- [ranger_coverage](src/ranger_coverage) 将占用栅格转换为四连通采样图。未知区域和超过阈值的栅格不可通行。沿每条边检查整个方形安全区，从最接近配置起点的可行格开始往返扫描。死路通过广度优先搜索连接到最近的未访问格。日志单独统计断开的采样格。
- [ranger_gazebo](src/ranger_gazebo) 提供 Fortress 场景、八关节模型、`ros2_control`、传感器桥接、充电区、电池仿真和 Nav2 启动文件。
- [ranger_sim](src/ranger_sim) 按旧控制器的轴距 0.36 m、轮距 0.34317 m、轮半径 0.10 m 计算四轮转角与驱动速度，发布关节、里程计、TF 和二维扫描。理想运动学模型忽略轮胎打滑、转向执行器动态和传感器噪声。实车需要独立底盘驱动。
- [ranger_bringup](src/ranger_bringup) 集中管理启动、地图、RViz2 和 [Nav2 参数](src/ranger_bringup/config/nav2.yaml)。可用 `params_file:=...` 和 `coverage_file:=...` 指向自己的参数文件。

[覆盖参数](src/ranger_bringup/config/coverage.yaml) 默认采样间距 0.65 m，安全区半宽 0.40 m，可通行阈值 20，起点为地图坐标 (0, 0)。间距取整到地图像素。按作业幅宽和定位误差设置间距。覆盖统计只针对可达采样格，Nav2 会为每段单独规划，实际轨迹和喷洒范围需要另外测量。

离线步数模型需保持 `range_m` 为 0，同时设置 `stations: [x1, y1, x2, y2]`（浮点数，单位米）和正整数 `battery_steps`。规划器按直行一步、斜行 1.4 步估算耗电，保留到最近充电点的路径预算，插入往返并在末尾回站。预算不足会清空预览。该模型假设到站即充满，不控制物理充电或喷头。

## 测试与贡献

```bash
source scripts/env.bash
colcon build
source install/local_setup.bash
colcon test --python-testing pytest --return-code-on-test-failure
colcon test-result --verbose
python3 scripts/smoke_test.py
```

冒烟测试依次使用本机 ROS 域 91、92、93，检查预览保护、话题、Nav2 激活与建图。确保这些域空闲。参见 [贡献说明](CONTRIBUTING.md) 和 [CI 工作流](.github/workflows/ros2.yml)。

要验证 Gazebo 重启续作，请确保本机 ROS 域 87、88 没有其他节点或硬件，并配置好 Fortress 渲染环境。运行 `python3 scripts/check_recovery.py` 后，[测试脚本](scripts/check_recovery.py)会驱动仿真车在完成两个路点后取消任务，重启仿真并从文件恢复进度，检查剩余路点、途中回充和最终回站充满。日志及 JSON 文件保存在 `build/recovery-*/`。

## 迁移与许可

旧版工作区见 [ROS 1 基线 468e11a](https://github.com/zk-yue/4WIS4WID_robot_SLAM_and_path_planning/tree/468e11abecbe7d3a73aae392b70d2a85ff0f7b09)。历史 Cartographer、Gazebo 插件、D* 实验脚本及二进制缓存不参与 ROS 2 构建。新版可选择 SLAM Toolbox 或 Cartographer。旧版 `.pbstream` 由 Cartographer 读取。

新代码采用 [Apache-2.0](LICENSE)。AgileX 的模型包声明使用 BSD，未注明具体版本，分发网格前请核实适用条款。原地图没有明确的授权声明，发布或再分发前需确认权利。来源与适用范围见 [NOTICE](NOTICE)。
