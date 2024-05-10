# 代码运行说明：
## 1.cartographer纯定位模式/建图
```bash
# 打开终端1
cd cartographer_ros
catkin_make_isolated --install --use-ninja
source ~/cartographer_ros/install_isolated/setup.bash 
```
纯定位：
```
roslaunch cartographer_ros demo_sick_tim571_2d_localization.launch
```
建图:
```
roslaunch cartographer_ros demo_sick_tim571_2d.launch
```

## 2.gazebo+riviz环境开启

更换文件夹位置后需要删除原本build文件夹并重新编译。

```
# 打开终端2
cd ranger_mini_ws
catkin_make
source ./devel/setup.bash
```

大作业1：导航功能测试（全覆盖路径规划不用开启）

```
roslaunch path_planning nav_work.launch 
```

大作业2：全覆盖功能仿真环境开启
```
roslaunch path_planning cover_work.launch 
```

## 3.路径规划程序
执行`src/path_planning/scripts/path_planning.py`
新地图路径规划，只用运行一次，运行成功后会保存路径规划结果以及地图参数。
注：路径规划时可以适当调整代价地图膨胀参数"src/ranger_mini_navigation/config/costmap_common.yaml"中的inflation_radius参数，适当放大有助于防止规划路径过于接近障碍物。

## 4.发布路径规划结果
执行`src/path_planning/scripts/path_pub.py`
发布路径规划结果，可在rviz中直接查看

## 5.发布路径规划点控制机器人运动
执行`src/path_planning/scripts/next_goal.py`


# 修改使用amcl
## 1 发布odom tf坐标变换 
修改文件“src/ugv_gazebo_sim-old_version/ranger/four_wheel_steering_controller/src/four_wheel_steering_controller.cpp"  
```cpp
enable_odom_tf_(true) //第52行: 为true（carto为false）
```

## 2 launch文件中开启amcl
src/ranger_mini_navigation/launch/ranger_mini_lab_amcl.launch中，取消注释  
```cpp
<include file="$(find ranger_mini_navigation)/launch/amcl.launch" />
```
## 3 执行命令行指令
```bash
roslaunch path_planning cover_work.launch 
```

## 4 路径规划程序
执行`src/path_planning/scripts/path_planning.py`
新地图路径规划，只用运行一次，运行成功后会保存路径规划结果以及地图参数。  
注：路径规划时可以适当调整代价地图膨胀参数"src/ranger_mini_navigation/config/costmap_common.yaml"中的`inflation_radius`参数，适当放大有助于防止规划路径过于接近障碍物。

## 5 发布路径规划结果
执行`src/path_planning/scripts/path_pub.py`
发布路径规划结果，可在rviz中直接查看

## 6 发布路径规划点控制机器人运动
执行`src/path_planning/scripts/next_goal.py`




# 其他指令(不用管)
#### 
rostopic list
/four_wheel_steering_controller/cmd_four_wheel_steering
/four_wheel_steering_controller/cmd_vel


rosmsg show four_wheel_steering_msgs/FourWheelSteering
float32 front_steering_angle
float32 rear_steering_angle
float32 front_steering_angle_velocity
float32 rear_steering_angle_velocity
float32 speed
float32 acceleration
float32 jerk

rostopic info /four_wheel_steering_controller/cmd_four_wheel_steering 
Type: four_wheel_steering_msgs/FourWheelSteering

rostopic info /amcl_pose
Type: geometry_msgs/PoseWithCovarianceStamped


rostopic pub /four_wheel_steering_controller/cmd_four_wheel_steering four_wheel_steering_msgs/FourWheelSteering -r 1 "{front_steering_angle: 0.785, rear_steering_angle: 0.785, front_steering_angle_velocity: 0.00001,     
  rear_steering_angle_velocity: 0.00001, speed: 0.15, acceleration: 0.0, jerk: 0.0}"

rostopic pub /four_wheel_steering_controller/cmd_four_wheel_steering four_wheel_steering_msgs/FourWheelSteering -r 1 "{front_steering_angle: -1.58, rear_steering_angle: -1.58, front_steering_angle_velocity: 0.00001,     
rear_steering_angle_velocity: 0.00001, speed: 0.15, acceleration: 0.0, jerk: 0.0}"


打开gazebo：roslaunch ranger_mini_gazebo ranger_mini_empty_world.launch  
打开rviz：roslaunch ranger_mini_rviz ranger_mini_rviz.launch  
开启amcl和move_base：roslaunch ranger_mini_navigation ranger_mini_lab_amcl.launch  
robot_localization ekf:roslaunch robot_localization ekf_yzk.launch  
速度控制：rostopic pub -r 10 /four_wheel_steering_controller/cmd_vel geometry_msgs/Twist  
路径规划：rosrun path_planning path_planning.py

加入robot_localizaition功能包实现ekf：
four_wheel_steering_controller.cpp：中的 enable_odom_tf_(false)
并执行robot_localization ekf:roslaunch robot_localization ekf_yzk.launch