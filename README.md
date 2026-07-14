# H题飞行任务速度控制版

这是 `25年电赛复现/h_flight_task` 的独立 PX4 + ROS 2 + MAVROS 速度控制版本。
原代码包没有被修改。本包保留原任务的 27 个航点、航点顺序、到点半径、停留时间、
起飞高度、返航和自动降落流程，仅将飞行中的位置设定改为速度设定。

## 控制方式

节点不再发布：

```text
/mavros/setpoint_position/local    geometry_msgs/PoseStamped
```

而是以 20 Hz 持续发布：

```text
/mavros/setpoint_velocity/cmd_vel  geometry_msgs/TwistStamped
```

对当前目标航点，节点在 ROS 本地 ENU/map 坐标系中计算：

```text
速度目标 = position_gain * (目标位置 - 当前位置)
```

然后执行水平巡航限速、垂直限速和每周期加速度限幅。远离航点时以
`cruise_speed` 飞行，接近航点时按距离减速，到达 `acceptance_radius` 后发布零速度。
因此轨迹仍由同一组航点和相邻航点之间的直线航段定义。

MAVROS 负责 ROS ENU 与 PX4 NED 之间的转换。不要在本节点或 YAML 中再次交换 X/Y
或取反 Z。这里沿用原包坐标约定：X 从 B1 指向 B7，Y 从 A9 指向 A1，Z 向上。

## 主要文件

- `h_flight_task_velocity/flight_task_node.py`：速度控制任务状态机。
- `h_flight_task_velocity/mission.py`：任务配置、航点检查和速度生成算法。
- `config/h_map_mission_velocity.yaml`：原轨迹及速度控制参数。
- `launch/h_flight_task_velocity.launch.py`：ROS 2 启动文件。
- `test/test_mission.py`：不依赖 ROS 的算法测试。

## 速度参数

```yaml
mission:
  cruise_speed: 0.8       # 最大水平速度，m/s
  position_gain: 1.2      # 位置误差到速度的比例增益，1/s
  max_vertical_speed: 0.4 # 最大升降速度，m/s
  max_acceleration: 0.8   # 指令最大变化率，m/s^2
  acceptance_radius: 0.18 # 到点判定半径，m
```

首次实机测试建议先将 `cruise_speed` 调为 `0.3`，将 `max_vertical_speed` 调为
`0.2`，确认方向和定位坐标一致后再逐步提高。

## 编译

将本目录中的包放进新的 ROS 2 工作区，不需要复制或修改原 `h_flight_task`：

```bash
mkdir -p ~/h_velocity_ws/src
cp -r h_flight_task_velocity ~/h_velocity_ws/src/
cd ~/h_velocity_ws
rosdep install --from-paths src -i -y
colcon build --symlink-install
source install/setup.bash
```

## 启动

先启动 PX4、MAVROS 和 FAST-LIO，再启动任务：

```bash
ros2 launch h_flight_task_velocity h_flight_task_velocity.launch.py \
  start_paused:=true \
  position_source:=fast_lio_odom \
  fast_lio_odom_topic:=/Odometry
```

确认状态和速度话题：

```bash
ros2 topic echo /h_flight_task_velocity/status
ros2 topic echo /mavros/setpoint_velocity/cmd_vel
ros2 topic hz /mavros/setpoint_velocity/cmd_vel
```

确认无人机位于 A9/B1、定位原点和轴方向正确后恢复任务：

```bash
ros2 service call /h_flight_task_velocity/resume std_srvs/srv/Trigger {}
```

其他控制服务：

```bash
ros2 service call /h_flight_task_velocity/pause std_srvs/srv/Trigger {}
ros2 service call /h_flight_task_velocity/land_now std_srvs/srv/Trigger {}
ros2 service call /h_flight_task_velocity/abort std_srvs/srv/Trigger {}
```

若 FAST-LIO 原点不是起点，可继续使用与原包相同的偏移参数：

```bash
ros2 launch h_flight_task_velocity h_flight_task_velocity.launch.py \
  start_paused:=true \
  odom_offset_x:=-0.12 \
  odom_offset_y:=0.08 \
  odom_offset_z:=-0.03
```

## SITL 检查

上实机前至少检查：

1. 发布的 X 正速度是否让飞机沿 B1 到 B7 方向移动。
2. 发布的 Y 正速度是否让飞机沿 A9 到 A1 方向移动。
3. 正 Z 速度是否使飞机上升。
4. 暂停和定位数据超时后，速度是否立即变为零。
5. Offboard 断链参数是否配置为预期的悬停、降落或返航动作。
6. 完整任务是否依次经过 YAML 中的 27 个航点并返回 A9/B1。

PX4 参数中的速度、加速度和倾角限制仍然有效，并应设置为不高于机体和场地允许值。
本包只支持 PX4 `OFFBOARD`，不再保留原包的 ArduPilot `GUIDED` 兼容参数。
