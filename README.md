# H 题飞行任务节点

这个包只复现飞行任务本身：起飞、进入 MAVROS 外部控制、按比赛地图航点遍历、返航降落。视觉识别、动物计数和地面站显示接口先不放进闭环，后续可以在到点 `hold_sec` 阶段挂接识别节点。

## 工程结构

- `h_flight_task/flight_task_node.py`: ROS2 节点，负责 FCU 连接等待、setpoint 预热、模式切换、解锁、起飞、航点遍历、降落。
- `h_flight_task/mission.py`: 航点配置解析、距离判定、yaw 四元数工具。
- `config/h_map_mission.yaml`: 按官方图 A1-A9、B1-B7 编写的示例地图航点。
- `launch/h_flight_task.launch.py`: 任务节点启动文件。
- `test/test_mission.py`: 不依赖 ROS 的配置和数学逻辑测试。
- `/h_flight_task/status`: 当前阶段和航点名，后续视觉节点可以用它判断正在检查哪个格子。

## MID360 / FAST-LIO 定位链路

任务节点默认按 MID360 + FAST-LIO 使用：

```text
MID360 -> FAST-LIO /Odometry -> h_flight_task -> /mavros/vision_pose/pose -> PX4 EKF -> /mavros/local_position/pose
```

节点会订阅 `fast_lio_odom_topic`，默认是 `/Odometry`。收到 FAST-LIO 里程计后，节点会：

- 使用该位置做航点到达判断和禁飞区判断。
- 可选把它转换成 `PoseStamped` 发布到 `/mavros/vision_pose/pose`，供 PX4 融合外部视觉定位。
- 默认仍等待 `/mavros/local_position/pose` 有稳定输出后才进入 OFFBOARD 流程，避免 PX4 还没融合定位就起飞。

常用 launch 参数：

```bash
ros2 launch h_flight_task h_flight_task.launch.py \
  start_paused:=true \
  position_source:=fast_lio_odom \
  fast_lio_odom_topic:=/Odometry \
  publish_vision_pose_from_odom:=true \
  wait_for_mavros_local_position:=true
```

如果你已经有单独的桥节点把 `/Odometry` 转到 `/mavros/vision_pose/pose`，可以关闭本节点的桥接发布：

```bash
ros2 launch h_flight_task h_flight_task.launch.py \
  start_paused:=true \
  publish_vision_pose_from_odom:=false
```

如果想让任务节点完全按 MAVROS 融合后的本地位置判断到点，可以改成：

```bash
ros2 launch h_flight_task h_flight_task.launch.py \
  start_paused:=true \
  position_source:=mavros_local
```

如果 FAST-LIO 的原点和比赛地图 A9/B1 起点不重合，可以用偏移量把 `/Odometry` 平移到任务坐标系：

```bash
ros2 launch h_flight_task h_flight_task.launch.py \
  start_paused:=true \
  odom_offset_x:=0.0 \
  odom_offset_y:=0.0 \
  odom_offset_z:=0.0
```

建议实操时让无人机放在 A9/B1 起点，查看 `/Odometry` 当前 xyz。如果此时 `/Odometry` 是 `(ox, oy, oz)`，而任务起点希望是 `(0, 0, 0)`，则设置：

```text
odom_offset_x = -ox
odom_offset_y = -oy
odom_offset_z = -oz
```

## 坐标约定

官方图中起点在右下角 A9/B1。建议复现场地时把无人机起飞点设置成本地坐标原点：

- `x` 轴：地图向上，B1 到 B7。
- `y` 轴：地图向左，A9 到 A1。
- `z` 轴：高度，单位米。

`config/h_map_mission.yaml` 里默认 `cell_size_m: 1.0`，即一个格子按 1 m 估计。实际复现时只需要量出格距，把 YAML 中航点乘以真实格距，或者保持坐标不变并在定位系统中做比例映射。

## 禁飞区保护

中央灰色区域已经写入 `map.no_fly_zones`，不是普通注释。节点启动读取 YAML 时会检查两件事：

- 任一航点不能落在禁飞区或安全外扩边界内。
- 任意两个相邻航点之间的直线路径不能穿过禁飞区或安全外扩边界。

如果检查失败，节点会直接报错退出，不会开始任务。飞行过程中节点也会用 `/mavros/local_position/pose` 检查当前位置；如果定位显示飞机进入禁飞区，会立刻切入 `LAND` 阶段请求降落。

默认中央禁飞区配置如下：

```yaml
no_fly_zones:
  - {name: central_gray_block, min_x: 2.0, max_x: 3.0, min_y: 3.0, max_y: 6.0, margin_m: 0.20}
```

其中 `margin_m` 是安全外扩距离。实际场地复现时建议按灰色区域实测边界和定位误差重新设置它。

## 推荐流程

1. 准备飞控和 ROS2：
   - PX4 推荐 `OFFBOARD`，ArduPilot 推荐 launch 参数 `use_guided_mode:=true`。
   - 确认 MAVROS2 已启动，至少能看到 `/mavros/state` 和 `/mavros/local_position/pose`。
   - 室内复现需要稳定本地定位来源，比如 motion capture、VIO、光流或仿真定位。

2. 建工作区并编译：

   ```bash
   mkdir -p ~/h_ws/src
   cp -r h_flight_task ~/h_ws/src/
   cd ~/h_ws
   rosdep install --from-paths src -i -y
   colcon build --symlink-install
   source install/setup.bash
   ```

3. 启动 MAVROS：

   ```bash
   ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14557
   ```

   串口真机示例：

   ```bash
   ros2 launch mavros px4.launch fcu_url:=serial:///dev/ttyUSB0:921600
   ```

4. 启动任务节点：

   ```bash
   ros2 launch h_flight_task h_flight_task.launch.py
   ```

   ArduPilot 使用：

   ```bash
   ros2 launch h_flight_task h_flight_task.launch.py use_guided_mode:=true
   ```

5. 任务控制服务：

   ```bash
   ros2 service call /h_flight_task/pause std_srvs/srv/Trigger {}
   ros2 service call /h_flight_task/resume std_srvs/srv/Trigger {}
   ros2 service call /h_flight_task/land_now std_srvs/srv/Trigger {}
   ros2 service call /h_flight_task/abort std_srvs/srv/Trigger {}
   ```

## 和比赛地图对齐

1. 在地面铺设或 Gazebo/RViz 中复现 A1-A9、B1-B7 网格。
2. 把 A9/B1 附近红色起点作为本地定位原点。
3. 先用 `start_paused:=true` 启动，观察 setpoint 是否发布在预期方向。
4. 低高度、低速度验证 `takeoff_hold_A9_B1 -> A8_B1 -> A7_B1` 前几个点。
5. 确认方向无误后，再放完整路径。

## 后续接视觉的位置

每个航点有 `hold_sec`，视觉节点可以订阅相机话题，在无人机到点悬停时识别当前格子的目标。建议后续新增一个 `grid_inspection_node`，由飞行节点发布当前 `waypoint.name`，视觉节点输出 `{cell, animal, count}` 给地面站。
