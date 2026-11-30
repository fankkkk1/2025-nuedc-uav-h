# 2025 NUEDC UAV H

2025 年全国大学生电子设计竞赛 H 题无人机飞行任务复现，包含 ROS 2 + MAVROS 的位置控制版和速度控制版。

## 代码结构

本仓库本身是一个 ROS 2 工作区，两个功能包放在 `src/` 下：

```text
2025-nuedc-uav-h/
├── README.md
└── src/
    ├── h_flight_task/           # 位置控制版
    └── h_flight_task_velocity/  # 速度控制版，含 Gazebo 仿真脚本和场景
```

| 功能包 | 控制输出 | 说明 |
| --- | --- | --- |
| [`h_flight_task`](src/h_flight_task/README.md) | `/mavros/setpoint_position/local` | 位置设定、航点任务、MID360 / FAST-LIO 定位接入 |
| [`h_flight_task_velocity`](src/h_flight_task_velocity/README.md) | `/mavros/setpoint_velocity/cmd_vel` | PX4 速度设定、速度与加速度限幅、Gazebo 场景工具 |

两个包的 ROS 名称、配置文件、launch 文件和控制算法均沿用各自原仓库。一次飞行只启动其中一个任务节点，避免同时向同一飞控发送两套控制指令。

## 编译工作区

在已配置 ROS 2 Humble、colcon、MAVROS 及包依赖的 Ubuntu 环境中执行：

```bash
source /opt/ros/humble/setup.bash
git clone https://github.com/fankkkk1/2025-nuedc-uav-h.git
cd 2025-nuedc-uav-h
colcon build --symlink-install --packages-select h_flight_task h_flight_task_velocity
source install/setup.bash
```

下面的操作都从仓库根目录执行。两个包各自 README 中的文件路径相对于对应的包目录；合并后的工作区编译步骤以本页为准。

## 启动任务

先启动飞控、MAVROS 和对应的定位链路，再选择一种控制方式。两种方式都以暂停状态启动。

位置控制版：

```bash
ros2 launch h_flight_task h_flight_task.launch.py \
  start_paused:=true \
  position_source:=fast_lio_odom \
  fast_lio_odom_topic:=/Odometry
```

速度控制版：

```bash
ros2 launch h_flight_task_velocity h_flight_task_velocity.launch.py \
  start_paused:=true \
  position_source:=fast_lio_odom \
  fast_lio_odom_topic:=/Odometry
```

检查定位、坐标方向及任务状态后，使用所选包的恢复服务开始任务：

```bash
# 位置控制版
ros2 service call /h_flight_task/resume std_srvs/srv/Trigger {}

# 速度控制版
ros2 service call /h_flight_task_velocity/resume std_srvs/srv/Trigger {}
```

配置文件分别为：

- 位置控制：[`src/h_flight_task/config/h_map_mission.yaml`](src/h_flight_task/config/h_map_mission.yaml)
- 速度控制：[`src/h_flight_task_velocity/config/h_map_mission_velocity.yaml`](src/h_flight_task_velocity/config/h_map_mission_velocity.yaml)

速度版的 Gazebo 场景和辅助脚本位于 [`src/h_flight_task_velocity/worlds/`](src/h_flight_task_velocity/worlds/) 和 [`src/h_flight_task_velocity/sim/`](src/h_flight_task_velocity/sim/)。

## 算法测试

已具备 Python 和 pytest 的环境可从仓库根目录运行两组不依赖 ROS 的现有测试：

```bash
PYTHONPATH=src/h_flight_task:src/h_flight_task_velocity \
  python3 -m pytest --import-mode=importlib -q \
  src/h_flight_task/test src/h_flight_task_velocity/test
```

`--import-mode=importlib` 用于同时收集两个包中同名的 `test_mission.py`。

## 仓库合并记录

2026-11-30 将以下两个仓库整合为本工作区，并将主仓库重命名为 `2025-nuedc-uav-h`：

| 原仓库 | 合并前 main 提交 | 合并后目录 |
| --- | --- | --- |
| `fankkkk1/2025-nuedc-uav-problem-h` | `c70092b72b73ba0547b0eaa8f95c7e3e355e74f6` | `src/h_flight_task/` |
| [`fankkkk1/h_flight_task_velocity`](https://github.com/fankkkk1/h_flight_task_velocity) | `1ed179313565e6962a6364afb1dd405c13b874c0` | `src/h_flight_task_velocity/` |

本次合并保留两个仓库的完整提交历史。两个包的文件内容与上述提交一致，仅调整所在目录；统一使用说明和忽略规则添加在仓库根目录。
