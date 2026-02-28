# carla_AD_algorithm

基于 CARLA 仿真器与 ROS2 bridge 的自动驾驶算法复现与实验项目。

本项目核心目标：在仿真环境中，实现**感知对象输入 → 规划 → 控制 → 车辆执行** 的完整闭环，便于学习、验证和对比不同自动驾驶算法。

## Demo 演示

- [EMPlanner 演示（GIF）](img/emplanner.gif)
- [EMPlanner 演示（png）](img/emplanner1.png)
- [EMPlanner 演示（png）](img/emplanner2.png)
- [CILQR 演示（GIF）](img/cilqr.gif)
- [CILQR 演示（png）](img/cilqr1.png)
- [CILQR 演示（png）](img/cilqr2.png)
- [Lattice 演示（png）](img/lattice1.png) 
- [Lattice 演示（png）](img/lattice2.png)

## 1. 项目定位

- 依托 `carla_ros_bridge` 提供仿真数据与车辆控制接口。
- 在 `src/my_algorithm` 中实现自定义 PNC（Planning & Control）算法。
- 支持多种规划器/控制器切换，用于算法效果对比与参数调优。

## 2. 代码结构（my_algorithm）

`src/my_algorithm` 主要由以下模块组成：

- `pnc_agent`：算法主节点
	- `planning_agent`：订阅车辆状态、障碍物、全局路径，输出局部轨迹。
	- `control_agent`：订阅轨迹与车辆状态，输出 CARLA 控制指令。
- `Planners`：规划算法
	- `emplanner`
	- `lattice`
	- `cilqr_planner`
- `Controllers`：控制算法
	- `pidlqr`
	- `mpc`
	- `cilqr_controller`
- `general_modules`：通用模块（轨迹/车辆模型/Frenet/可视化/日志等）
- `pnc_msgs`：自定义消息（如 `Trajectory`、`TrajectoryPoint`）
- `run_all`：一键启动编排（bridge、车辆、PNC、RViz、辅助工具）
- `scenario`：场景相关脚本与道路边界发布等功能

## 3. 系统数据流

1. CARLA + `carla_ros_bridge` 发布车辆状态、对象列表、地图/航点等话题。  
2. `planning_agent` 结合全局路径、障碍物与目标速度，计算并发布 `/carla/<role_name>/planning_trajectory`。  
3. `control_agent` 计算控制并发布 `/carla/<role_name>/vehicle_control_cmd`。  
4. CARLA 执行控制后产生新状态，进入下一周期，形成闭环。

## 4. 环境依赖

- ROS2_melodic
- CARLA（与 bridge 版本匹配）
- `ros2_bridge/` 相关包（本仓库已包含）
- 规划/控制相关库（如 `OsqpEigen`、`casadi`）

## 5. 编译

在仓库根目录执行：

```bash
colcon build 
source install/setup.bash
```

## 6. 运行

```bash
ros2 launch run_all launch_all.launch.py
```

`launch_all.launch.py` 会按顺序启动 bridge、车辆生成、PNC 节点、waypoint 工具、RViz 等。

## 7. 算法切换（规划/控制）

当前节点内支持以下类型：

- 规划器 `planner_type`：`emplanner` / `lattice` / `cilqr_planner`
- 控制器 `controller_type`：`pid_lqr` / `mpc` / `cilqr`

## 8. 关键话题（默认 role_name=ego_vehicle）

- 输入：
	- `/carla/ego_vehicle/odometry`
	- `/carla/ego_vehicle/imu`
	- `/carla/ego_vehicle/waypoints`
	- `/carla/ego_vehicle/objects`
	- `/carla/ego_vehicle/target_speed`
- 规划输出：
	- `/carla/ego_vehicle/planning_trajectory`
- 控制输出：
	- `/carla/ego_vehicle/vehicle_control_cmd`

## 9. 相关目录

- `src/my_algorithm/`：本项目算法核心
- `ros2_bridge/`：CARLA ROS2 bridge 生态包
- `scenario_runner-0.9.13/`：ScenarioRunner 相关代码

---
