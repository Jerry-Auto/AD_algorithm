# pnc_agent 详细说明

`pnc_agent` 是本项目 PNC（Planning & Control）核心包，包含两个 ROS2 节点：

- `planning_agent`：负责局部轨迹规划
- `control_agent`：负责轨迹跟踪控制并发布车辆控制指令

该包在 CARLA + `carla_ros_bridge` 环境中工作，构成“状态输入 -> 规划 -> 控制 -> 执行”的闭环。

---

## 1. 包内结构

- `src/planning_agent.cpp`：规划节点主逻辑
- `src/control_agent.cpp`：控制节点主逻辑
- `launch/my_pnc_launch.py`：同时启动规划+控制节点
- `include/pnc_agent/*.h`：节点类定义

---

## 2. 通讯方式总览

### 2.1 节点间关系

- `planning_agent` 订阅 CARLA 状态与环境信息，发布局部轨迹
- `control_agent` 订阅局部轨迹与车辆状态，发布控制命令

核心链路：

1. `/carla/<role_name>/odometry`、`/imu`、`/waypoints`、`/objects`、`/target_speed` 等输入到 `planning_agent`
2. `planning_agent` 输出 `/carla/<role_name>/planning_trajectory`（`pnc_msgs/msg/Trajectory`）
3. `control_agent` 读取规划轨迹，输出 `/carla/<role_name>/vehicle_control_cmd`（`carla_msgs/msg/CarlaEgoVehicleControl`）
4. CARLA 执行后更新状态，进入下一周期

### 2.2 通讯模型

- 仅使用 **Topic（发布/订阅）** 通讯
- 当前未使用 service/action

### 2.3 QoS（代码当前实现）

`planning_agent` 与 `control_agent` 主要订阅均使用：

- history depth: `10`
- reliability: `RELIABLE`
- durability: `VOLATILE`

---

## 3. planning_agent 说明

### 3.1 功能

- 融合车辆状态、全局路径、障碍物、目标速度
- 调用指定规划器（`emplanner` / `lattice` / `cilqr_planner`）
- 输出局部轨迹到控制模块
- 可选输出日志与可视化

### 3.2 订阅话题（输入）

1. `/carla/<role_name>/odometry`  
   类型：`nav_msgs/msg/Odometry`

   主要使用字段：
   - `pose.pose.position.{x,y,z}`：车辆在地图坐标系的位置（米）
   - `pose.pose.orientation`：车辆姿态四元数（用于计算航向角）
   - `twist.twist.linear.{x,y}`：线速度分量（米/秒）

   在节点中用于更新：
   - `x, y, z`
   - `v = sqrt(vx^2 + vy^2)`
   - `heading`

2. `/carla/<role_name>/imu`  
   类型：`sensor_msgs/msg/Imu`

   主要使用字段：
   - `linear_acceleration.{x,y}`：线加速度（米/秒²）

   在节点中用于更新：
   - `ax, ay`

3. `/carla/ego_vehicle/vehicle_info`  
   类型：`carla_msgs/msg/CarlaEgoVehicleInfo`

   主要使用字段：
   - `id`：车辆 actor id

   说明：该话题在代码中是硬编码 `ego_vehicle`，不随 `role_name` 变化。

4. `/carla/<role_name>/target_speed`  
   类型：`std_msgs/msg/Float64`

   主要使用字段：
   - `data`：目标速度，单位 **km/h**

   在节点内部会转换为 m/s：`reference_speed = data / 3.6`。

5. `/carla/road_boundaries`  
   类型：`std_msgs/msg/Float32MultiArray`

   约定格式（代码注释）：
   - `[resolution, left_0, right_0, left_1, right_1, ...]`

   含义：
   - `resolution`：道路宽度采样分辨率（沿参考线采样间隔）
   - `left_i`：第 i 个采样点左边界宽度（米）
   - `right_i`：第 i 个采样点右边界宽度（米）

6. `/carla/<role_name>/waypoints`  
   类型：`nav_msgs/msg/Path`

   主要使用字段：
   - `poses[].pose.position.{x,y}`：全局路径点

   作用：收到新全局路径后，节点会重建 planner 并更新参考线。

7. `/carla/ego_vehicle/objects`  
   类型：`derived_object_msgs/msg/ObjectArray`

   主要使用字段（每个对象）：
   - `id`
   - `pose.position.{x,y,z}`
   - `pose.orientation`
   - `twist.linear.{x,y,z}`
   - `shape.dimensions[]`（长宽高）

   处理逻辑：
   - 转换到内部障碍物结构
   - 过滤距离 ego 超过 100 m 的障碍物

### 3.3 发布话题（输出）

1. `/carla/<role_name>/planning_trajectory`  
   类型：`pnc_msgs/msg/Trajectory`

   消息定义：
   - `Trajectory.msg`：`TrajectoryPoint[] points`
   - `TrajectoryPoint.msg` 字段：
     - `x, y`：轨迹点位置（米）
     - `heading`：航向角（弧度）
     - `kappa`：曲率（1/米）
     - `v`：速度（米/秒）
     - `ax, ay`：纵/横向加速度（米/秒²）
     - `a_tau`：沿切向加速度（米/秒²）
     - `time_stamped`：该轨迹点对应时间戳/相对时刻（由规划器生成）

### 3.4 运行频率

- 规划主循环由定时器触发，默认周期：`0.2 s`（约 5 Hz）

---

## 4. control_agent 说明

### 4.1 功能

- 读取当前车辆状态与规划轨迹
- 调用控制器（`pid_lqr` / `mpc` / `cilqr`）计算控制量
- 发布 CARLA 控制命令（油门/制动/转向）
- 可选输出控制日志

### 4.2 订阅话题（输入）

1. `/carla/<role_name>/odometry`  
   类型：`nav_msgs/msg/Odometry`

   主要使用字段：
   - `pose.pose.position.{x,y,z}`
   - `pose.pose.orientation`（转为 heading）
   - `twist.twist.linear.{x,y,z}`（合速度）

2. `/carla/<role_name>/imu`  
   类型：`sensor_msgs/msg/Imu`

   主要使用字段：
   - `linear_acceleration.{x,y}`

3. `/carla/ego_vehicle/vehicle_info`  
   类型：`carla_msgs/msg/CarlaEgoVehicleInfo`

   主要使用字段：
   - `id`

   说明：该话题同样在代码中硬编码 `ego_vehicle`。

4. `/carla/<role_name>/planning_trajectory`  
   类型：`pnc_msgs/msg/Trajectory`

   处理逻辑：
   - 空轨迹或点数太少（<5）会被忽略
   - 转换为内部轨迹向量后供控制器使用

### 4.3 发布话题（输出）

1. `/carla/<role_name>/vehicle_control_cmd`  
   类型：`carla_msgs/msg/CarlaEgoVehicleControl`

   主要使用字段：
   - `throttle`：油门 [0,1]
   - `brake`：制动 [0,1]
   - `steer`：转向（归一化）
   - `hand_brake`、`manual_gear_shift` 等标志位

2. `real_speed`  
   类型：`std_msgs/msg/Float64`

   含义：控制节点内部发布的当前速度（调试用途）

3. `real_heading`  
   类型：`std_msgs/msg/Float64`

   含义：控制节点内部发布的当前航向角（调试用途）

### 4.4 运行频率

- 控制主循环由定时器触发，默认周期：`0.02 s`（约 50 Hz）

---

## 5. 节点参数与使用


### 5.1 planning_agent 参数

- `role_name`（string，默认 `ego_vehicle`）
- `planner_type`（string，默认 `cilqr_planner`）
  - 可选：`emplanner` / `lattice` / `cilqr_planner`
- `enable_planner_log`（bool，默认 `true`）
- `enable_file_log`（bool，默认 `true`）
- `file_log_dir`（string，默认 `log`）

### 5.2 control_agent 参数

- `role_name`（string，默认 `ego_vehicle`）
- `controller_type`（string，默认 `cilqr`）
  - 可选：`pid_lqr` / `mpc` / `cilqr`
- `enable_controller_log`（bool，默认 `false`）
- `enable_file_log`（bool，默认 `true`）
- `file_log_dir`（string，默认 `log`）

### 5.3 启动方式

1. 启动两个节点（推荐）

```bash
ros2 launch pnc_agent my_pnc_launch.py role_name:=ego_vehicle
```

2. 分别启动（便于单独调试）

```bash
ros2 run pnc_agent planning_agent --ros-args -p role_name:=ego_vehicle -p planner_type:=lattice
ros2 run pnc_agent control_agent --ros-args -p role_name:=ego_vehicle -p controller_type:=mpc
```

3. 在整套系统中启动（推荐实验使用）

```bash
ros2 launch run_all launch_all.launch.py
```

---
