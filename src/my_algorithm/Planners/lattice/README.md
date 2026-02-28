# Lattice 规划器详细讲解
---

## 1. 包结构与职责

### 1.1 目录结构

- `include/lattice/lattice_planner.h`：规划主类 `latticePlanner` 对外接口
- `include/lattice/trajectory1d_generator.h`：一维候选（纵向/横向）生成
- `include/lattice/trajectory_evaluator.h`：候选组合打分与排序
- `include/lattice/lattice_collision_detection.h`：碰撞检测与障碍物预测
- `include/lattice/lattice_types.h`：Frenet点、候选类型、候选对结构
- `include/lattice/planner_weights.h`：所有可调参数（采样/权重/约束/归一化）
- `src/*.cpp`：上述模块实现
- `test/*.cpp`：模块级可执行测试入口

### 1.2 核心类关系

1. `latticePlanner` 是主入口：
   - 接收自车、障碍物、目标速度
   - 协调候选生成、过滤、打分、拼接
2. `Trajectory1DGenerator`：
   - 生成 `s(t)` 纵向候选
   - 生成 `d(s)` 横向候选
3. `TrajectoryEvaluator`：
   - 计算代价，建立优先队列（低代价优先）
   - 将一维组合转换成笛卡尔轨迹
4. `latticeCollisionDetection`：
   - 静态障碍物转换到 SL 并做横向候选预过滤
   - 动态障碍物按时间离散预测，用于代价中的距离惩罚

---

## 2. 数据结构说明（lattice_types）

### 2.1 `latticeFrenetPoint`

继承自 `general::FrenetPoint`，保留典型 Frenet 状态：
- 纵向：`s, s_dot, s_dot_dot`
- 横向：`l, l_dot, l_dot_dot, l_prime, l_prime_prime`

扩展字段：
- 三阶导：`s_d_d_d`, `l_d_d_d`
- 额外导数：`l_dot_prime`, `l_dot_dot_prime`
- 便于调试的笛卡尔字段：`x,y,yaw,cur,v`

### 2.2 候选结构

- `LonCandidate`：
  - `curve`: 一维多项式（纵向）
  - `T`: 轨迹时长
- `LatCandidate`：
  - `curve`: 一维多项式（横向）
  - `T`: 与纵向匹配的持续时间
  - `param_s`: 横向曲线参数长度（`d(s)` 的有效 `s` 范围）
- `CandidatePair`：一个纵向+横向组合及其 `cost`

---

## 3. 一次规划周期主流程（lattice_planner.cpp）

`latticePlanner::plan(...)` 的关键步骤如下：

1. **更新轨迹管理器状态**
   - `TrajectoryManager` 更新当前时间和 ego 状态
   - 计算规划起点（支持轨迹拼接）

2. **起点转 Frenet 并归一化**
   - 将规划起点投影到全局参考线 Frenet 坐标
   - 记录 `s_offset_` 与 `t_offset_`
   - 内部候选统一以相对坐标起点 `s=0,t=0` 生成

3. **更新碰撞检测器**
   - 把当前障碍物、参考线、规划起始时间喂给 `latticeCollisionDetection`
   - 内部做静态分类和动态预测缓存

4. **前车检测（简化启发式）**
   - 仅考虑速度接近参考速度的障碍物
   - 取自车前方、横向偏移较小、最近者作为 leader
   - 若存在 leader 进入跟车模式，否则巡航模式

5. **生成纵向候选**
   - 跟车：`GenerateLongitudinalFollowing`
   - 巡航：`GenerateLongitudinalCruising`

6. **纵向候选预过滤**
   - 按 `filter_dt` 离散速度曲线
   - 使用 `TrajectoryManager::isSpeedProfileValid` 过滤不满足速度/加速度/jerk 约束的候选

7. **生成横向候选 + 预过滤**
   - 以纵向候选时长 `T` 生成横向 `d(s)` 候选
   - 通过 `HasOverlapWithStaticObstacles` 做静态障碍快速剔除

8. **组合评分排序**
   - `TrajectoryEvaluator::RankPairs` 对所有组合算综合代价
   - 压入优先队列（最小代价优先）

9. **取最优并输出**
   - 取队头组合，`CombineToCartesian` 生成轨迹
   - 交由 `TrajectoryManager::stitchTrajectory` 与历史轨迹拼接
   - 返回最终轨迹

---

## 4. 一维候选生成（trajectory1d_generator.cpp）

## 4.1 纵向巡航候选 `GenerateLongitudinalCruising`

- 时间 `T` 在 `[sample_min_time, sample_max_time]` 内按 `sample_time_step` 采样
- 使用四次多项式拟合 `s(t)`，约束目标更偏“速度终点”而非“位置终点”
- 终点速度趋向 `reference_speed`

直观上：让纵向速度自然收敛到期望速度，适用于前方无车的巡航。

### 4.2 纵向跟车候选 `GenerateLongitudinalFollowing`

- 同样按时间采样 `T`
- 终点位置设为 `leader.s - 8.0`（安全缓冲）
- 终点速度取 `min(reference_speed, leader.v)`

直观上：优先保持与前车的安全纵距，不盲目追赶巡航速度。

### 4.3 横向候选 `GenerateLateralCandidates`

- 横向曲线采用 `d(s)` 形式（以纵向弧长为参数）
- `end_s` 候选集合：`{10, 20, 40, 80}`，并补充 `reference_speed * T`
- 每个 `end_s` 下在 `[-sample_lat_width, sample_lat_width]` 范围按 `sample_width_length` 采样横向终点
- 拟合曲线边界：起点 `(l, l', l'')` 到终点 `(l_end, 0, 0)`

---

## 5. 代价评估与排序（trajectory_evaluator.cpp）

## 5.1 代价组成

综合代价：

\[
J = w_{st\_obj}J_{lon\_obj} + w_{st\_jerk}J_{lon\_jerk} + w_{st\_acc}J_{lon\_acc} + w_{prog}J_{progress}
+ w_{lt\_offset}J_{lat\_offset} + w_{lt\_acc}(J_{lat\_shape}+J_{lat\_comfort})
+ w_{cent}J_{centripetal} + w_{obs}J_{obstacle}
\]

其中各项大多经过归一化（近似 0~1）。

### 5.2 关键分项含义

1. `LonObjectiveCost`
   - 纵向速度误差（后时刻更高权重）

2. `LonComfortCost`
   - 纵向 jerk 的 RMS 惩罚

3. `ProgressCost`
   - “进展不足”惩罚：终点位移低于 `target_speed * T`

4. `LatOffsetCost`
   - 横向偏移惩罚（当前实现对均值偏移权重较高）

5. `LatComfortCost`
   - 用近似横向加速度（由 `d'(s), d''(s), s_dot, s_ddot`）度量舒适性

6. `CentripetalAccelerationCost`
   - 基于参考线曲率的向心加速度惩罚 `v^2 * kappa`

7. `ObstacleDistanceCost`
   - 对轨迹各时刻与预测障碍物最近距离做时间平均惩罚

### 5.3 候选排序策略

- 当前实现是 **全笛卡尔积组合**：`|Lon| * |Lat|` 全评估
- 每组结果放入最小堆（优先队列）
- 规划器按代价从小到大依次尝试

---

## 6. 轨迹组合与坐标转换（CombineToCartesian）

对每个离散时刻 `t`：

1. 从纵向候选取 `s(t), s_dot(t), s_ddot(t)`
2. 用 `s(t)` 查询横向候选 `d(s), d'(s), d''(s)`
   - 若 `s > lat.param_s`，使用末端二阶外推
3. 构造 Frenet 点并恢复绝对量：
   - `s_abs = s + s_offset`
   - `t_abs = t + start_time`
4. 通过 `FrenetFrame::frenet_to_cartesian` 转为笛卡尔轨迹点

这一步是 Lattice 的核心“组合器”：把纵向时域与横向空域统一到笛卡尔轨迹上。

---

## 7. 碰撞检测与障碍物预测（lattice_collision_detection.cpp）

## 7.1 静态障碍预处理

- 根据速度阈值 `static_speed_threshold` 将低速障碍视为静态
- 将障碍投影到 Frenet，转换成 `SLObstacle`
- 横向候选预过滤时按 `collide_ds` 沿 `s` 采样，检查 `(s,l)` 是否落入静态障碍安全域

意义：在“横向阶段”提前剪枝，减少无效组合。

### 7.2 动态障碍预测

- 以规划起始绝对时间为基准
- 在 `[t0, t0 + sample_max_time]` 内按 `rank_dt` 离散
- 线性恒速模型：
  - `x(t)=x0+vx*dt`
  - `y(t)=y0+vy*dt`
- 形成 `predicted_obstacles_` 时间索引表

### 7.3 距离查询

`DistanceToObstaclesAtTime(traj_point, t_abs)`：
- 用 `t_abs` 映射到预测表索引
- 计算轨迹点到该时刻全部预测障碍物最小距离

该距离用于 `ObstacleDistanceCost`，不是硬碰撞判定，而是软惩罚。

---

## 8. 参数体系（planner_weights.h）

## 8.1 采样参数 `SamplingParams`

- 纵向采样窗口：`sample_min_time/max_time/time_step`
- 横向偏移范围：`sample_lat_width`
- 横向步长：`sample_width_length`
- 过滤采样间隔：`filter_dt`
- 排序评估时间步长：`rank_dt`

### 8.2 权重参数 `WeightParams`

- `weight_st_object`：速度目标
- `weight_st_jerk`：纵向舒适
- `weight_lt_offset`：横向偏移
- `weight_lt_acc`：横向动态舒适
- `weight_obstacle`：障碍距离惩罚
- `weight_Progress`：进展激励
- `weight_centripetal`：向心加速度

### 8.3 限制参数 `LimitParams`

- 最大速度 / 加速度 / 曲率 / jerk

### 8.4 碰撞参数 `CollisionParams`

- `safe_distance`、`static_speed_threshold`
- `collide_ds`（静态碰撞采样）
- `cost_distance_threshold`（障碍代价距离阈值）
- `leader_speed_tolerance`（前车识别速度容差）

### 8.5 归一化参数 `CostScaleParams`

用于把不同量纲代价约束到近似统一尺度，降低“某一项统治总成本”的风险。

---

## 9. 测试程序说明（test 目录）

1. `trajectory1d_generator_main.cpp`
   - 验证一维候选能否生成

2. `trajectory_evaluator_main.cpp`
   - 验证组合打分与队列排序

3. `lattice_collision_detection_main.cpp`
   - 验证更新、距离查询和静态重叠接口

4. `test_lattice_planner_main.cpp`
   - 构造弯道参考线、静态障碍、循环重规划
   - 可视化参考线、候选横向轨迹和最终轨迹

---

