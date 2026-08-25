# ROS 2 与硬件接入设计

## 状态机

```text
IDLE
  -> TEACHING
  -> VALIDATING
  -> READY
  -> CLEANING
       -> RECOVERING -> CLEANING
       -> REPLANNING -> CLEANING
       -> PAUSED
  -> COMPLETE | INCOMPLETE | ERROR
  -> INSPECTION -> RECLEANING -> COMPLETE | INCOMPLETE
```

`TEACHING` 时主刷、边刷、吸尘风机和拖布必须关闭，示教移动不能累计覆盖率。
用户应低速遥控机器人，或由 MCU 进入确认安全的自由轮模式；不要硬拖不可回驱
的减速箱，也不能抬起机器人绘制边界。

## 建议节点

- `teach_boundary_node`
  - 输入：`/tf`、`/odom`、定位协方差、轮跌落状态和开始/结束/取消命令；
  - 输出：示教轨迹、校验后的物理边界、多边形质量报告；
  - 拒绝闭环误差过大、自交、定位丢失和最小通道过窄的边界。
- `obstacle_evidence_node`
  - 融合 `/scan`、ToF、标准化保险杠、悬崖、轮跌落、电机电流和动态目标；
  - 输出静态证据栅格、临时障碍栅格和证据原因；
  - 记录每个永久排除区域的证据链，便于用户审计。
- `adaptive_coverage_node`
  - 包装现有 `oomwoo_coverage` BCD；
  - 输入边界、障碍证据、覆盖估计和机器人位姿；
  - 输出 Path、当前目标面积、已清扫面积、未决面积和完成原因。
- `inspection_reclean_node`
  - 接收 App 地图上的涂抹轨迹与深度，不直接接收任意 `/cmd_vel`；
  - 将重复涂抹量化为复扫层级、限速和预计时间；
  - 所有涂抹必须裁剪到当前安全可导航区域，并返回接受/拒绝栅格数；
  - 达到最大深度或最长任务时间后停止累计并请求用户确认下一任务。

## 建议接口

| 接口 | 类型 | 用途 |
|---|---|---|
| `/oomwoo/teach/path` | `nav_msgs/Path` | 原始示教中心轨迹 |
| `/oomwoo/teach/zone` | `geometry_msgs/PolygonStamped` | 校验后的物理边界 |
| `/oomwoo/cleaning/target_grid` | `nav_msgs/OccupancyGrid` | 固定清扫面积分母 |
| `/oomwoo/cleaning/covered_grid` | `nav_msgs/OccupancyGrid` | 实机估计的已清扫区域 |
| `/oomwoo/obstacles/static_evidence` | `nav_msgs/OccupancyGrid` | 已确认静态障碍 |
| `/oomwoo/obstacles/dynamic` | `nav_msgs/OccupancyGrid` | 带超时的临时障碍 |
| `/oomwoo/cleaning/status` | `diagnostic_msgs/DiagnosticArray` | 面积、原因码和完成状态 |
| `/oomwoo/inspection/stroke` | 自定义 action/service | App 涂抹点、画笔半径和深度 |
| `/oomwoo/inspection/demand_grid` | `nav_msgs/OccupancyGrid` | 0–4 级人工复扫需求 |
| `/oomwoo/inspection/reclean_plan` | `nav_msgs/Path` | 分层限速复扫路线 |

地图和边界必须同时校验 `width/height/resolution/origin/yaw/frame_id`，不能只比较
数组形状。

## 必须修正现有覆盖评分

现有仿真 `coverage_meter` 在任务非 active 时仍可能盖章路径。接入示教模式前，
评分必须满足：

```text
stamp_coverage = cleaning_active AND brush_on AND vacuum_or_mop_on
```

或者在自动清扫开始时清空示教阶段的 covered grid。否则用户拖动边界会被错误
计算为已经清扫，新算法成绩会虚高。

规划器使用的覆盖估计和独立评分真值必须分开。仿真 ground truth 只能供评分器，
不能同时给规划器当作实机覆盖估计。

## 实机递进测试

1. 电机断开或轮子悬空，验证话题、TF 和硬停止链路。
2. 低速遥控示教开放矩形，验证闭环误差和边界方向。
3. 主刷关闭运行规划路线，验证机器人足迹零越界。
4. 加入家具、透明障碍和低矮物体，验证 LiDAR/ToF/保险杠证据。
5. 用人员临时挡路 30 秒，确认目标面积不缩小、障碍离开后复查。
6. 再开启清扫执行器，测 T90/T95、Wh90、重访率和碰撞/停止延迟。
7. 全程结束后在 App 标记一处脏区，分别涂抹 1/2/3/4 次，确认复扫遍数和时间
   单调增加、路线零越界、达到时间上限时报告 incomplete 而不是继续运行。

## 最终替换规则

- 两种模式使用相同隐藏真值、地图、起点、噪声和动态障碍时间线；
- 每个场景至少 10 个随机种子、3 个起始位姿；
- 新模式最终覆盖率 95% 置信区间相对基线非劣，界限为 -2 个百分点；
- 成功率不降低，且 T90 或 Wh90 至少改善 10%，配对置信区间不跨 0；
- 任一安全门失败时保留原算法，新模式只允许继续实验。
