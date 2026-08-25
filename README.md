# AdaptiveTeachClean-Hybrid

中文名称：**自适应示教清扫混合算法**

这是为 OOMWOO 扫地机器人编写的纯算法实现和公平对比项目。最终选择是：

- 有效的用户示教边界：使用 `AdaptiveTeachPlanner` 管理边界、实际可达面积、
  传感器障碍证据和动态障碍复查；
- 路线生成：继续使用原有 Boustrophedon cell decomposition（BCD）核心；
- 没有边界或边界不合格：`HybridCoveragePlanner` 自动回退原全图算法；
- 不把临时受阻区域从清扫面积分母中删除，障碍消失后必须重新检查。
- 全程结束后支持人工复检加深图层：用户在地图上反复涂抹仍脏区域，颜色越深，
  自动复扫遍数越多、速度越慢、预计清理时间越长。

## 为什么没有直接替换原算法

公平的纯路线 A/B 必须让两个算法清扫完全相同的目标区域。测试结果如下：

| 场景 | 基线覆盖率 | 新算法覆盖率 | 越界 | 路径差异 |
|---|---:|---:|---:|---:|
| 开放矩形 | 100% | 100% | 0 | 0 m |
| 凹形 L 区域 | 100% | 100% | 0 | 0 m |
| 多家具分区 | 100% | 100% | 0 | 0 m |
| 窄门双区 | 100% | 100% | 0 | 0 m |

两者平均路线得分均为 `88.343`，新算法相对提升 `0%`，没有达到预先规定的
10% 替换门槛。因此 BCD 仍然是路线核心。新算法的价值在于增加原算法没有的
“用户区域语义、边界安全、实际面积审计、障碍证据与动态复查”。

完整数据见 [results/COMPARISON_REPORT.md](results/COMPARISON_REPORT.md) 和
`results/comparison.json`。`results/routes/` 内有每个场景的 SVG 路线对比图。

## 算法

```text
输入：占据地图、机器人位置、可选示教边界、传感器障碍证据、已清扫掩码

如果示教边界存在：
  1. 检查顶点数量、范围、自交、面积和足迹收缩后的有效面积
  2. center_zone = polygon(boundary) 向内收缩(robot_radius + margin)
  3. static_target = 从起点出发的四连通区域(
         center_zone - inflate(地图障碍 + 已确认静态障碍, robot_radius))
  4. current_navigation = static_target - inflate(当前动态障碍, robot_radius)
  5. pending = static_target - covered_before
  6. 用 BCD 对 pending ∩ current_navigation 规划覆盖路线
  7. 动态障碍不能改变 static_target 分母；超时消失后重规划 pending
否则：
  使用原全图可达区域 BCD 算法
```

### 障碍证据

默认策略位于 `teach.py`：

- LiDAR 单次权重 `1.5`，两次一致观测后成为静态障碍；
- ToF 单次权重 `2.0`，需要与其他证据组合；
- 保险杠权重 `4.0`，一次接触立即确认低矮/透明障碍；
- 悬崖权重 `1000`，立即成为硬禁区；
- 人或宠物使用 `dynamic`，默认保留 8 秒，到期后重新尝试；
- 动态障碍只影响当前路线，不允许永久缩小目标面积。

这些是仿真起始值，上硬件前必须按传感器误报率、机器人刹停距离和 MCU 安全
时限重新标定。

## 人工复检加深图层

`InspectionDemandMap` 将用户在 App 地图上的一次拖动转换成一块需求区域。同一
手势内部的重叠只累计一次，用户再次拖动才会增加深度，防止触屏采样频率改变
清理强度。

- 深度 1：增加 1 次复扫；
- 深度 2：增加第 2 次复扫，并降低速度；
- 深度 3–4：继续增加复扫层级和清理时间；
- 默认最大深度为 4，默认复扫任务最长 30 分钟；
- 边界外、障碍内和不可导航区域的涂抹会被拒绝并计入回执；
- 每个复扫层级都重新生成安全路线，而不是让机器人盲目重复原轨迹。

本次测试中，同一路径单次涂抹生成 1 次复扫、预计 20.0 秒；三次重叠涂抹生成
3 次复扫、预计 72.7 秒，并且全部路线保持在安全区域。真实时间取决于地图
分辨率、配置速度和硬件清洁机构。

优先在 App 地图上拖动机器人图标或画笔。若以后支持真实手推记录，必须由 MCU
进入允许回驱的安全自由轮模式，清扫执行器关闭、禁止抬起，且手推路径不能
计入已清扫覆盖率。

## 目录

```text
src/oomwoo_adaptive_clean/
  baseline.py      原全图 BCD 基线
  coverage.py      两种模式共用的 BCD 与可行转场
  grid.py          圆形膨胀、连通域、最短路和多边形栅格化
  inspection.py    人工复检涂抹、加深层级、限时多遍复扫
  teach.py         示教边界、传感器证据、剩余区域重规划
  selector.py      新模式与原算法自动选择
  benchmark.py     公平 A/B、动态复查、JSON/Markdown/SVG 报告
tests/             17 项自动测试
docs/              ROS 2 和硬件接入说明
results/           本次实测结果与路线图
```

## 运行

需要 Python 3.10+ 和 NumPy。

```bash
python -m pip install -e .
python -m pytest
oomwoo-compare
```

不安装包也可以运行：

PowerShell：

```powershell
$env:PYTHONPATH = "src"
python -m pytest
python -m oomwoo_adaptive_clean.benchmark
```

Linux：

```bash
PYTHONPATH=src python -m pytest
PYTHONPATH=src python -m oomwoo_adaptive_clean.benchmark
```

成功时会重新生成 `results/comparison.json`、Markdown 报告和 SVG 路线图。

## 安全门槛

以下任一项失败，不允许启动自动清扫：

- 边界未闭合、自交、超出地图或收缩后为空；
- 示教定位质量超限或机器人曾被抬起；
- 最小通道小于机器人直径加双侧安全余量；
- TF、LiDAR、ToF、保险杠或悬崖数据过期；
- 机器人足迹可能跨越用户边界或悬崖禁区；
- 临时受阻区域被错误当作已清扫或从分母中静默删除。

硬停止仍必须由 MCU 执行；Linux/ROS 2 算法不能替代保险杠、悬崖、轮跌落、
电机过流和 CPU 心跳丢失保护。

## 证据边界

本项目已经通过 17 项纯算法测试和 4 个确定性场景，但尚未在 ROS 2、Gazebo
或真实机器人上验证。实机替换决策必须进一步测量 T90/T95、Wh90、碰撞次数、
停止延迟、边界误差、传感器掉线和至少 10 个随机种子，不能把当前结果描述为
硬件认证。

## 隐私

公开问题和测试数据不得包含真实住宅地图、相机/音频、家庭成员、地址、Wi-Fi
凭据、令牌、设备序列号、MAC 地址、ROS bag 或 MCU 串口日志。优先使用合成
地图复现问题。详细要求见 [PRIVACY.md](PRIVACY.md)。

## 许可证与上游归属

本项目采用 [Apache License 2.0](LICENSE)。覆盖规划思想和部分结构来自
[makerspet/oomwoo](https://github.com/makerspet/oomwoo) 与
[makerspet/oomwoo-ros2-tools](https://github.com/makerspet/oomwoo-ros2-tools)，
具体归属和本项目修改内容见 [NOTICE](NOTICE)。
