# 学习任务 1：Panda 圆轨迹规划与分析

本例演示如何在关节空间移动到起点，按实测姿态规划和执行圆轨迹，再分析跟踪误差。
项目使用 ROS 2 Jazzy，提供单臂 MuJoCo 启动和连接既有真机 MoveIt 会话的入口。
数据目录和离线分析方法见[实验记录说明](../../docs/guides/experiments.md)。

## 仿真运行

按[安装与环境配置指南](../../docs/guides/installation.md)完成 `pixi run setup`（或原生 `./panda setup`）后，在仓库根目录运行以下任一命令（`pixi shell` 中可直接使用 `./panda`，或改用 `pixi run demo`）：

```bash
./panda demo circle             # 打开 MuJoCo 和 RViz，画完后按 Ctrl+C 退出
./panda demo circle --gpu       # 要求 MuJoCo 窗口使用 GPU，启动前检查渲染器
./panda demo circle --headless  # 无界面运行，完成后自动退出
```

仿真先规划关节空间准备运动，并从预计到位姿态预检查整圈。两段规划都通过才开始移动。
默认第 2、4 轴各转动约 15°，法兰朝下。关节反馈稳定且各轴到位后，程序从实际法兰位置
重新规划，在基座 XY 平面画直径 20 cm 的圆。已经在容差内时会跳过准备动作，仍会复核到位误差。

画圆窗口使用项目内的 `panda_rviz` 加载同一份 [RViz 配置](rviz/circle.rviz)。
关闭最后一个窗口时会同步停止渲染定时器，避免 Qt 在退出时继续绘制。系统 RViz 保持原样。

### MuJoCo 坐标系与轨迹

编辑 [circle_sim.yaml](config/circle_sim.yaml) 顶层的 `visualization`，保存并重新运行
`./panda demo circle`。总开关 `enabled: false` 或 `--headless` 会跳过可视化插件。
旧配置缺少这一节时也会跳过。各项可独立设置 `enabled`，不影响 RViz、运动规划或记录。

| 配置项 | 默认 | 显示内容 |
|---|---|---|
| `world` | 开 | MuJoCo 世界原点，轴长 0.45 m |
| `flange` | 开 | 实时法兰 `panda_link8`，轴长 0.15 m |
| `tcp` | 关 | 相对法兰的工具坐标系，轴长 0.08 m |
| `target` | 开 | 橙色虚线，先显示预检查圆，到位后按实测起点更新 |
| `actual` | 开 | 青色实线，由画圆期间的关节反馈计算法兰位置，不含准备运动 |

X、Y、Z 轴分别为红、绿、蓝色。`axis_length` 与轨迹线宽 `width` 使用米，
`color` 为 0–1 的 RGBA 数组。基座和夹爪可能遮住部分箭头，可旋转视角或调长坐标轴。
要查看工具坐标系，将 `tcp.enabled` 设为 `true`，按标定结果填写 `xyz`（米）
和固定轴 `rpy`（弧度）。默认偏移 10 cm 仅为示例，轨迹和控制点仍为法兰。

两条轨迹复用 `/panda_circle_demo/paths/target` 与 `/panda_circle_demo/paths/actual`，
目标在规划时更新，画圆期间实际和参考轨迹按仿真时间以 30 Hz 发布新数据，结束时保留最后一帧。
MuJoCo 每条轨迹最多绘制 160 段。重合时可以从橙色虚线的空隙看到青色轨迹。
数值分析使用完整 CSV。要单独观察跟踪结果，可关闭 `target.enabled`。

已安装旧版 Jazzy 工作区的用户，首次更新后在仓库根目录执行一次
`./tools/env/prepare_jazzy && ./panda build franka_learning_demos`，以应用渲染补丁并构建插件。
全新安装时 `./panda setup` 已包含这两步。

### 修改仿真参数

直接编辑 [config/circle_sim.yaml](config/circle_sim.yaml)，保存后重新运行 `./panda demo circle` 即可。
这个命令每次都读取源码目录里的 YAML，无须重新编译。

| 参数 | 默认值 | 作用 |
|---|---|---|
| `ready_joint_positions` | 0、−30、0、−120、0、90、45° | 按第 1 至 7 轴排列，写入 YAML 时使用弧度 |
| `ready_joint_tolerance` | 0.01 rad | 任一关节到位误差超限就停止画圆 |
| `ready_velocity_scale`、`ready_acceleration_scale` | 0.15 | 准备运动的速度和加速度缩放 |
| `radius` | 0.10 m | 半径可设为 0.005–0.15 m，向负 X 最远移动两倍半径 |
| `waypoints`、`eef_step` | 120、0.003 m | 圆周分段数和笛卡尔插值最大步长 |
| `velocity_scale`、`acceleration_scale` | 0.1 | 画圆的速度和加速度缩放 |

要只规划两段轨迹并检查可行性，可在仓库根目录运行以下命令。仿真会启动，机械臂保持原位。

```bash
./panda ros2 launch franka_learning_demos circle.launch.py plan_only:=true \
  config_file:="$PWD/packages/franka_learning_demos/config/circle_sim.yaml"
```

直接使用 `ros2 launch` 时，省略 `config_file` 会读取安装目录的 YAML。显式传入的
`radius`、`waypoints`、`velocity_scale` 和 `acceleration_scale` 会覆盖该次运行的 YAML 值。

默认使用独立的 `ROS_DOMAIN_ID=181` 和 `LOCALHOST` 发现范围。
同一 ROS 域中不要再启动另一套 bringup 或 MoveIt。可以从另一个终端查看本次会话。

```bash
ROS_DOMAIN_ID=181 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ./panda ros2 topic list
```

每次运行的结果保存在源码仓库的 `experiments/circle/sim/日期-时间-微秒/`，
终端会打印绝对路径。容器默认写入源码挂载目录，宿主机可直接查看。
可通过 `output_dir:=绝对路径` 指定一个尚不存在的实验目录，已有目录不会被覆盖。
完整目录约定与离线分析方法见[实验记录说明](../../docs/guides/experiments.md)。

## 真机画圆

真机入口面向单臂 Panda，沿用[真机 MoveIt 会话](../../docs/guides/real-robot.md#2-真机-moveit-控制入口推荐)（也支持已加载夹爪/工具的真机 MoveIt 会话，如 `tactile_panda_moveit.launch.py`）。
请确保 MoveIt 模型及 Franka Desk 末端负载配置与现场实物一致；圆轨迹与记录仍以法兰 `panda_link8` 为观察点，MoveIt 会按当前完整模型做碰撞检查。它通过 FCI 会话已有的 ROS 接口工作。

在仓库根目录的 `pixi shell`、`./panda shell` 或 Docker 容器终端中构建并运行；若真机 MoveIt 已在另一终端启动，使用相同的 ROS 域和发现范围（以下以域 `172` 为例）。
实验参数集中在 [config/circle_real.yaml](config/circle_real.yaml)，每项包含中文注释、单位和范围。

```bash
./panda build franka_learning_demos
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run franka_learning_demos circle_real --ros-args \
  --params-file packages/franka_learning_demos/config/circle_real.yaml
```

默认只规划，允许 `panda_arm_controller` 保持 inactive。程序读取真实关节角，规划到 YAML 中的
`ready_joint_positions`，再从预计到位姿态预检查完整圆轨迹，在 RViz 连续显示这两段运动。
默认准备关节角为 `[0, -π/4, 0, -3π/4, 0, π/2, π/4]` rad，沿用仓库的 Panda 初始配置。
请结合工作台净空调整，并检查整条准备路径。当前关节角已经在准备目标的到位容差内时会跳过准备运动。
默认准备姿态到位容差为 0.02 rad（约 1.15°），圆轨迹使用实际到位关节角重新规划。
每段执行前还会按 `start_joint_tolerance`（默认 0.003 rad）检查相对规划起点的漂移。
圆半径为 100 mm（0.10 m，直径 20 cm），两段运动的速度和加速度缩放均为 0.03，可在 YAML 中分别调整。

检查源码仓库下 `experiments/circle/real/日期-时间-微秒/data/summary.json` 中的 `status: planned_only` 和 `fraction: 1.0`。
直接运行 `circle_real` 会加载安装目录中的默认 YAML。使用上述源码路径可立即使用文件修改，
重新构建会更新安装目录中的副本。

现场核对模型、实际负载和机械臂各连杆的运动范围，清空工作区并确保物理停止装置可用。
确认后手动激活控制器，再在交互终端运行以下命令。两段规划预检查通过后，输入 `PREPARE` 执行准备运动。
程序等待机械臂稳定，重新读取实际关节角并检查到位误差，然后从实际到位姿态重新规划圆。
审核本次圆轨迹后输入 `EXECUTE` 执行一圈。已在准备姿态容差内时直接进入画圆确认。
准备规划失败、圆预检查失败或到位超差都会终止本次流程。

```bash
ros2 control set_controller_state panda_arm_controller active
ros2 run franka_learning_demos circle_real --ros-args \
  --params-file packages/franka_learning_demos/config/circle_real.yaml -p plan_only:=false
```

执行期间仅保留一个运动命令来源。Ctrl+C 请求取消，现场仍应使用物理停止装置处理紧急情况。
结束后手动停用控制器。

```bash
ros2 control set_controller_state panda_arm_controller inactive
```

真机结果沿用下面的文件格式，`tracking.csv` 记录画圆阶段的数据，时间单位为秒。
额外的 `ready_planned.csv` 保存准备运动规划，关节列顺序见摘要的 `ready.planned_joint_names`。
`summary.json` 的 `ready` 保存准备起点、目标、实际到位关节角、执行结果、各关节到位误差及最大误差关节，
`stage` 指示最后运行到的阶段。`circle_start_source` 区分预计到位姿态与实际到位姿态。
确认基线有 `status: completed` 后，可通过 `-p radius:=0.01` 或 `-p velocity_scale:=0.02`
每次改变一个变量并重新规划、审核。真机允许的半径为 5–150 mm，速度和加速度缩放为 0.01–0.05。
位置误差是控制器参考和真机关节反馈经 URDF 正运动学得到的差值。

半径 15 cm 的展示圆直径为 30 cm，从起点向负 X 方向最多移动 30 cm。
先预览准备运动和完整圆轨迹，核对各连杆的现场净空。
运行完成后可在对应实验目录的 `report.md` 查看结果；实验数据与图表仅保存在本地，不随 Git 分发。

```bash
ros2 run franka_learning_demos circle_real --ros-args \
  --params-file packages/franka_learning_demos/config/circle_real.yaml \
  -p radius:=0.15 -p plan_only:=true
```

现场确认并激活轨迹控制器后，用同一参数文件和半径运行，将 `plan_only` 改为 `false`。
按提示审核轨迹并确认 `PREPARE` 和 `EXECUTE`。

## 展示什么

RViz 默认配置展示三个轨迹：白色为请求的圆，青色为控制器参考，橙色为实际反馈。
轨迹接近时可以在左侧 Displays 中关闭其中一条，观察另一条。

本例以 `panda_link0` 为基坐标系，以 `panda_link8` 为观察点。
它是机械臂法兰参考，不是夹爪尖端；当前 MuJoCo 场景仍包含夹爪。
整个圆位于基坐标系的 XY 平面，向负 X 方向展开。
仿真和真机都使用准备姿态到位后的实际法兰位置作为圆的起点。
圆心为 `(x_start - radius, y_start, z_start)`。

数据链路：

```text
当前关节反馈 → MoveIt FK → 圆形路点 → /compute_cartesian_path
                                               ↓
                                完整路径、时间与状态有效性检查
                                               ↓
                                    /execute_trajectory
                                               ↓
                          /panda_arm_controller/controller_state
                              同一消息中的 reference / feedback
                                               ↓
                                URDF FK → RViz、data/CSV → 离线分析与论文图
```

MoveIt 2.12.4 的笛卡尔路径服务执行时间参数化。本例还检查返回时间严格递增、
关节数据有效、相邻关节变化不超过 0.2 rad，并检查返回轨迹点的状态有效性。
只有 `fraction` 为完整路径才执行；碰撞检查针对 MoveIt 中建模的环境，
这里不是相机感知、动态避障或连续碰撞检测演示。

每次运行前，本地 URDF 正运动学都会在三个关节配置上与 `/compute_fk` 对照。
这三个查询不驱动机器人。执行时使用控制器同一条状态消息中的目标与反馈计算
位置误差，避免把计划开始的墙钟时间误当成控制器实际开始时间。程序等待控制器、
`/joint_states` 和 MoveIt 状态同步，并在新轨迹时间归零后开始采样，排除先前的姿态保持。
约每 0.01 仿真秒保留一条同步样本；采样覆盖不足 90% 或间断超过 0.25 秒会标记失败。

## 结果文件与判读

| 文件 | 内容 |
|---|---|
| `data/target.csv` | 请求的几何圆，单位米 |
| `data/planned.csv` | 规划时间、末端位置、关节位置/速度/加速度 |
| `data/ready_planned.csv` | 准备运动的规划轨迹，独立于画圆跟踪采样 |
| `data/tracking.csv` | 同时刻的参考与实际末端位置、误差及七关节原始位置 |
| `data/summary.json` | 原始参数、状态、准备运动、采样覆盖及误差指标 |
| `analysis/metrics.json` | 离线重新计算的指标和实验状态 |
| `analysis/provenance.json` | 原始输入与分析代码校验和、软件版本 |
| `figures/trajectory.{png,pdf}` | XY 轨迹与法兰高度偏差，maniplot 论文样式 |
| `figures/errors.{png,pdf}` | XYZ 误差分量、跟踪误差和到圆的距离 |
| `report.md` | 自动分析报告 |
| `notes.md` | 可选人工实验说明 |

`summary.json` 中 `completed` 表示执行成功且获得足够的轨迹数据；
`planned_only` 表示只规划，`failed` 或 `cancelled` 不能作为完成证据。
失败时仍尽量保存已有数据和原因。`ros2 launch` 正常退出并不等于实验成功，
应检查这个结果文件。

位置 RMSE 比较 **FK(reference)** 与 **FK(feedback)**，包含执行中的相位滞后；
`circle_distance_rmse_m` 则表示实际点到请求圆的几何距离，不包含沿圆周的相位差。
这两项指标都基于关节反馈和机器人模型，外部测得的绝对定位精度需要独立测量。

记录结束自动保存数据、指标和数值报告；论文绘图在离线阶段进行。
在宿主机仓库根目录统一分析并生成图表：

```bash
./panda analyze circle experiments/circle/real/你的结果目录
```

只计算指标可添加 `--no-plots`（或使用 `pixi run report <实验目录>`）。输入也可以是旧版平铺日志或新版 `data/` 目录。
分析不会改写原始数据。依赖安装、目录规范和 Git 管理方式见[实验记录说明](../../docs/guides/experiments.md)。

## 你接下来亲自做的三个实验

1. **跑通基准。** 保持默认参数，找到 `fraction`、执行状态、样本数及位置 RMSE。
   截图 RViz，并解释白色、青色、橙色各代表什么。
2. **改变几何。** 在仿真 YAML 中把半径从 0.10 m 改为 0.02 m，再运行一次。执行前预测：圆心怎么变、
   法兰的 Z 坐标是否变化、夹爪朝向是否变化。用 CSV 验证预测。
3. **改变速度。** 保持半径相同，把 `velocity_scale` 从 0.1 改为 0.05，
   保持 `acceleration_scale` 不变。比较时长、RMSE 和最大误差；不要预设减速后误差必然减半。

每次结束上一场仿真后再启动下一场。保存一张实验对比表，列出参数、时长、
RMSE、最大误差和你对差异的解释，即可作为第一次学习成果汇报。

读代码的顺序：

- [circle_demo.py](franka_learning_demos/circle_demo.py) 的 `plan()`：坐标、路点、规划完整性。
- 同文件的 `execute()` / `on_state()`：action 执行与同步记录。
- [kinematics.py](franka_learning_demos/kinematics.py)：从 URDF 构造坐标变换链。
- [records.py](franka_learning_demos/records.py)：统一数据格式与几何/跟踪误差计算。
- [report.py](franka_learning_demos/report.py) / [plotting.py](franka_learning_demos/plotting.py)：离线分析报告与 maniplot 绘图。

接下来的扩展是“8”字路径、柔顺参数对比、示教点复现，先完成这三个基准实验。

## 开发检查

```bash
./panda run -m pytest -q packages/franka_learning_demos/test tools/tests
./panda verify circle
```

仿真集成检查覆盖关节准备运动、从实际到位姿态画圆、只规划、碰撞阻断拒绝执行、无效半径和非仿真时间拒绝。
单元检查还覆盖仿真和真机流程中的圆预检查失败、准备执行失败、到位超差、实际到位后重新规划及已到位跳过准备。
虚拟显示器下验证窗口并保存截图：

```bash
xvfb-run -a -s '-screen 0 1600x1000x24' env LIBGL_ALWAYS_SOFTWARE=1 \
  ./panda verify circle --gui --screenshot --circle-only
```

参考：[MoveIt 接口教程](https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html)、
[Jazzy JointTrajectoryController](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)。
接口字段以本项目 Jazzy 容器实际安装版本为准。
