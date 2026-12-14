# Jazzy 验证基线与历史记录

本文档说明当前分支的**自动化验证入口、未覆盖边界**，并按时间归档历次里程碑的实测记录与机器可读 JSON 产物（位于本目录）。

---

## 当前基线与自动验证入口

当前分支默认面向 **Ubuntu 24.04 x86_64 / ROS 2 Jazzy（Pixi + RoboStack，Python 3.12）**，锁定 `libfranka 0.9.2`、`MuJoCo 4.1.0`、`ros2_control 4.49.0` 与 `ros2_controllers 4.43.0`（完整依赖表见[安装与环境配置指南](../guides/installation.md#51-核心依赖与版本)）。

自动验证脚本会自行启动 mock 硬件或 MuJoCo，使用独立 ROS 域与本机发现范围（不连接真实 Panda）：

| 检查项 | Pixi 命令（推荐） | 说明 |
|---|---|---|
| 离线工具、运动学、记录与文档检查 | `pixi run test` | 无需 ROS 工作区，使用 `offline` 环境 |
| 工具与画圆演示 pytest | `pixi run test-ros` | 运行 `packages/franka_learning_demos/test` 与 `tools/tests` |
| 模型、控制器工厂与规划场景测试 | `pixi run test-colcon` | 覆盖 URDF/SRDF、关节读取、控制工厂与仿真/工作台场景 |
| 触觉夹爪虚拟硬件检查 | `pixi run test-tactile` | 隔离网络命名空间下的 mock 硬件与配置检查 |
| 单双臂 mock / MuJoCo / MoveIt 回归 | `pixi run verify --strict-shutdown` | 可用 `--scenario single` / `moveit_dual` 等单独复测 |
| 画圆、规划与异常场景回归 | `pixi run verify circle` | 覆盖准备运动、碰撞阻断、无效半径与非仿真时间拒绝 |

- 原生工作区可在仓库根目录使用对应的 `./panda verify`、`./panda verify --scenario single` 和 `./panda verify circle`；URDF 测试可在 `./panda shell` 中进入 `.jazzy_ws` 后运行 `colcon test --packages-select franka_description --ctest-args -R urdf_tests && colcon test-result --verbose`。
- 验证报告与完整启动日志默认写入工作区或运行目录下的 `log/jazzy-verification/`。
- 结果 JSON 中 `passed` 表示功能检查结果，`shutdown_clean` 单独记录关闭状态；开启 `--strict-shutdown` 时，子节点关闭异常也会使验证返回失败。
- 无显示器环境下如需检查图形窗口，可在支持软件渲染的环境中执行：

```bash
xvfb-run -a -s '-screen 0 1600x1200x24' env LIBGL_ALWAYS_SOFTWARE=1 \
  ./panda verify --scenario single --gui --output log/jazzy-gui-verification
```

---

## 尚未验证与已知边界

以下范围截至当前记录仍未完成完整实机或自动化覆盖（仿真通过不代表真机实时性能通过）：

- 真实 Panda 的长期连续实时性能、错误恢复（`error_recovery`）、碰撞保护行为与复杂负载切换；下文真机记录仅覆盖只读状态、短时姿态保持与 60 秒笛卡尔阻抗体验。
- 真机与仿真混合的双臂/四臂场景，以及 `packages/garmi_packages` 的运行时功能（Pixi 默认跳过 GARMI 构建）。
- 相机、激光雷达、全部控制模式与全部运动生成器的全量组合验证。
- MoveIt 数据库存储：`db:=true` 仍引用旧 MongoDB 启动项，默认关闭；安装 `warehouse_ros_sqlite` 并不等于数据库功能已迁移。
- 触觉夹爪离线检查（`test-tactile`）仅加载虚拟硬件；真机实时性、USB 权限与 D435i 实机采集需在目标主机单独验证。

---

## 历史验证里程碑

以下为历次阶段性验证快照，表中组件版本反映**当时**实测环境（例如早期快照使用 MuJoCo 3.2.0 与 Docker 容器），仅作溯源参考。

### 独立依赖与统一入口（2026-12-12）

宿主机为 Ubuntu 24.04 x86_64。使用 [setup_deps](../../tools/env/setup_deps) 在本地安装 `libfranka 0.9.2`、`MuJoCo 3.2.0` 与 DQ Robotics，并用 uv 创建 Python 3.12 环境，宿主机可加载三套动态库。

在已有 Jazzy 容器中创建新的临时 colcon 工作区，引用上述本地依赖与 uv 环境（CMake 缓存确认三套库均来自工作区 `deps/`）。本次验证未连接真机：

- 本地启用的 25 个包完成编译（跳过 `packages/garmi_packages`）。
- 在原 Docker 工作区单独运行单臂仿真时出现一次等待关节反馈超时，复测通过。
- 独立工作区运行 `./panda verify`，单臂与双臂的 mock、MuJoCo、MoveIt 共 6 项全部通过，且所有场景 `shutdown_clean` 均为 `true`。结果见 [jazzy-local-deps-results.json](./jazzy-local-deps-results.json)。
- `verify_circle_demo.py --circle-only` 与离线分析通过：580 个采样点，位置跟踪 RMSE 约 `0.487 mm`。

---

### 初轮 Jazzy 迁移与容器回归（2026-11-04）

基于原 `humble` 分支 `44076f1` 在 x86_64 Docker 容器中完成迁移验证。

#### 当时容器环境

| 组件 | 实测版本（2026-11-04） |
|---|---|
| 容器系统 | Ubuntu 24.04.5 LTS |
| ROS | Jazzy |
| GCC | 13.3.0 |
| Eigen | 3.4.0 |
| ros2_control / controller_manager | 4.48.1 |
| MoveIt | 2.12.4 |
| libfranka | 0.9.2，源码编译 |
| MuJoCo | 3.2.0，官方 Linux 包（SHA-256 校验通过） |
| DQ Robotics | `d4fd2838fe26cccaa4b6e45ad9c7e5e628d10213`，源码编译 |

#### 容器仿真与 MoveIt 检查结果

| 检查项 | 结果与范围 |
|---|---|
| 工作区编译 | 28 个 ROS 包全部通过（含真机接口、仿真、多模式控制、运动生成器及 GARMI 包） |
| URDF | 6 个 pytest 用例通过；colcon 汇总计 7 项，0 错误、0 失败 |
| 单臂 mock | 7 个关节反馈、关节广播器激活通过 |
| 双臂 mock | 14 个关节反馈、关节广播器激活通过 |
| 单臂 MuJoCo | 笛卡尔阻抗切换到关节阻抗成功；关节 1 响应指令；夹爪 Move 动作成功 |
| 双臂 MuJoCo | 耦合笛卡尔控制激活成功；切换到两个独立关节阻抗控制后，两臂均响应指令 |
| 单臂 MoveIt | OMPL 规划、时间参数化与轨迹执行通过；16 个轨迹点，关节 1 目标误差约 `0.00043 rad` |
| 双臂 MoveIt | 14 关节联合规划与轨迹执行通过；16 个轨迹点，左臂关节 1 目标误差约 `0.00025 rad` |
| 图形窗口 | Xvfb + Mesa 软件渲染下启动 MuJoCo viewer 和 RViz，并通过单臂运动与夹爪检查 |

原始机器可读结果：[无界面验证](./jazzy-headless-results.json)、[窗口验证](./jazzy-gui-results.json)、[双臂 MoveIt](./jazzy-dual-moveit-results.json)。运动位移是测试观察到达到阈值时的值，不是稳态精度评估。

#### 关闭状态与已知问题

初轮功能检查通过但存在子节点关闭异常；提交前回归的 6 个场景均功能通过且正常关闭：

- 已修复本项目 MuJoCo 控制器资源释放顺序、`RobotSim` 缺失析构函数以及仿真模型数组释放方式，MuJoCo 服务器可正常退出。
- 实测 MoveIt 2.12.4 在关闭时发生 `TrajectoryExecutionManager` / `CallbackGroup` 析构崩溃；本分支在 `move_group` 进程保留 Simple Controller Manager 插件至退出以规避该崩溃（上游相似报告：[MoveIt #1597](https://github.com/moveit/moveit2/issues/1597)、[MoveIt #3721](https://github.com/moveit/moveit2/issues/3721)）。
- 发行版提供的 `joint_state_publisher`、`rosapi_node` 在收到关闭信号时仍偶发 rclpy 异常并以 1 退出，未修改系统 ROS 包掩盖该问题。

#### 提交前回归（2026-11-04）

在独立验证容器中针对提交前代码复测（未连接真机）：

- 全工作区 28 个包构建通过（约 1 分 15 秒）；URDF 测试汇总 7 项全部通过。
- mock 单/双臂、MuJoCo 单/双臂、MoveIt 单/双臂 6 个场景全部通过且 `shutdown_clean` 均为 `true`。
- 干净导出的 MuJoCo 子模块应用补丁后与修改文件逐字节一致，反向补丁检查通过。
- 机器可读结果：[提交前回归](./jazzy-precommit-results.json)。

### 真机只读补充验证（2026-11-04）

设备为未安装夹爪的 Panda；通过 `/admin/api/system-version` 读取系统版本 `4.2.2`，`libfranka 0.9.2` 握手得到 FCI 服务端版本 `5`。宿主机内核为 `6.8.1-1045-realtime`（`/sys/kernel/realtime` 为 1），设备模式为 Idle、当前错误为空、`m_ee` 与 `m_load` 均为 `0 kg`。

在 `multipanda-jazzy` 容器、`ROS_DOMAIN_ID=172` 下实测 `franka_read_only.launch.py`：

- 7 秒订阅窗口收到 209 条 `/joint_states`（约 30.00 Hz），七关节位置/速度/力矩均为有限值，末帧年龄约 `0.00073 s`，`panda_link0` 至 `panda_link8` TF 可解析。
- `/joint_states` 唯一发布者为只读节点，该域无 `controller_manager` 或 `move_group`。
- RViz 在宿主机桌面 `DISPLAY=:0` 启动（OpenGL 4.6），模型显示与 SIGINT 退出均正常。
- 机器可读结果：[真机只读验证](./jazzy-panda-read-only-results.json)。该结果仅确认只读状态链路，不包含运动控制或参数写入。

### 真机 MoveIt 准备与姿态保持（2026-11-04）

在现场确认空间与停止装置后验证单臂无夹爪 MoveIt：

- 修正无夹爪 SRDF 不应包含 `panda_hand_tcp` 链并移除夹爪执行接口；保留现有机器人阻抗/碰撞参数，轨迹控制器默认 `inactive`。
- 基于真实当前状态，OMPL 成功规划第 7 关节 `+0.02 rad` 目标（14 点，约 1.27 s；未执行）。
- 激活 `panda_arm_controller` 进入 `joint_torque` 姿态保持，观察 5 秒，七关节相对激活前最大偏移约 `0.000416 rad`（0.024°）。
- 机器可读结果：[真机 MoveIt 准备验证](./jazzy-panda-moveit-results.json)。仅证明短时姿态保持与规划链路通过。

### 笛卡尔阻抗体验（用户现场验证，2026-11-04）

`cartesian_impedance_demo` 基于 `libfranka 0.9.2` 官方示例改编（平移刚度 150 N/m、旋转刚度 10 Nm/rad，保留现有参数并以初始位姿为平衡点）：

- 编译通过；只读连接返回 Idle、无错误；启动前 Ctrl+C 取消路径通过；无硬件显示预览覆盖 0%/25%/100%/提前结束/异常清理，实时回调仅写入原子计数不打印终端日志。
- 用户现场运行完整到达 `100% | 已用 60/60 秒 | 剩余 0 秒` 并正常结束，无控制异常。
- 机器可读记录：[用户提供的阻抗体验结果](./jazzy-panda-impedance-results.json)。该证据来自现场终端日志，非自动化高频精度测试。
