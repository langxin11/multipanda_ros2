# multipanda_ros2：Ubuntu 24.04 / ROS 2 Jazzy

本分支面向 Franka Panda，提供单臂与双臂的 `ros2_control` 接口、MoveIt 2 配置与 MuJoCo 4.1 仿真。
开发与仿真默认推荐 **Pixi + RoboStack**（零 sudo、独立环境），系统原生 Jazzy 与 Docker 入口同样可用。

## 按任务找文档

| 你想做什么 | 入口文档 |
|---|---|
| 首次安装、原生 APT 镜像、Docker、GPU 加速或排障 | [安装与环境配置指南](docs/guides/installation.md) |
| 跑仿真画圆演示、理解 MoveIt 与轨迹误差 | [学习任务 1：圆轨迹规划与分析](packages/franka_learning_demos/README.md) |
| 实验目录格式、离线重算指标与 maniplot 论文绘图 | [实验记录、分析与绘图](docs/guides/experiments.md) |
| 连接真机 Panda（只读、MoveIt、笛卡尔阻抗） | [真机操作与安全指南](docs/guides/real-robot.md) |
| 真机装配 DM4310 触觉夹爪 + D435i 与模式切换 | [真机触觉夹爪 + D435i 指南](docs/guides/real-tactile-panda.md) |
| 编写自定义控制器 / 多模式运动生成器 | [自定义控制器教程](packages/franka_example_controllers/README.md) · [多模式运动生成器](packages/franka_multi_mode_controller/panda_motion_generators/README.md) |
| 了解包架构、硬件接口、URDF/MuJoCo 模型与 MMC | [架构与模块总览（EN）](docs/main.md) |
| 查看自动验证范围、真机实测与已知边界 | [Jazzy 验证基线与记录](docs/validation/README.md) |

---

## 快速开始（Pixi 推荐）

在 Ubuntu 24.04 x86_64 上安装 Git 与 [Pixi](https://pixi.prefix.dev/latest/installation/)，从未加载其他 ROS 环境的终端进入仓库根目录：

```bash
pixi install --locked
pixi run setup
pixi run demo --headless
```

- `pixi run setup` 自动准备子模块、应用 Jazzy 补丁、构建 `.pixi_ws/` 并运行 `doctor`，无需预装系统 ROS、uv 或 sudo。
- 去掉 `--headless` 可打开 MuJoCo 与 RViz 窗口；源码修改后运行 `pixi run build`。
- 进入交互终端使用 `pixi shell`（自动加载工作区，可直接执行 `ros2` 和 `./panda`）；不要在其中再 `source /opt/ros/jazzy`。
- 需要**系统原生安装、国内 APT 镜像预检、Docker 复现、VirtualGL 硬件加速或旧环境迁移**，见[安装与环境配置指南](docs/guides/installation.md)。

### 常用命令速查

| 任务 | Pixi 入口（推荐） | 已激活环境 / 原生入口 |
|---|---|---|
| 检查环境与安装一致性 | `pixi run doctor` | `./panda doctor` |
| 编译全量或指定包 | `pixi run build [包名]` | `./panda build [包名]` |
| 单臂仿真 / 双臂 MoveIt | `pixi run sim` · `pixi run sim --dual --moveit` | `./panda sim` · `./panda sim --dual --moveit` |
| 画圆演示（含/无界面） | `pixi run demo` · `pixi run demo --headless` | `./panda demo circle [--headless]` |
| 单双臂 mock / MuJoCo / MoveIt 回归 | `pixi run verify --strict-shutdown` | `./panda verify --strict-shutdown` |
| 画圆场景回归 | `pixi run verify circle` | `./panda verify circle` |
| 触觉夹爪虚拟硬件检查 | `pixi run test-tactile` | `./tools/verify/tactile_offline --check` |
| 工具与模型单元测试 | `pixi run test-ros` · `pixi run test-colcon` | `./panda run -m pytest -q packages/franka_learning_demos/test tools/tests` |
| 无 ROS 离线测试 / 数值报告 | `pixi run test` · `pixi run report <实验目录>` | `./panda analyze circle <实验目录> --no-plots` |
| 模式切换与状态控制 | `pixi run panda status` · `pixi run panda ctl --help` | `./panda status` · `./panda ctl --help` |

> `sim` 与 `demo circle` 默认使用 `ROS_DOMAIN_ID=181` 和 `LOCALHOST` 发现范围（每次只运行一个，可用 `PANDA_SIM_DOMAIN_ID` 覆盖）。从另一终端访问仿真会话时需显式指定相同环境变量，例如：
> `ROS_DOMAIN_ID=181 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ./panda ros2 topic list`。

---

## 仿真演示与碰撞场景要点

- **画圆演示**：`pixi run demo` 自动启动单臂 MuJoCo 与 MoveIt，先移动到准备姿态再在 XY 平面画直径 20 cm 的圆，并在 MuJoCo 中绘制世界/法兰坐标系与目标（橙虚线）/实际（青实线）轨迹。直接编辑 [circle_sim.yaml](packages/franka_learning_demos/config/circle_sim.yaml) 即改即生效，无需重编。排查启动日志可加 `--verbose`；完整步骤与实验见[画圆教程](packages/franka_learning_demos/README.md)。
- **碰撞场景与坐标约定**：
  - 单/双臂仿真均在 `Z = 0` 下方放置 4 × 4 × 2 m 地面碰撞盒参与避障（仅跳过各臂 `link0`/`link1` 与地面的碰撞检查，RViz 不额外渲染地面外观）。
  - 单臂 MuJoCo 底座朝向已与 `panda_link0` 对齐；若要兼容旧版单臂 MuJoCo 世界坐标中的物体，需绕世界 Z 轴旋转 180°（`(x, y, z) → (-x, -y, z)`）。
  - 双臂 MoveIt（`pixi run sim --dual --moveit`）需待终端出现 `MuJoCo collision objects synchronized` 后再规划，同步节点每 0.1 s 同步默认方块与球体位姿（不依赖 OctoMap，不保证执行中实时避让动态物体），可用 `pixi run verify --scenario moveit_dual --strict-shutdown` 复测。

---

## 仓库目录约定

| 路径 | 用途 |
|---|---|
| [packages/](packages/) | 本仓库维护的 ROS 2 包（`franka_bringup`、`franka_hardware`、`franka_moveit_config`、`franka_learning_demos` 等） |
| [tools/](tools/) | 环境准备（`env/`）、单臂模式控制与切换记录（`ctl/`）、自动验证（`verify/`）与测试（`tests/`） |
| [docs/](docs/) | 操作指南（`guides/`）、架构文档（`main.md`、`chapters/`）与验证记录（`validation/`） |
| `mujoco_ros_pkgs/`、`adaptive_tactile_gripper_description/` | 固定版本的独立 Git 子模块 |
| `experiments/`、`log/` | 本地实验数据、图表与运行日志（不纳入 Git，说明见[实验记录指南](docs/guides/experiments.md)） |
