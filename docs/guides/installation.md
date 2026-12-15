# 安装与环境配置（Pixi）

本仓库以 **Pixi + RoboStack** 为主要开发、仿真与部署方式，无需预装系统 ROS 2、uv、Docker 或 sudo 权限。
全仓库其他指南与教程默认以仓库根目录的 `pixi run <任务>` 或 `pixi shell` 为前提。

> 仅当无法使用 Pixi 时，再参考独立备选说明：[备选环境：系统原生 Jazzy 与 Docker](fallback-environments.md)。

---

## 1. 首次安装与构建

在 Ubuntu 24.04 x86_64 上准备 Git 和 [Pixi](https://pixi.prefix.dev/latest/installation/)，从未加载其他 ROS 工作区的干净终端进入仓库根目录（验证使用 Pixi 0.86.0，首次安装需要联网）：

```bash
pixi install --locked
pixi run setup
pixi run demo --headless
```

- `pixi run setup` 自动初始化子模块、应用 Jazzy 补丁、校验并准备本地库、编译 `.pixi_ws/` 工作区并执行 `doctor`。
- 去掉 `--headless` 可打开 MuJoCo 与 RViz 图形界面；后续修改源码只需运行 `pixi run build`（或编译指定包 `pixi run build franka_hardware`）。
- 默认同时构建 2 个包、每包最多 4 个编译任务；内存紧张时可限制并发：

```bash
PANDA_BUILD_WORKERS=1 CMAKE_BUILD_PARALLEL_LEVEL=2 pixi run build
```

---

## 2. 环境结构、依赖与日常终端

### 2.1 `default` 与 `offline` 双环境

- **`default` 环境**（由 [pixi.lock](../../pixi.lock) 锁定）：包含 RoboStack Jazzy、Python 3.12、MoveIt、libfranka 0.9.2、RealSense 驱动、RViz / `rqt_controller_manager` 与编译工具。为兼容 Python 3.12，固定使用 `ros2_control 4.49.0` 与 `ros2_controllers 4.43.0`，仿真与真机接口共用该环境。
- **本地第三方 C++ 依赖**：MuJoCo 4.1.0 官方二进制与 DQ Robotics 固定源码由 [setup_deps](../../tools/env/setup_deps) 校验 SHA-256，后者使用 Pixi 编译器和 Eigen 构建。所有依赖和 colcon 构建产物集中在 `.pixi_ws/`。默认跳过 `packages/garmi_packages`，不改动其源码。
- **`offline` 环境**：独立的轻量 Python 3.12 环境，不加载 ROS 激活脚本。运行 `pixi run test`、`pixi run report <画圆实验目录>`、`pixi run docs`、`pixi run docs-build` 时会自动选用该环境，启动极快。绘图使用 `pixi run analyze circle <实验目录>`，另需 [maniplot 与字体](experiments.md#画圆实验)。

### 2.2 `pixi shell` 与环境隔离

- 执行 `pixi shell` 会自动加载已编译的 `.pixi_ws/install` 覆盖层，在其中可直接执行 `ros2 ...`、`colcon ...` 等命令；单次执行也可直接用 `pixi run ros2 ...`。
- **切勿在 `pixi shell` 中再 `source /opt/ros/jazzy/setup.bash` 或 `.jazzy_ws/install`**，以免混入系统 ROS 路径导致 Python/C++ ABI 冲突。
- 单臂仿真会启动 rosbridge，请避免同时运行多个实例占用 `9090` 端口。
- `pixi run test-tactile` 使用 Linux 的 `unshare` 与 `ip` 创建仅含回环接口的网络命名空间，需要系统允许非特权用户命名空间；该命令只加载虚拟硬件，真机实时性、GPU 驱动、USB 权限和相机采集需在目标机另行验证。

### 2.3 从旧版 Python 3.14 迁移到 3.12

如果工作区此前在 Python 3.14 的旧 Pixi 环境中构建过：

1. 正常结束旧环境的 ROS 会话，退出旧的 `pixi shell`。
2. 将 `.pixi_ws/build` 和 `.pixi_ws/install` 移到备份目录。
3. 在新终端运行 `pixi install --locked` 与 `pixi run setup`，以 Python 3.12 重新生成 ROS 消息绑定。

---

## 3. MuJoCo 硬件加速（`--gpu`）

在图形终端执行 `pixi run demo --gpu` 或 `pixi run sim --gpu`。启动日志会打印渲染器；未检测到硬件渲染时会在启动仿真前退出。

- 本地桌面优先使用原生 GLX；远程桌面若仅提供 `llvmpipe`，启动器会尝试通过 [VirtualGL 的 EGL 后端](https://www.virtualgl.org/About/Background)直接使用 GPU。仅 MuJoCo 进程走 VirtualGL，RViz 仍使用桌面默认渲染。
- 首次指定 `--gpu` 且缺少 `glxinfo` 或 VirtualGL 时，启动器会下载并校验 [VirtualGL 3.1.5](https://github.com/VirtualGL/virtualgl/releases/tag/3.1.5) 的 amd64 包并解压到 `.pixi_ws/deps/virtualgl`，无需系统安装。此后普通的 `pixi run demo` 和 `pixi run sim` 也会自动尝试硬件加速，失败时退回桌面默认渲染。
- `--headless` 跳过检测；`--gpu` 仅支持图形模式。
- 远程桌面若缺少 GPU 设备访问权限，先用 `ls -l /dev/dri/by-path` 和 `getfacl /dev/dri/renderD128` 核对设备与 ACL；确认设备为 `renderD128` 后，管理员可在该用户终端临时授权：

```bash
sudo setfacl -m "u:$(id -un):rw" /dev/dri/renderD128
# 撤销本次新增的 ACL 条目：
sudo setfacl -x "u:$(id -un)" /dev/dri/renderD128
```

设备重建或重启后可能需要重新授权；启动器不会修改系统权限。

---

## 4. 核心依赖版本、子模块补丁与 Jazzy 差异

### 4.1 核心依赖与版本

| 组件 | 当前 Pixi 基线 |
|---|---|
| 系统 | Ubuntu 24.04 x86_64 |
| ROS | RoboStack ROS 2 Jazzy |
| Python | 3.12 |
| ros2_control / ros2_controllers | 4.49.0 / 4.43.0 |
| libfranka | 0.9.2（面向匹配该版本 FCI 的 Panda） |
| MuJoCo | 4.1.0 |
| DQ Robotics | 固定源码提交，见 [Dockerfile](../../tools/env/Dockerfile) |

### 4.2 MuJoCo 子模块补丁

上游 `mujoco_ros_pkgs` 子模块仍基于 Humble。本分支固定其提交版本，[prepare_jazzy](../../tools/env/prepare_jazzy) 依次应用 `tools/patches/` 下的 Jazzy 兼容、编译警告修复、仿真退出、日志级别、无关节物体位姿读取、渲染、相机、传感器与 MuJoCo 4.1 API 适配补丁：

- 保留独立的 `mujoco_ros2_sensors` 包（与 `mujoco_ros2_dummy_plugin` 同级）供 colcon 发现；画圆演示无需配置传感器。
- 初始化后 `git status` 显示 `mujoco_ros_pkgs` 有修改属于预期行为。更新或重置子模块后，或拉取新增补丁后，重新运行 `./tools/env/prepare_jazzy` 并执行 `pixi run build`。
- 若补丁与本地修改冲突，脚本会停止并保留现有修改。

### 4.3 控制器与启动配置的 Jazzy 差异

- Jazzy 控制器通过 spawner 的 `--param-file` 显式接收参数文件。
- 真机启动从 `robot_state_publisher` 的 `robot_description` 话题获取 URDF。
- `franka_control2_node` 保留原可执行文件名，内部转交给 Jazzy 自带的 `ros2_control_node`。
- mock 硬件使用 `mock_components/GenericSystem`，旧参数 `use_fake_hardware` 保持兼容。
- MuJoCo 插件适配 Jazzy 资源管理器初始化流程，无界面模式同样处理 ROS 回调。
- MoveIt 启动采用 Jazzy 规划插件及请求/响应适配器，并加入 1 rad/s² 保守规划加速度限制；同时保留 Simple Controller Manager 插件至进程退出，规避实测的 MoveIt 2.12.4 卸载崩溃。
- 关节广播器发布至 `joint_state_broadcaster/joint_states`，汇总节点合并机械臂与夹爪状态后再发布到 `/joint_states`，避免自订阅循环。

手动加载额外控制器时同样需传入 `--param-file`（在 `pixi shell` 中）：

```bash
ros2 run controller_manager spawner sim_multi_mode_controller \
  --param-file "$(ros2 pkg prefix franka_bringup)/share/franka_bringup/config/sim/dual_sim_controllers.yaml"
```

---

## 5. 本地文档网站预览

仓库内置零重复 MkDocs Material 文档站点构建与热重载预览（产物写入被忽略的 `.docs_site/`）：

```bash
# 自动选择空闲端口并开启热重载，输出 Local 与 Network 访问地址
pixi run docs

# 仅限本机访问或执行严格模式静态构建（GitHub Pages 工作流同样调用此脚本）
pixi run docs -- --private
pixi run docs-build
```

---

## 6. 常见问题

- **图形窗口无法打开**：检查宿主机 `DISPLAY`、X11/XWayland 权限；可先用 `pixi run demo --headless` 或 `pixi run sim --headless` 验证控制链路。
- **控制器提示参数缺失**：确认已运行 `pixi run build` 并在 `pixi shell` 中运行，手动 spawner 命令传入了正确的 `--param-file`。
- **切换分支或拉取更新后行为未生效**：运行 `pixi run doctor` 比对安装副本与源码；若提示过时，按提示运行 `pixi run build <包名>` 再复检。
- **已有旧版 Humble 或系统 ROS 环境**：不要在 `pixi shell` 中加载 `/opt/ros/*` 或其他工作区的 `install/setup.bash`。
- **编译时内存不足**：使用 `PANDA_BUILD_WORKERS=1 CMAKE_BUILD_PARALLEL_LEVEL=2 pixi run build`。
- **原生 APT 或 Docker 相关排障**：见[备选环境：系统原生 Jazzy 与 Docker](fallback-environments.md#3-备选环境常见问题)。
