# 安装、多环境配置与排障指南

本分支优先使用 **Pixi + RoboStack** 进行开发和仿真；系统原生 Jazzy 与 Docker 入口仍保留。三种环境共用同一份仓库源码，分别将依赖与编译产物隔离在 `.pixi_ws/`、`.jazzy_ws/` 和容器卷中。

> 除本指南的“Docker 复现”小节外，全仓库其余文档中的 `./panda` 与 `ros2` 命令默认在仓库根目录的 `pixi shell`（或 `./panda shell`）中执行。

---

## 1. Pixi + RoboStack（推荐）

在 Ubuntu 24.04 x86_64 上准备 Git 和 [Pixi](https://pixi.prefix.dev/latest/installation/)，从未加载其他 ROS 工作区的终端进入仓库根目录。首次运行需要联网，验证使用 Pixi 0.86.0。

```bash
pixi install --locked
pixi run setup
pixi run demo --headless
```

`setup` 会自动初始化子模块、应用 Jazzy 补丁、校验并准备本地库、编译工作区和执行 `doctor`，无需预装系统 ROS、uv、Docker 或 sudo 权限。只修改源码后使用 `pixi run build`。

默认同时构建 2 个包，每包最多 4 个编译任务。内存较少时可限制并发：

```bash
PANDA_BUILD_WORKERS=1 CMAKE_BUILD_PARALLEL_LEVEL=2 pixi run build
```

### 1.1 依赖与环境目录

- `default` 环境由 [pixi.lock](../../pixi.lock) 锁定，包含 RoboStack Jazzy、Python 3.12、MoveIt、libfranka 0.9.2、RealSense 与编译工具。为兼容 Python 3.12，固定使用 `ros2_control 4.49.0` 与 `ros2_controllers 4.43.0`，仿真与硬件接口共用该环境。
- MuJoCo 4.1.0 官方二进制与 DQ Robotics 固定源码由 [setup_deps](../../tools/env/setup_deps) 校验 SHA-256，后者使用 Pixi 编译器和 Eigen 构建；第三方库与 colcon 产物均保存在 `.pixi_ws/`。默认跳过 `packages/garmi_packages`，不改动其源码。
- `offline` 环境独立使用 Python 3.12。仅做单测或数值分析时可直接运行 `pixi run test`、`pixi run report <画圆实验目录>`，无需编译 ROS；绘图使用 `pixi run analyze circle <实验目录>`，另需 [maniplot 与字体](experiments.md#画圆实验)。
- `pixi shell` 自动加载已编译的工作区，可直接运行 `ros2` 和 `./panda`；单次命令可用 `pixi run panda <子命令>`。不要在 Pixi 环境中再加载 `/opt/ros/jazzy` 或 `.jazzy_ws/install`。单臂仿真会启动 rosbridge，请避免多个实例同时占用 9090 端口。
- `pixi run test-tactile` 使用 Linux 的 `unshare` 与 `ip` 创建仅有回环接口的网络命名空间，需要系统允许非特权用户命名空间；该命令只加载虚拟硬件。真机实时性、GPU 驱动、USB 设备权限和相机采集需要在目标机器上另行验证。

### 1.2 从旧版 Python 3.14 迁移到 3.12

如果此前使用过 Python 3.14 的旧 Pixi 环境：

1. 先正常结束旧环境的 ROS 会话，退出旧的 `pixi shell`。
2. 将 `.pixi_ws/build` 和 `.pixi_ws/install` 移到备份目录。
3. 在新终端运行 `pixi install --locked` 与 `pixi run setup`，以 Python 3.12 重新生成 ROS 消息绑定。

---

## 2. 系统原生安装（可选）

适用于希望直接使用宿主机 `/opt/ros/jazzy` 的开发场景。在仓库根目录以普通用户执行，需要 Git、curl、[uv](https://docs.astral.sh/uv/getting-started/installation/) 和可使用 sudo 的账号（仅系统装包阶段按需请求 sudo）：

```bash
./panda setup --check         # 联网检查镜像、签名和依赖，模拟安装
./panda setup
./panda demo circle --headless
```

安装时请核对 APT 给出的升级和新增清单。脚本使用 `--no-remove`，不会自动确认安装；编译完成后自动执行 `doctor`。

### 2.1 软件源与安装预检

| 需求 | 命令 |
|---|---|
| 离线查看直接依赖的包名 | `./panda setup --dry-run` |
| 只用现有系统索引排查冲突 | `./panda setup --check --mirror system` |
| 预检指定镜像 | `./panda setup --check --mirror tuna` |
| 使用同一镜像安装 | `./panda setup --mirror tuna` |
| 继续使用本机已配置的软件源 | `./panda setup --mirror system` |

- 首次运行 `setup` 时，中文菜单支持 `auto`、`system`、`ustc`（中科大）、`tuna`（清华）、`huawei`（华为云）；回车选择 `auto`，输入 `q` 取消。无交互终端默认 `system`，`--check` 默认 `auto`。自动模式校验 Ubuntu 与 ROS 2 索引签名，优先选择索引较新且响应更快的镜像。
- 国内镜像仅用于本次 APT 操作，临时提供 Noble 基础、更新、安全更新、backports 与 ROS 2 索引，保留已有的 Ubuntu Pro ESM 源，不覆盖系统 Ubuntu 源。首次安装缺少 ROS 源时按需安装官方 `ros2-apt-source`。建议按 [ROS 2 Jazzy 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)确认系统已启用 Universe 和 `noble-updates`。
- `--check` 不需要 sudo，不安装软件（临时镜像预检约下载 30 MB 索引）。遇到依赖冲突时，先比较系统源与临时镜像的预检结果，再检查 `apt-mark showhold`。
- 正式安装检测到系统更新占用 APT 或 dpkg 锁时，每次最多等待 15 分钟，每 30 秒提示持锁进程，释放后自动继续（可按 Ctrl+C 退出，不要手动删锁）。`--check` 不等待系统锁。
- 中断后可重跑原命令：已装系统依赖自动跳过，第三方归档支持续传与 SHA-256 校验。仅改源码后用 `./panda build`。
- 菜单和镜像探测参考了[鱼香 ROS 的安装流程](https://github.com/fishros/install/blob/master/tools/tool_install_ros.py)，本项目独立实现，不下载或执行鱼香 ROS 安装器。

### 2.2 分阶段执行与工作区目录

原生 `./panda setup` 依次执行以下四步，排查错误时可分开运行：

```bash
./tools/env/prepare_jazzy
./tools/env/install_system
./tools/env/setup_deps
./panda build
```

- 工作区默认位于 `.jazzy_ws/`。如需更换路径，安装前设置 `export MULTIPANDA_WS=/绝对路径` 并在后续终端保持一致。
- `deps/` 按版本安装 libfranka、MuJoCo 与 DQ Robotics，下载包均校验 SHA-256。运行入口会自动加载动态库路径，仅 `source` colcon 的 setup 文件无法完成这一步。
- `venv/` 由 uv 使用系统 Python 3.12 和 `--system-site-packages` 创建，供 `./panda run` 调用。
- 如需在当前 Bash 会话中加载原生工作区，在仓库根目录执行 `source tools/env/workspace.bash && load_panda_workspace`；zsh 用户可直接使用 `./panda shell`。
- 可选的 D435i 相机需另装 `ros-jazzy-realsense2-camera` 和 `ros-jazzy-realsense2-description`。

---

## 3. Docker 复现（可选）

宿主机未安装 Jazzy 且不使用 Pixi 时，可在 `./panda` 前加 `--docker`（原生入口不会自动切换环境）：

```bash
./panda --docker setup
./panda --docker doctor
./panda --docker demo circle --headless
```

已构建的容器可直接从 `doctor` 开始。默认容器名为 `multipanda-jazzy`，将宿主机仓库挂载到容器的 `~/multipanda_ws/src`。`./panda --docker run` 接受仓库内脚本路径，后续路径参数按容器工作区解析。

原有的 `./tools/env/docker_build` 和 `./run` 仍保留用于构建镜像和进入容器终端：

- 首次构建会传递终端中的 HTTP/HTTPS 代理变量；检测到 `127.0.0.1` 或 `localhost` 代理时使用宿主机网络，可用 `MULTIPANDA_BUILD_NETWORK` 覆盖。
- 默认 4 任务并发编译，内存较少时使用 `./tools/env/docker_build --build-arg BUILD_JOBS=2`。
- 通过 `./run` 进入容器后（工作区目录为 `~/multipanda_ws`），首次或从旧目录布局升级时可执行：

```bash
./src/tools/env/build_jazzy            # 从旧布局升级时首次加 --cmake-clean-cache
source install/setup.bash
ros2 launch franka_bringup franka_sim.launch.py unpause:=true
```

打开第二个容器终端时再次执行 `./run`。宿主机修改 C++ 后可运行 `./panda --docker build`，并在已有容器终端重新 `source install/setup.bash`。

---

## 4. 原生 MuJoCo 硬件加速

在图形终端执行 `./panda demo circle --gpu` 或 `./panda sim --gpu`。启动日志会显示渲染器，未检测到硬件渲染时会在启动仿真前退出。

- 本地桌面优先使用原生 GLX；远程桌面若仅提供 `llvmpipe`，启动器会尝试通过 [VirtualGL 的 EGL 后端](https://www.virtualgl.org/About/Background)直接使用 GPU。只有 MuJoCo 进程经过 VirtualGL，RViz 仍使用桌面默认渲染。
- 首次指定 `--gpu` 且缺少 glxinfo 或 VirtualGL 时，启动器会下载并校验 [VirtualGL 3.1.5](https://github.com/VirtualGL/virtualgl/releases/tag/3.1.5) 的 amd64 包并解压到工作区 `deps/virtualgl`，无需系统安装。此后普通 `./panda demo circle` 和 `./panda sim` 也会自动尝试硬件加速，失败时退回桌面默认渲染。
- `--headless` 跳过检测；`--gpu` 仅支持原生图形模式。
- 远程桌面若缺少 GPU 设备访问权限，先用 `ls -l /dev/dri/by-path` 和 `getfacl /dev/dri/renderD128` 核对设备与 ACL；确认设备为 `renderD128` 后，管理员可在该用户终端临时授权：

```bash
sudo setfacl -m "u:$(id -un):rw" /dev/dri/renderD128
# 撤销本次新增的 ACL 条目：
sudo setfacl -x "u:$(id -un)" /dev/dri/renderD128
```

设备重建或重启后可能需要重新授权。启动器不会修改系统权限。

---

## 5. 依赖版本、子模块补丁与 Jazzy 变化

### 5.1 核心依赖与版本

| 组件 | 当前配置 |
|---|---|
| 系统 | Ubuntu 24.04 x86_64 |
| ROS | ROS 2 Jazzy（Pixi RoboStack 或原生/Docker） |
| Python | 3.12 |
| Eigen | 3.4.0（Pixi 或 Ubuntu 系统版本） |
| libfranka | 0.9.2（面向匹配该版本 FCI 的 Panda） |
| MuJoCo | 4.1.0 |
| DQ Robotics | 固定源码提交，见 [Dockerfile](../../tools/env/Dockerfile) |

原生路线使用系统 Eigen，无需卸载或另装旧版；额外 Python 包应放在工作区虚拟环境中，不向系统 Python 全局执行 `pip install`。

### 5.2 MuJoCo 子模块补丁

上游 `mujoco_ros_pkgs` 子模块仍基于 Humble。本分支固定其提交版本，[prepare_jazzy](../../tools/env/prepare_jazzy) 会依次应用 `tools/patches/` 下的 Jazzy 兼容、编译警告修复、仿真退出、日志级别、无关节物体位姿读取、渲染、相机、传感器与 MuJoCo 4.1 API 适配补丁：

- 保留独立的 `mujoco_ros2_sensors` 包（与 `mujoco_ros2_dummy_plugin` 同级）供 colcon 发现；画圆演示无需配置传感器。
- 初始化后 `git status` 显示 `mujoco_ros_pkgs` 有修改属于预期行为。更新或重置子模块后，或已应用旧补丁的工作区拉取新补丁后，重新运行 `./tools/env/prepare_jazzy` 并执行 `pixi run build`（或 `./panda build`）。
- 若补丁与本地修改冲突，脚本会停止并保留现有修改。

### 5.3 控制器与启动配置的 Jazzy 差异

- Jazzy 控制器通过 spawner 的 `--param-file` 显式接收参数文件。
- 真机启动从 `robot_state_publisher` 的 `robot_description` 话题获取 URDF。
- `franka_control2_node` 保留原可执行文件名，内部转交给 Jazzy 自带的 `ros2_control_node`。
- mock 硬件使用 `mock_components/GenericSystem`，旧参数 `use_fake_hardware` 保持兼容。
- MuJoCo 插件适配 Jazzy 资源管理器初始化流程，无界面模式同样处理 ROS 回调。
- MoveIt 启动采用 Jazzy 规划插件及请求/响应适配器，并加入 1 rad/s² 保守规划加速度限制；同时保留 Simple Controller Manager 插件至进程退出，规避实测的 MoveIt 2.12.4 卸载崩溃。
- 关节广播器发布至 `joint_state_broadcaster/joint_states`，汇总节点合并机械臂与夹爪状态后再发布到 `/joint_states`，避免自订阅循环。

手动加载额外控制器时同样需传入 `--param-file`，例如在双臂仿真运行后：

```bash
ros2 run controller_manager spawner sim_multi_mode_controller \
  --param-file "$(ros2 pkg prefix franka_bringup)/share/franka_bringup/config/sim/dual_sim_controllers.yaml"
```

---

## 6. 本地文档网站预览

仓库内置零重复 MkDocs Material 文档站点构建与热重载预览脚本（直接读取仓库现有 Markdown，产物写入被忽略的 `.docs_site/`）：

```bash
# 自动选择空闲端口并开启热重载，输出 Local 与 Network 访问地址
python3 tools/docs/build_site.py serve

# 仅限本机访问或执行严格模式静态构建（GitHub Pages 工作流同样调用此命令）
python3 tools/docs/build_site.py serve --private
python3 tools/docs/build_site.py build --strict
```

---

## 7. 常见问题

- **无法连接 Docker**：检查 Docker 服务状态及当前用户对 Docker socket 的权限。
- **图形窗口无法打开**：检查宿主机 `DISPLAY`、X11/XWayland 与容器图形权限；可先用 `--headless` 验证控制链路。
- **之前创建过无界面容器，后来想打开窗口**：容器的显示挂载在创建时确定；保留工作区卷，停止并删除容器后重新运行 `./run`。
- **控制器提示参数缺失**：确认已重新编译并加载当前分支工作区，且手动 spawner 命令传入了正确的 `--param-file`。
- **切换分支后行为未生效**：运行 `pixi run doctor`（或 `./panda doctor`）比对安装副本与源码；若提示过时，按提示重新编译对应包。
- **已有 Humble 构建缓存**：使用独立工作区，不要混用 Humble 与 Jazzy 的 `build`、`install` 或环境变量。
- **编译时内存不足**：Pixi 下使用 `PANDA_BUILD_WORKERS=1 CMAKE_BUILD_PARALLEL_LEVEL=2 pixi run build`；原生环境使用 `CMAKE_BUILD_PARALLEL_LEVEL=2 ./panda build`。
