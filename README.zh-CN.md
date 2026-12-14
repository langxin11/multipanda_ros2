# multipanda_ros2：Ubuntu 24.04 / ROS 2 Jazzy

本分支面向 Franka Panda，提供单臂、双臂的 ros2_control 接口与 MuJoCo 仿真。
本分支优先使用 Pixi + RoboStack 开发和仿真。系统 Jazzy 和 Docker 入口仍然可用，三种环境共用源码，分别保存依赖和编译结果。

## 按任务找入口

| 任务 | 入口 |
|---|---|
| 首次运行 | [快速开始](#快速开始) · [仿真画圆](packages/franka_learning_demos/README.md) |
| 连接 Panda | [真机使用](#真机使用) · [触觉夹爪与相机配置](docs/real_tactile_panda.zh-CN.md) |
| 修改启动参数或规划配置 | [机械臂启动](packages/franka_bringup/) · [MoveIt](packages/franka_moveit_config/) |
| 开发控制器 | [多模式控制器](packages/franka_multi_mode_controller/) · [自定义控制器教程](packages/franka_example_controllers/README.md) |
| 维护模型与硬件接口 | [Panda 模型和 MuJoCo 场景](packages/franka_description/) · [硬件接口](packages/franka_hardware/) |

本仓库维护的 ROS 2 包集中在 [packages/](packages/)，脚本在 [tools/](tools/)，文档在 [docs/](docs/)。
MuJoCo 和触觉夹爪模型是独立的 Git 子模块，仍位于仓库根目录。

## 快速开始

### Pixi 安装（推荐）

在 Ubuntu 24.04 x86_64 上准备 Git 和 [Pixi](https://pixi.prefix.dev/latest/installation/)，
从未加载其他 ROS 工作区的终端进入仓库根目录。首次运行需要联网，验证使用 Pixi 0.86.0。

```bash
pixi install --locked
pixi run setup
pixi run demo --headless
```

`setup` 自动初始化子模块、应用 Jazzy 补丁、准备本地库、编译和执行 `doctor`。
无需预装系统 ROS、uv 或 Docker，也不需要 sudo。只修改源码后用 `pixi run build`。
默认同时构建 2 个包，每包最多 4 个编译任务。内存较少时可用
`PANDA_BUILD_WORKERS=1 CMAKE_BUILD_PARALLEL_LEVEL=2 pixi run build`。

**从 Python 3.14 迁移到 3.12** 时，先正常结束使用旧环境的 ROS 会话，退出旧的
`pixi shell`。将 `.pixi_ws/build` 和 `.pixi_ws/install` 移到备份目录，再在新终端中运行
`pixi install --locked` 和 `pixi run setup`，以便用 3.12 重新生成 ROS 消息绑定。

| 任务 | 命令 |
|---|---|
| 检查安装 | `pixi run doctor` |
| 编译指定包和依赖 | `pixi run build franka_hardware` |
| 单臂仿真或双臂 MoveIt | `pixi run sim` · `pixi run sim --dual --moveit` |
| 运行 ROS CLI | `pixi run ros2 pkg prefix franka_bringup` |
| 工具与演示测试 | `pixi run test-ros` |
| 机器人模型、控制器和规划场景测试 | `pixi run test-colcon` |
| 单双臂 mock、MuJoCo 与 MoveIt 回归 | `pixi run verify --strict-shutdown` |
| 画圆、规划和异常场景回归 | `pixi run verify circle` |
| 触觉夹爪虚拟硬件检查 | `pixi run test-tactile` |
| 无 ROS 的单元测试或数值报告 | `pixi run test` · `pixi run report <画圆实验目录>` |

`pixi shell` 自动加载已经编译好的工作区，可直接运行 `ros2` 和 `./panda`。
单次命令可用 `pixi run panda <子命令>`。不要在此环境中再加载 `/opt/ros/jazzy` 或
`.jazzy_ws/install`。单臂仿真会启动 rosbridge，请避免多个实例同时占用 9090 端口。

**依赖和目录**

- `default` 环境由 [pixi.lock](pixi.lock) 锁定，包含 RoboStack Jazzy、Python 3.12、
  MoveIt、libfranka 0.9.2、RealSense 和编译工具。为兼容 Python 3.12，使用
  ros2_control 4.49.0 和 ros2_controllers 4.43.0。仿真和硬件接口共用这套库。
- MuJoCo 4.1.0 官方二进制和 DQ Robotics 固定源码由 [setup_deps](tools/env/setup_deps)
  校验 SHA-256，后者用 Pixi 的编译器和 Eigen 编译。它们和 colcon 构建产物均在 `.pixi_ws/`。
  默认跳过 `packages/garmi_packages`，不改动其源码。
- `offline` 环境独立使用 Python 3.12。只需要数值分析时可直接运行 `pixi run report`，
  无需编译 ROS。绘图用 `pixi run analyze circle <实验目录>`，另需[maniplot 和字体](docs/experiments.zh-CN.md)。
- `test-tactile` 使用 Linux 的 `unshare` 和 `ip` 创建仅有回环接口的网络命名空间，
  需要系统允许非特权用户命名空间。无法隔离时检查会停止。该命令只加载虚拟硬件。
  真机实时性、GPU 驱动、USB 设备权限和相机采集需要在目标机器上另行验证。

以下原生安装和 APT 预检步骤仅适用于系统 Jazzy 路线。其他章节的 `./panda` 日常命令
可在已构建的 `pixi shell` 中使用。

### 原生安装（可选）

在 `jazzy` 分支仓库根目录执行。需要 Git、curl、[uv](https://docs.astral.sh/uv/getting-started/installation/) 和可使用 sudo 的普通用户。
建议先做一次依赖预检。请以普通用户运行脚本，只有系统安装阶段会按需请求 sudo。

```bash
./panda setup --check         # 联网检查镜像、签名和依赖，模拟安装
./panda setup
./panda demo circle --headless
```

安装时请核对 APT 给出的升级和新增清单。脚本使用 `--no-remove`，不会自动确认安装。编译完成后自动执行 `doctor`。
画圆会自行启动 MuJoCo，无须提前启动仿真。去掉 `--headless` 可以打开图形界面。
机械臂先按关节角移动到准备姿态，到位后在 XY 平面画直径 20 cm 的圆。
在 [circle_sim.yaml](packages/franka_learning_demos/config/circle_sim.yaml) 中修改起始关节角、半径或两段速度，
重新运行 `./panda demo circle` 即可生效，无需重新编译。

### 软件源与安装预检

| 需求 | 命令 |
|---|---|
| 离线查看直接依赖的包名 | `./panda setup --dry-run` |
| 只用现有系统索引排查冲突 | `./panda setup --check --mirror system` |
| 预检指定镜像 | `./panda setup --check --mirror tuna` |
| 使用同一镜像安装 | `./panda setup --mirror tuna` |
| 继续使用本机已配置的软件源 | `./panda setup --mirror system` |

首次运行 `setup` 时，中文菜单支持 `auto`、`system`、`ustc`（中科大）、`tuna`（清华）、`huawei`（华为云）。回车选择 `auto`，输入 `q` 取消。无交互终端默认使用 `system`，`--check` 默认使用 `auto`。自动模式校验 Ubuntu 和 ROS 2 索引签名，优先选择安全更新、常规更新和 ROS 索引较新的镜像，同步时间一致时选择响应更快的镜像。

国内镜像仅用于本次 APT 操作，临时提供 Noble 基础、更新、安全更新、backports 与 ROS 2 索引，保留已有的 Ubuntu Pro ESM 源。其他第三方源不参与这次解析。脚本不会覆盖系统 Ubuntu 源。首次安装缺少 ROS 源时，按需安装官方 `ros2-apt-source` 包，后续系统更新继续使用官方源。建议按 [Jazzy 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 检查系统是否长期启用了 Universe 和 `noble-updates`。

`--check` 不需要 sudo，不安装软件。临时镜像预检会下载约 30 MB 索引，ESM 使用本机缓存。实际安装时会刷新索引并重新计算依赖，因此以安装确认时的清单为准。若遇到依赖冲突，先比较系统源和临时镜像的预检结果，再检查 `apt-mark showhold`。不需要为了安装脚本清理第三方源或强制降级。

正式安装检测到系统更新占用 APT 或 dpkg 锁时，每次最多等待 15 分钟，每 30 秒显示一次持锁进程。锁释放后自动继续，等待期间可按 Ctrl+C 退出。若等待超时，请让系统更新完成后重跑原命令，不要删除锁文件。`--check` 不等待系统锁。

中断后可以重跑原命令。已安装的系统依赖会跳过，第三方归档支持续传和 SHA-256 校验。已完成系统安装、仅修改了源码时使用 `./panda build`。各阶段的独立入口见[依赖与版本](#依赖与版本)。

菜单和镜像探测参考了[鱼香 ROS 的安装流程](https://github.com/fishros/install/blob/master/tools/tool_install_ros.py)。本项目独立实现，不下载或执行鱼香 ROS 安装器。

### 日常命令

在宿主机仓库根目录运行 `./panda --help` 查看完整用法。以下命令分别使用。

| 任务 | 命令 |
|---|---|
| 单臂仿真 | `./panda sim` |
| 双臂仿真与 MoveIt | `./panda sim --dual --moveit` |
| 编译指定包及其依赖 | `./panda build franka_hardware` |
| 环境诊断 | `./panda doctor` |
| 离线分析实验 | `./panda analyze circle <目录>` · `./panda analyze switch <目录>` |
| 运行项目脚本 | `./panda run <脚本.py> [参数 ...]` |
| 使用 ROS CLI | `./panda ros2 pkg prefix franka_bringup` |
| 控制接口说明 | `./panda ctl --help` |
| 进入已加载依赖与工作区的 Bash | `./panda shell` |

`./panda doctor` 会比对 `franka_bringup`、`franka_moveit_config` 和 `franka_learning_demos`
的启动文件、配套脚本与画圆 Python 模块。切换分支或拉取更新后，若安装副本缺失或内容不同，
按提示运行 `./panda build <包名>`，再运行 `./panda doctor`。仅调整 `circle_sim.yaml` 无须编译，
画圆命令每次直接读取源码目录中的配置。

`sim` 和 `demo circle` 默认使用 ROS 域 181 和本机发现范围，每次只运行一个。用 Ctrl+C 停止。
`PANDA_SIM_DOMAIN_ID` 可以覆盖 `sim` 的域。其他终端使用 `ros2`、`ctl` 或 `status` 时需明确选择相同的域，例如：

```bash
ROS_DOMAIN_ID=181 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ./panda ros2 topic list
```

### Docker 复现（可选）

宿主机没有 Jazzy 时，在命令前加 `--docker`。原生入口不会自动切换环境。

```bash
./panda --docker setup
./panda --docker doctor
./panda --docker demo circle --headless
```

已构建的容器可以直接从 `doctor` 开始。默认容器为 `multipanda-jazzy`，挂载源码到 `~/multipanda_ws/src`。
`./panda --docker run` 接受当前仓库内的脚本路径，后续参数里的文件路径按容器工作区解析。
原有 `./tools/env/docker_build` 和 `./run` 仍可分别用于构建镜像和进入开发容器。

首次构建需要从 Ubuntu、ROS 和 GitHub 下载依赖。脚本会传递终端中的 HTTP/HTTPS 代理变量；检测到 `127.0.0.1` 或 `localhost` 代理时，构建阶段使用宿主机网络。可用 `MULTIPANDA_BUILD_NETWORK` 覆盖这一选择。默认同时编译 4 个任务；内存较少时可以使用：

```bash
./tools/env/docker_build --build-arg BUILD_JOBS=2
```

进入容器后执行以下命令。如果工作区使用过旧目录布局，请在首次构建时给第一条命令加上 `--cmake-clean-cache`，刷新 CMake 缓存中的源码路径。ROS 包名和启动命令保持不变。

```bash
./src/tools/env/build_jazzy
source install/setup.bash
ros2 launch franka_bringup franka_sim.launch.py unpause:=true
```

打开另一个容器终端时再次执行 `./run`。修改 C++ 后可在宿主机运行 `./panda --docker build`，在已有容器终端重新执行 `source install/setup.bash`。

## 原生 MuJoCo 硬件加速

在图形终端执行 `./panda demo circle --gpu` 或 `./panda sim --gpu`。
启动日志会显示渲染器。若没有检测到硬件渲染，命令会在启动仿真前退出。
本地桌面优先使用原生 GLX。远程桌面若只提供 llvmpipe，启动器会尝试通过
[VirtualGL 的 EGL 后端](https://www.virtualgl.org/About/Background) 直接使用 GPU。
只有 MuJoCo 进程会经过 VirtualGL，RViz 仍使用桌面默认渲染。

首次指定 `--gpu` 时，如需补充 glxinfo 或 VirtualGL，启动器会下载并校验
[VirtualGL 3.1.5](https://github.com/VirtualGL/virtualgl/releases/tag/3.1.5) 的 amd64 包，
解压到工作区 `deps/virtualgl`，无需系统安装。此后普通的 `./panda demo circle`
和 `./panda sim` 也会自动尝试硬件加速，失败时提示并使用桌面默认渲染。
`--headless` 跳过检测。`--gpu` 仅支持原生图形模式。

远程桌面可能没有当前 GPU 的设备权限。用 `ls -l /dev/dri/by-path` 确认设备，
用 `getfacl /dev/dri/renderD128` 检查访问权限。若设备确为 renderD128，管理员可在当前用户的终端
执行 `sudo setfacl -m "u:$(id -un):rw" /dev/dri/renderD128` 临时授权。
设备重建或重启后可能需要重新授权。撤销本次新增的条目可执行
`sudo setfacl -x "u:$(id -un)" /dev/dri/renderD128`。启动器不会更改系统权限。

## 学习演示：空中画圆与轨迹分析

完成全工作区构建后，在宿主机仓库根目录运行：

```bash
./panda demo circle
```

在 [circle_sim.yaml](packages/franka_learning_demos/config/circle_sim.yaml) 的 `visualization` 下
可开关[世界、法兰、TCP 坐标系及两条轨迹](packages/franka_learning_demos/README.md#mujoco-坐标系与轨迹)。
MuJoCo 窗口中橙色虚线表示目标，青色实线表示实际运动。修改后重启示例即可。

此入口在独立 ROS 域中启动单臂 MuJoCo，自动画圆，并显示目标与实际轨迹，保存 CSV、
误差指标和实验报告。它仅支持仿真。无界面批处理加 `--headless`。
`./panda demo circle` 和 `./panda sim` 默认使用 MuJoCo 的 INFO 日志级别。
排查问题时加 `--verbose` 可显示 DEBUG 日志，例如 `./panda demo circle --headless --verbose`。
操作步骤、结果解读和三个学习实验见[学习任务 1](packages/franka_learning_demos/README.md)。
统一的数据目录、离线分析和 maniplot 绘图见[实验记录说明](docs/experiments.zh-CN.md)。
已跑通单臂 Panda 的 MoveIt 后，可用独立的[真机画圆入口](packages/franka_learning_demos/README.md#真机画圆)。

## MuJoCo 与 MoveIt 的碰撞场景

单臂和双臂仿真都用顶面位于 `Z = 0` 的 4 × 4 × 2 米碰撞盒，在机械臂可达范围内表示 MuJoCo 地面。
它只参与碰撞检查，RViz 中没有额外的地板外观。为容纳底座安装处的碰撞余量，MoveIt 只跳过
各臂的 `link0` 和 `link1` 与地面之间的碰撞检查。夹爪仍使用简化的碰撞几何。

**单臂坐标兼容性**　MuJoCo 的底座朝向已与 `panda_link0` 对齐。原来按该坐标系配置的画圆参数无需更改。
若要让旧版单臂 MuJoCo 世界坐标中的物体保持相对底座的位姿，需将其绕世界 Z 轴旋转 180°，
位置从 `(x, y, z)` 改为 `(-x, -y, z)`，朝向也要同步旋转。

运行 `./panda sim --dual --moveit` 后，等终端出现 `MuJoCo collision objects synchronized` 再规划。
同步节点启动时读取默认方块和球体的尺寸，随后约每 0.1 秒读取一次位姿，有变化时更新 MoveIt。
新增的场景物体需要单独接入。此功能不依赖 OctoMap，也不保证执行中能实时避开移动物体。

用 `./panda verify --scenario moveit_dual --strict-shutdown` 可复测。脚本会在独立仿真中检查地面碰撞，
并在轨迹执行后将方块沿 X 轴移动 10 厘米，确认 MoveIt 中的方块随之移动。

## 无界面运行与自动验证

在宿主机运行 `./panda sim --headless` 可启动无界面仿真。自动验证会自行启动 mock 硬件或 MuJoCo，使用独立的 ROS 域和本机发现范围。

```bash
./panda verify
```

脚本检查单臂与双臂 mock 硬件启动、单臂控制器切换与关节指令响应、夹爪动作、双臂多模式切换与两臂运动，以及单臂/双臂 MoveIt 规划和轨迹执行。
报告与完整启动日志位于 `log/jazzy-verification/`。`passed` 表示功能检查结果，`shutdown_clean` 单独记录关闭状态；加上 `--strict-shutdown` 后，子节点关闭异常也会使脚本返回失败。当前发行版自带的部分 Python 节点仍可能在关闭时报告异常，详见验证记录。单独运行一个场景：

```bash
./panda verify --scenario single
```

URDF 测试在 `./panda shell` 中执行，原生环境先 `cd .jazzy_ws`，Docker 使用默认工作目录。

```bash
colcon test --packages-select franka_description --ctest-args -R urdf_tests
colcon test-result --verbose
```

实际验证范围及尚未验证的功能见 [Jazzy 验证记录](docs/jazzy-validation.zh-CN.md)。

## 依赖与版本

| 组件 | 本分支配置 |
|---|---|
| 系统 | Ubuntu 24.04 |
| ROS | ROS 2 Jazzy |
| Eigen | Ubuntu 系统版本 3.4.0 |
| 编译器 | Ubuntu 默认 GCC |
| libfranka | 0.9.2，面向匹配该版本 FCI 的 Panda |
| MuJoCo | 4.1.0 |
| DQ Robotics | 固定源码提交，见 `tools/env/Dockerfile` |

本分支使用系统 Eigen，无需卸载或另装旧版。Python 常用依赖通过 apt 安装；
额外 Python 包应放在可访问系统 ROS 包的虚拟环境中，不向系统 Python 全局执行 `pip install`。

进一步阅读：[模块文档](docs/main.md)、[自定义控制器教程](packages/franka_example_controllers/README.md)、
[多模式运动生成器说明](packages/franka_multi_mode_controller/panda_motion_generators/Felix_README.md)。
教程中的 `franka_controllers/JointImpedanceController` 等名称是保留的插件别名，
实际 ROS 包名仍是 `franka_example_controllers`。

原生 `./panda setup` 依次执行以下步骤，排查错误时可分开运行。

```bash
./tools/env/prepare_jazzy
./tools/env/install_system
./tools/env/setup_deps
./panda build
```

- 工作区默认位于仓库内的 `.jazzy_ws/`。如需更换路径，在安装前 `export MULTIPANDA_WS=/绝对路径`，后续终端保持一致。
- `deps/` 下按版本安装 libfranka、MuJoCo 与 DQ Robotics，下载包使用 SHA-256 校验。运行入口会加载动态库路径，单独 source colcon 的 setup 文件无法完成这一步。
- `venv/` 由 uv 使用系统 Python 3.12 和 `--system-site-packages` 创建，可导入 apt 提供的 ROS 2 Python 模块。脚本通过 `./panda run` 使用该环境。
- 若需在已有 Bash 会话中加载环境，从仓库根目录执行 `source tools/env/workspace.bash && load_panda_workspace`。zsh 用户可直接使用 `./panda shell`。
- 可选的 D435i 相机需要另装 `ros-jazzy-realsense2-camera` 和 `ros-jazzy-realsense2-description`。独立夹爪控制包继续维护自己的依赖。

## MuJoCo 子模块补丁

上游子模块仍基于 Humble。本分支固定子模块版本，`tools/env/prepare_jazzy` 依次应用
`tools/patches/` 下的 Jazzy 兼容、编译警告修复、仿真退出、日志级别、无关节物体位姿读取、渲染、相机、传感器与 MuJoCo 4.1 API 适配补丁。
保留上游的 `mujoco_ros2_sensors` 独立包，与 `mujoco_ros2_dummy_plugin` 同级，确保 colcon 能发现它。
传感器补丁修复编译警告并在读取雷达安装点前检查索引。画圆无需配置传感器。
已应用旧补丁的工作区可以运行 `./tools/env/prepare_jazzy` 补齐后续补丁，再运行 `./panda build`。
因此初始化后，`git status` 显示 MuJoCo 子模块有修改是预期行为。

补丁随主仓库一起保存。更新或重置子模块后需要重新运行准备脚本。
如果补丁与自己的修改冲突，脚本会停止并保留现有修改。

## 控制器与启动配置的变化

- Jazzy 控制器通过 spawner 的 `--param-file` 显式接收参数文件。
- 真机启动从 `robot_state_publisher` 的 `robot_description` 话题获取 URDF。
- `franka_control2_node` 保留原可执行文件名，转交给 Jazzy 自带的 `ros2_control_node`，使用发行版维护的控制循环。
- mock 硬件使用 `mock_components/GenericSystem`，旧 launch 参数 `use_fake_hardware` 保持可用。
- MuJoCo 插件适配 Jazzy 的资源管理器初始化流程，无界面运行也会处理 ROS 回调。
- MoveIt 启动配置采用 Jazzy 的规划插件及请求、响应适配器配置，并补充 1 rad/s² 的保守规划加速度限制。
- MoveIt 进程保留 Simple Controller Manager 插件至退出，规避实测的 Jazzy 2.12.4 插件卸载崩溃。
- 关节广播器使用 `joint_state_broadcaster/joint_states`；汇总节点将机械臂和夹爪状态发布到 `/joint_states`，避免订阅自己的输出。

手动加载额外控制器时也要传参数文件，例如在双臂仿真运行后：

```bash
ros2 run controller_manager spawner sim_multi_mode_controller \
  --param-file "$(ros2 pkg prefix franka_bringup)/share/franka_bringup/config/sim/dual_sim_controllers.yaml"
```

## 真机使用

真机需要与 libfranka 0.9.2 匹配的 Panda 系统版本、已启用的 FCI、实时调度权限和满足控制周期的网络。
Docker 使用宿主机内核，因此真机实时内核需要在 Ubuntu 宿主机配置。
以下命令在 `./panda shell` 或 `./panda --docker shell` 中执行，每个终端分别设置 ROS 域和发现范围。

### 无夹爪 Panda：只读状态与 RViz

首次连接可以使用独立的只读入口。它以约 30 Hz 读取 FCI 状态，发布七个关节的
`/joint_states`，由 `robot_state_publisher` 生成 TF，并显示无夹爪模型。
它不加载 controller_manager、运动控制器或夹爪节点，不写入阻抗、碰撞阈值或负载参数。

停止其他真机 FCI 客户端，在已加载工作区的终端执行：

```bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_bringup franka_read_only.launch.py robot_ip:=172.16.1.2
```

IP 按设备实际配置替换。`172` 是本次只读验证使用的独立 ROS 域，用于隔离仿真；
其他终端查看此会话时也需要设置相同环境变量。按 `Ctrl+C` 或关闭 RViz 窗口会结束整个只读会话。
无桌面时加 `use_rviz:=false`。此入口目前固定为无夹爪 Panda，不能用来执行运动。

```bash
ros2 topic echo /joint_states --once
```

Panda 系统 4.2.2 / FCI 服务端 5 / libfranka 0.9.2 的真机只读通信、关节状态和 TF 已实测，
结果见 [验证记录](docs/jazzy-validation.zh-CN.md)。这不代表 ros2_control 真机控制循环已验证。

### 控制入口

单臂真机 MoveIt（无夹爪）：

```bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_moveit_config moveit.launch.py \
  robot_ip:=172.16.1.2 load_gripper:=false
```

如果机械臂已装配 **DM4310 自适应触觉夹爪与机载 D435i**，请直接使用专用配置与安全核对清单：[真机触觉夹爪 + D435i 实操指南](docs/real_tactile_panda.zh-CN.md)（入口为 `tactile_panda_moveit.launch.py`）。

先关闭上述只读会话，避免同一机器人被多个 FCI 客户端占用。
此 MoveIt 入口默认保留机器人现有参数，并将轨迹控制器加载为 inactive：可以看真实姿态和规划，尚不能执行。
现场确认空间清空、人员在机器人旁且停止装置可立即操作后，在另一个相同 ROS 域的终端激活：

```bash
ros2 control set_controller_state panda_arm_controller active
```

激活即进入姿态保持控制。RViz 默认规划组为 `panda_arm`，配置的速度/加速度缩放均为 0.05。
执行前检查界面实际值；如果插件恢复成 0.10，请将 Velocity Scaling 和 Accel. Scaling 手动改为 0.05。
首次从 `<current>` 状态出发，只小幅调整末端目标（约 1 cm），先点 Plan 检查整条轨迹，再点 Execute。
规划场景不自动感知现实障碍物；界面 Stop 不是物理停止装置。
结束时先停用控制器，再结束启动进程：

```bash
ros2 control set_controller_state panda_arm_controller inactive
```

`arm_controller_active:=true` 可在启动时直接激活控制器，现场准备完成后才能使用。
`set_default_robot_parameters:=true` 会恢复旧入口写入默认阻抗/碰撞阈值的行为，默认 false。

基础 bringup 入口仍保留：

```bash
ros2 launch franka_bringup franka.launch.py robot_ip:=你的机器人IP
```

这个控制入口在硬件初始化时会设置默认阻抗和碰撞阈值；与上面的只读入口不同。
迁移后的真机行为必须在实际硬件上验证。自动验证脚本不会连接机器人，仿真通过也不表示真机实时性能通过。

### libfranka 笛卡尔阻抗体验

本分支的 `cartesian_impedance_demo` 改编自 [libfranka 0.9.2 官方示例](https://github.com/frankarobotics/libfranka/blob/0.9.2/examples/cartesian_impedance_control.cpp)。
它直接使用 libfranka，不通过 MoveIt 或 ros2_control。先停止其他真机 FCI 客户端。

```bash
# 仅查看状态，不启用控制
ros2 run franka_control2 cartesian_impedance_demo 172.16.1.2 --check
# 等待现场用户回车，随后进入阻抗控制
ros2 run franka_control2 cartesian_impedance_demo 172.16.1.2
```

本地改编保留原示例的平移刚度 150 N/m、旋转刚度 10 Nm/rad 和弹簧阻尼控制律，
但不调用 `setDefaultBehavior`，也不提高碰撞阈值或修改负载参数。
以第一个控制周期的实际末端位姿为平衡点，不先移动到预设姿态。
按回车前须确认空间无障碍、停止装置可立即操作；不要握住关节或进入夹挤区域。
开始后轻推末端可感受回复力，`Ctrl+C` 请求结束软件控制，最多 60 秒自动结束。
终端每秒更新进度条、已用时间和剩余时间；显示由独立线程完成，实时回调不打印日志。
软件停止不能替代现场物理停止装置。

该示例与上游一样没有零空间姿态控制，不能保证肘部保持不动，也不是自由拖动示教模式。
该改编已完成编译、只读/取消路径检查；用户在无夹爪 Panda 上运行并提供了到达
100%（60 秒）后正常结束的终端日志。记录见 [真机验证说明](docs/jazzy-validation.zh-CN.md)。
这次体验不覆盖长期稳定性、全部姿态或碰撞保护性能。

## 常见问题

- **无法连接 Docker**：检查 Docker 服务和当前用户对 Docker socket 的访问权限。
- **图形窗口无法打开**：检查宿主机 `DISPLAY`、X11/XWayland 和容器图形权限。可先用 `./run --headless` 验证控制部分。
- **之前创建过无界面容器，后来想打开窗口**：容器的显示挂载在创建时确定。保留工作区卷，停止并删除开发容器后重新运行 `./run`。
- **控制器提示参数缺失**：确认已经重新构建并加载本分支，手动 spawner 命令使用了正确的 `--param-file`。
- **已有 Humble 构建缓存**：使用独立 Jazzy 工作区；不要混用两套发行版的 `build`、`install` 或环境。
- **内存不足**：设置 `CMAKE_BUILD_PARALLEL_LEVEL=2 ./panda build`。
