# 备选环境：系统原生 Jazzy 与 Docker

本仓库默认推荐使用 **Pixi + RoboStack**（见[安装与环境配置（Pixi）](installation.md)）。
仅当目标机器无法使用 Pixi（例如必须复用宿主机 `/opt/ros/jazzy` 或需要在隔离容器内复现）时，再使用本页的原生 Ubuntu 或 Docker 备选入口。

三种环境共用仓库源码，依赖与构建产物分别隔离在 `.pixi_ws/`、`.jazzy_ws/` 和容器卷中；原生与 Docker 均通过仓库根目录的 `./panda` 脚本调用，命令结构与 `pixi run` 对应。

---

## 1. 系统原生安装（Ubuntu 24.04 / ROS 2 Jazzy）

在仓库根目录以普通用户执行，需要 Git、curl、[uv](https://docs.astral.sh/uv/getting-started/installation/) 和可使用 sudo 的账号（仅系统装包阶段按需请求 sudo）：

```bash
./panda setup --check         # 联网检查镜像、签名和依赖，模拟安装
./panda setup
./panda demo circle --headless
```

安装时请核对 APT 给出的升级和新增清单。脚本使用 `--no-remove`，不会自动确认安装；编译完成后自动执行 `doctor`。

### 1.1 软件源与安装预检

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

### 1.2 分阶段执行与工作区目录

原生 `./panda setup` 依次执行以下四步，排查错误时可分开运行：

```bash
./tools/env/prepare_jazzy
./tools/env/install_system
./tools/env/setup_deps
./panda build
```

- 工作区默认位于 `.jazzy_ws/`。如需更换路径，安装前设置 `export MULTIPANDA_WS=/绝对路径` 并在后续终端保持一致。
- `deps/` 按版本安装 libfranka 0.9.2、MuJoCo 4.1.0 与 DQ Robotics，下载包均校验 SHA-256。运行入口会自动加载动态库路径，仅 `source` colcon 的 setup 文件无法完成这一步。
- 原生路线使用系统 Eigen 3.4.0，无需卸载或另装旧版；`venv/` 由 uv 基于系统 Python 3.12 和 `--system-site-packages` 创建，供 `./panda run` 调用，不要向系统 Python 全局执行 `pip install`。
- 如需在当前 Bash 会话中加载原生工作区，在仓库根目录执行 `source tools/env/workspace.bash && load_panda_workspace`；zsh 用户可直接使用 `./panda shell`。
- 可选的 D435i 相机需另装 `ros-jazzy-realsense2-camera` 和 `ros-jazzy-realsense2-description`。
- 离线验证与 URDF 单独测试可使用 `./panda verify`、进入 `.jazzy_ws` 后执行 `colcon test --packages-select franka_description --ctest-args -R urdf_tests && colcon test-result --verbose`。

---

## 2. Docker 复现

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

## 3. 备选环境常见问题

- **无法连接 Docker**：检查 Docker 服务状态及当前用户对 Docker socket 的权限。
- **之前创建过无界面容器，后来想打开窗口**：容器的显示挂载在创建时确定；保留工作区卷，停止并删除容器后重新运行 `./run`。
- **原生环境编译内存不足**：使用 `CMAKE_BUILD_PARALLEL_LEVEL=2 ./panda build`。
- **已有 Humble 构建缓存**：使用独立 Jazzy 工作区，不要混用 Humble 与 Jazzy 的 `build`、`install` 或环境变量。
