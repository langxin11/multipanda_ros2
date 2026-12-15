# Architecture and Package Reference

`multipanda_ros2` is a `ros2_control`-based framework for the Franka Emika Robot (Panda) targeting **Ubuntu 24.04 / ROS 2 Jazzy** with MuJoCo 4.1 simulation and `libfranka 0.9.2` real-hardware support.

Primary capabilities:

- ROS 2 Jazzy compatibility (Pixi + RoboStack, native Ubuntu 24.04, or Docker)
- 1 kHz access to robot state and dynamics model (`ModelBase`)
- Control modes exposed by `libfranka`: joint torque, joint position/velocity, and Cartesian position/velocity (direct Cartesian hardware command interfaces apply to real robots only; torque-output Cartesian impedance works in both sim and real)
- Single- and multi-arm coordination, Franka Hand gripper integration, and DM4310 adaptive tactile gripper + D435i support
- MuJoCo simulation exposing matching `ros2_control` joint interfaces

## Task guides (zh-CN)

- **Pixi setup, GPU, patches & docs preview**: [docs/guides/installation.md](guides/installation.md)
- **Fallback environments (native Ubuntu / Docker)**: [docs/guides/fallback-environments.md](guides/fallback-environments.md)
- **Real Panda safety & control SOP**: [docs/guides/real-robot.md](guides/real-robot.md) · [tactile gripper + D435i](guides/real-tactile-panda.md)
- **Experiments, metrics & plotting**: [docs/guides/experiments.md](guides/experiments.md)
- **Jazzy validation baseline & history**: [docs/validation/README.md](validation/README.md)

## Deep-dive chapters

- **[franka_bringup](chapters/franka_bringup.md)**: Launch files, real/sim controller YAMLs, node architecture, and Jazzy `spawner --param-file` usage.
- **[franka_description](chapters/franka_description.md)**: Panda URDF/xacro hierarchy, `ros2_control` hardware macros, and MuJoCo XML scene templates.
- **[franka_hardware](chapters/franka_hardware.md)**: Core `ros2_control` hardware plugins for real robots (`FrankaMultiHardwareInterface`) and MuJoCo (`FrankaMjHardwareSystem`), plus `ModelBase` / `ModelSim`.
- **[franka_multi_mode_controller](chapters/franka_multi_mode_controller.md)**: Controllet architecture, `ControllerFactory`, runtime switching services, and YAML configuration.
- **[garmi_packages](chapters/garmi.md)**: Upstream multi-DOF mobile-manipulator reference example (excluded from default Jazzy/Pixi builds and unvalidated on this branch).

## Workspace package index (`packages/`)

| Package | Role |
|---|---|
| `franka_bringup` | Real, simulated, read-only, and D435i launch entry points plus controller YAMLs. See [chapter](chapters/franka_bringup.md). |
| `franka_control2` | Compatibility `franka_control2_node` wrapper forwarding to Jazzy's `controller_manager/ros2_control_node`, plus `franka_read_only_node` and `cartesian_impedance_demo`. |
| `franka_description` | Panda URDF/xacros, meshes, and MuJoCo XML scenes. See [chapter](chapters/franka_description.md). |
| `franka_example_controllers` | Single- and dual-arm `comless` and `subscriber` example controllers. See the [custom controller tutorial](../packages/franka_example_controllers/README.md) for plugin aliases, registration steps, and message protocols. |
| `franka_gripper` | Franka Hand action/service server adapted from `franka_ros2`. |
| `franka_hardware` | Real (`libfranka`) and MuJoCo `ros2_control` system interfaces. See [chapter](chapters/franka_hardware.md). |
| `franka_learning_demos` | Single-arm circle planning demo (sim & real), URDF FK checks, experiment record generation, and offline reporting/plotting. See [package guide](../packages/franka_learning_demos/README.md). |
| `franka_moveit_config` | MoveIt 2 configs, SRDFs (with/without gripper and tactile gripper), workspace scene publisher, and launch files. |
| `franka_msgs` | Custom Panda messages, services, and actions (excluding MMC-specific messages). |
| `franka_mujoco_visualization` | MuJoCo viewer plugin rendering world/flange/TCP coordinate frames and target/actual trajectories from ROS topics. Configured via `circle_sim.yaml`; see [circle demo guide](../packages/franka_learning_demos/README.md#mujoco-坐标系与轨迹). |
| `franka_multi_mode_controller` | Meta-folder holding `multi_mode_control_msgs`, `multi_mode_controller`, `multi_mode_controller_impl`, `panda_motion_generator_msgs`, and `panda_motion_generators`. See [chapter](chapters/franka_multi_mode_controller.md) and [motion generator guide](../packages/franka_multi_mode_controller/panda_motion_generators/README.md). |
| `franka_robot_state_broadcaster` | Broadcasters publishing robot state and model data over ROS 2 topics via `franka_semantic_components`. |
| `franka_semantic_components` | `SemanticComponentInterface` wrappers exposing 1 kHz state and dynamics model interfaces to controllers. |
| `franka_simple_publishers` | Lightweight upstream utility package containing a TF-to-`PoseStamped` helper (`cartesian_pose_publisher.py`). |
| `garmi_packages` | Upstream GARMI mobile manipulator packages (`garmi_bringup`, `garmi_controllers`, `garmi_description`, `garmi_moveit_config`), skipped by default in Pixi builds. See [reference note](chapters/garmi.md). |
| `tf2_publisher` | Minimal TF2-to-`PoseStamped` node (`franka_pub`) publishing a configurable `base_frame` → `target_frame` transform. |

## Repository tooling (`tools/`)

- `tools/docs/`: Zero-duplication MkDocs Material site builder and live-reload preview server (`build_site.py`, `mkdocs.yml`, `extra.css`).
- `tools/env/`: Environment bootstrap, submodule patching (`prepare_jazzy`), verified third-party dependency builds (`setup_deps`), workspace activation (`workspace.bash`, `pixi.bash`), GPU rendering detection (`gpu.bash`), Docker scripts, and install verification (`check_install.py`).
- `tools/ctl/`: Runtime CLI helpers (`panda_ctl.py`) for querying state, switching MoveIt / multi-mode impedance controllets, safe delta motions, and recording/analyzing mode switches (`record_switch.py`, `analyze_switch.py`).
- `tools/verify/`: Automated integration checks (`verify_jazzy.py`, `verify_circle_demo.py`, `tactile_offline` / `check_tactile_offline.py`).
- `tools/patches/`: Tracked Jazzy and MuJoCo 4.1 compatibility patches applied to `mujoco_ros_pkgs`.
- `tools/tests/`: Offline pytest/unittest suites for CLI routing, native setup, mode switching, and documentation integrity.
