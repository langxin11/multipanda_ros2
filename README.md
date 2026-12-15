# multipanda_ros2

## Sim and real Franka Panda integration for ROS 2 Jazzy (`ros2_control` + MuJoCo)

<img src="docs/images/single_sim.png" alt="Single-arm MuJoCo simulation" height="250">
<img src="docs/images/dual_sim.png" alt="Dual-arm MuJoCo simulation" height="250">

**中文使用与实操总入口：[README.zh-CN.md](README.zh-CN.md)**

This repository implements single- and multi-arm Franka Emika Panda support on Ubuntu 24.04 / ROS 2 Jazzy using `ros2_control` and MuJoCo 4.1 (`mujoco_ros_pkgs`), expanding on `franka_ros2` so the same controllers can run on simulated and real hardware.

This branch uses **Pixi + RoboStack** as its primary workflow, pins the `mujoco_ros_pkgs` and `adaptive_tactile_gripper_description` submodules, and applies tracked Jazzy patches via `./tools/env/prepare_jazzy`. Do not replace the pinned `mujoco_ros_pkgs` checkout with an unpatched upstream clone.

## Quick start (Pixi + RoboStack)

On Ubuntu 24.04 x86_64 with Git and [Pixi](https://pixi.prefix.dev/latest/installation/), run from a clean terminal at the repository root (no system ROS 2, uv, Docker, or sudo required):

```bash
pixi install --locked
pixi run setup
pixi run demo --headless
```

- `pixi run setup` prepares submodules, verifies pinned MuJoCo 4.1.0 and DQ Robotics archives, builds the workspace under `.pixi_ws/`, and runs `doctor`. `packages/garmi_packages` is excluded from default Pixi builds.
- Use `pixi run build` after source changes, `pixi shell` for an interactive workspace shell (`ros2`), `pixi run status` / `pixi run ctl` for single-arm mode control, and `pixi run docs` for live local documentation preview. Keep other ROS installations out of `pixi shell`.
- Regression checks: `pixi run test` (offline), `pixi run test-ros`, `pixi run test-colcon`, `pixi run test-tactile`, `pixi run verify --strict-shutdown`, and `pixi run verify circle`.

Fallback **native Ubuntu 24.04** and **Docker** workflows remain available in [docs/guides/fallback-environments.md](docs/guides/fallback-environments.md).

## Documentation map

- **Chinese hub**: [README.zh-CN.md](README.zh-CN.md)
- **Guides (zh-CN)**: [Pixi setup & GPU](docs/guides/installation.md) · [real Panda safety SOP](docs/guides/real-robot.md) · [real tactile gripper + D435i](docs/guides/real-tactile-panda.md) · [experiments & analysis](docs/guides/experiments.md) · [native / Docker fallback](docs/guides/fallback-environments.md)
- **Tutorials (zh-CN)**: [circle planning demo](packages/franka_learning_demos/README.md) · [custom controllers](packages/franka_example_controllers/README.md) · [motion generators](packages/franka_multi_mode_controller/panda_motion_generators/README.md)
- **Architecture & packages (EN)**: [docs/main.md](docs/main.md) (`franka_bringup`, `franka_description`, `franka_hardware`, `franka_multi_mode_controller`, `garmi_packages`)
- **Validation ledger (zh-CN)**: [docs/validation/README.md](docs/validation/README.md)

## Implemented features

Implemented interfaces are summarized below; verified Jazzy scope and remaining gaps are tracked in [docs/validation/README.md](docs/validation/README.md).

- **Real robot**:
  - `FrankaState` broadcaster and runtime internal parameter setter services.
  - Joint torque, position, velocity, and Cartesian command interfaces, with swappable `ros2_control` controllers.
  - Runtime `franka::ControlException` recovery via `/<arm_id>_error_recovery_service_server/error_recovery`.
- **Simulated robot (MuJoCo)**:
  - Joint torque, position, and velocity interfaces matching the real robot (direct Cartesian command interfaces are not implemented in simulation; torque-output Cartesian impedance controllers work out of the box).
  - Gripper action server with the same interface as the real Franka Hand.
  - `FrankaState` basics (`q`, `dq`, `tau_J`, `O_T_EE`, `O_F_ext_hat`) and `ModelBase` functions (`pose`, `zeroJacobian`, `bodyJacobian`, `mass`, `gravity` via `qfrc_gravcomp`, `coriolis` via `qfrc_bias - qfrc_gravcomp`).
  - Camera and sensor support through `mujoco_ros_pkgs`, plus custom multi-DOF extensions via `mujoco_ros2_control_system`.

## Known issues

- MoveIt launch files still reference the legacy MongoDB node when `db:=true`. Keep the default `db:=false`; installing `warehouse_ros_sqlite` does not configure a working database backend.

## Citation

If `multipanda_ros2` helps your research, please cite the original paper:

**[Bridging the Sim-to-Real Gap with multipanda_ros2: A Real-Time ROS2 Framework for Multimanual Systems](https://ieeexplore.ieee.org/document/11696149)**

```bibtex
@INPROCEEDINGS{škerlj2026multipanda_ros2,
      title={Bridging the Sim-to-Real Gap with multipanda_ros2: A Real-Time ROS2 Framework for Multimanual Systems},
      author={Škerlj, Jon and Bien, Seongjin and Naceri, Abdeldjallil and Haddadin, Sami},
      booktitle={2026 IEEE International Conference on Robotics and Automation (ICRA)},
      year={2026},
      pages={9679-9686},
      doi={10.1109/ICRA57385.2026.11696149},
      url={https://ieeexplore.ieee.org/document/11696149}
}
```

## Credits

The original version is forked from mcbed's port of `franka_ros2` for [Humble](https://github.com/mcbed/franka_ros2/tree/humble).

## License

All packages of `multipanda_ros2` are licensed under the [Apache 2.0 license](https://www.apache.org/licenses/LICENSE-2.0.html), following `franka_ros2`. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
