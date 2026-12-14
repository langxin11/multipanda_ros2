# multipanda_ros2
## A sim- and real Panda robot integration based on the `ros2_control` framework
<img src="docs/images/single_sim.png" alt="" height="250">
<img src="docs/images/dual_sim.png" alt=""   height="250">
<img src="docs/images/garmi_sim.png" alt=""  height="250">

This project implements most features from the original `franka_ros` repository in ROS 2 Jazzy, specifically for the Franka Emika Robot (Panda).
This project significantly expands upon the original `franka_ros2` from the company, who dropped the support for the Pandas.

Additionally, multi-arm mujoco simulation has been integrated, meaning you can now run the same controller on both simulated and real robots.
The simulation is designed as a plugin to the [`mujoco_ros_pkg`](https://github.com/ubi-agni/mujoco_ros_pkgs/).

This branch uses the pinned `mujoco_ros_pkgs` submodule and the tracked Jazzy patches
applied by `./tools/env/prepare_jazzy`. Follow [README.zh-CN.md](README.zh-CN.md) to
prepare it; replacing it with an independently cloned upstream checkout skips
the tested version and compatibility patches.

Work is ongoing to integrate FR3 into the architecture.

## Documentation

Project ROS 2 packages live in [packages/](packages/). Start with
[bringup](packages/franka_bringup/), [MoveIt](packages/franka_moveit_config/),
or the [circle demo](packages/franka_learning_demos/README.md).
The [tools/](tools/) directory and both Git submodules remain at the repository root.

Documentation for this project is available [here](./docs/main.md).
Start with the [中文 Jazzy guide](README.zh-CN.md); the
[custom controller tutorial](packages/franka_example_controllers/README.md) explains the
current package paths, retained plugin aliases, and Jazzy controller loading.

## Working features
More thorough information is available in the documentation.
The list below describes implemented interfaces. Actual Jazzy verification and
remaining gaps are recorded in [the validation report](docs/jazzy-validation.zh-CN.md).

* Real robot:
    * FrankaState broadcaster
    * All control interfaces (torque, position, velocity, Cartesian).
    * Example controllers for all interfaces
    * Controllers are swappable using rqt_controller_manager
    * Runtime franka::ControlException error recovery via `/<arm_id>_error_recovery_service_server/error_recovery`
        * Upon recovery, the previously executed control loop will be executed again, so no reloading necessary.
    * Runtime internal parameter setter services much like what is offered in the updated `franka_ros2`
* Sim robot:
    * Same as the real robot, except Cartesian command interface is not available, and there is no plan to implement this for now.
    * Gripper server with identical interface to the real gripper (i.e. action servers)
    * Example controllers for the real single-arm listed above, that correspond to those interfaces, work out of the box.
    * FrankaState implements the basics: torque, joint position/velocity, `O_T_EE` and `O_F_ext_hat`.
    * Model provides all the existing functions: `pose`, `zeroJacobian`, `bodyJacobian`, `mass`, `gravity`, `coriolis`.
        * Gravity for now just returns the corresponding `qfrc_gravcomp` force from mujoco.
        * Coriolis = `qfrc_bias - qfrc_gravcomp`
    * Camera is available as part of `mujoco_ros_pkg`'s features. You can simply add a `<camera>` object in your mujoco XML file, and the package will handle them.
    * With the forked repository's `mujoco_ros2_control_system` package, you can easily add components with additional degrees of freedom to your robot. Take a look at `packages/garmi_packages/garmi_description/robots/*.ros2_control.xacro` for an example on how to do this.

## Known issues
* MoveIt launch files still reference the old MongoDB node when `db:=true`.
  Database support has not been migrated or validated. Keep the default `db:=false`;
  installing `warehouse_ros_sqlite` does not configure a working database backend.

## Ubuntu 24.04 / ROS 2 Jazzy

**中文安装与验证指南：[README.zh-CN.md](README.zh-CN.md)**

### Pixi and RoboStack

On Ubuntu 24.04 x86_64 with Git and [Pixi](https://pixi.prefix.dev/latest/installation/),
start in a fresh terminal at the repository root. The commands below use an
isolated ROS 2 installation and need no system Jazzy, uv or sudo.

```bash
pixi install --locked
pixi run setup
pixi run demo --headless
```

The default environment includes Jazzy, MoveIt, libfranka 0.9.2 and RealSense.
Setup prepares the submodules, verifies the pinned MuJoCo and DQ Robotics
archives, builds the workspace under `.pixi_ws/` and runs diagnostics. GARMI
packages are excluded from Pixi builds. Use `pixi run build` after source changes.
Enter `pixi shell` to use the built overlay with `ros2` or `./panda`. Keep other
ROS installations out of this shell.

Use `pixi run test-ros`, `pixi run verify --strict-shutdown` and
`pixi run verify circle` for regression checks. The separate `offline` environment
runs `pixi run test` and `pixi run report <circle-run-directory>` without ROS.
See [the Chinese guide](README.zh-CN.md) for mock hardware checks and host requirements.

### Native installation (optional)

Use Ubuntu 24.04 x86_64 with Git, curl and uv for native development.
Run these commands from the repository root as a regular user.

```bash
./panda setup --check
./panda setup
./panda demo circle --headless
```

Use `./panda setup --dry-run` for an offline list of requested packages.
`--check` simulates the APT transaction without sudo. Use `--mirror system` to
check existing indexes or select `auto`, `tuna`, `ustc` or `huawei` for temporary
mirror indexes. Pass the same mirror name to setup to use it for installation.
Setup uses sudo for the ROS apt source and system packages. It keeps the pinned
C++ dependencies, uv environment and colcon workspace under `.jazzy_ws/`.
Use `./panda shell` for an interactive Bash session or `./panda verify` for simulation tests.

For Docker, use `./panda --docker setup`, then `./panda --docker doctor` and
`./panda --docker verify`. The original `./run` still opens the development container.
When upgrading an existing Docker workspace to the `packages/` layout, run
`./src/tools/env/build_jazzy --cmake-clean-cache` once in that container.

The MuJoCo submodule is pinned and adapted by `./tools/env/prepare_jazzy`. The patches are
tracked in this repository. See the Chinese guide for dependency versions, launch
commands, and the distinction between simulation tests and real-hardware validation.

## Citation
If multipanda_ros2 framework helps your research, please cite our paper:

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
The original version is forked from mcbed's port of franka_ros2 for [humble][mcbed-humble].

## License

All packages of `multipanda_ros2` are licensed under the [Apache 2.0 license][apache-2.0], following `franka_ros2`.

[apache-2.0]: https://www.apache.org/licenses/LICENSE-2.0.html
[fci-docs]: https://frankaemika.github.io/docs
[mcbed-humble]: https://github.com/mcbed/franka_ros2/tree/humble
[libfranka-instructions]: https://frankaemika.github.io/docs/installation_linux.html
[mujoco-instructions]: https://mujoco.readthedocs.io/en/latest/programming/#building-mujoco-from-source
