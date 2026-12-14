# Changelog

## Unreleased
* Added a Pixi + RoboStack ROS 2 Jazzy workflow (`pixi.toml`, `pixi.lock`) pinned to Python 3.12 with `ros2_control 4.49.0`, `ros2_controllers 4.43.0`, `libfranka 0.9.2`, and an isolated `offline` environment for tests and numerical reports.
* Upgraded MuJoCo dependency and Jazzy compatibility patches to MuJoCo 4.1.0, validated the standalone `mujoco_ros2_sensors` package, and added native GLX / VirtualGL EGL GPU acceleration support.
* Added `franka_mujoco_visualization` for rendering world/flange/TCP frames and target/actual trajectories in the MuJoCo viewer, and allowed gripper URDFs in `circle_real` with a unified 0.10 m default radius.
* Integrated the `adaptive_tactile_gripper_description` submodule (DM4310 tactile gripper + onboard D435i), `tactile_panda_moveit.launch.py`, offline mock hardware verification (`pixi run test-tactile`), and `./panda ctl` mode switching / `record-switch` tooling.
* Added signed temporary mirror selection, APT simulation, and download recovery for native Ubuntu 24.04 Jazzy setup (`./panda setup --check`), plus a shared `./panda` CLI for Pixi, native, and Docker workflows.
* Moved project ROS 2 packages under `packages/` and reorganized CLI/bringup/verification tooling under `tools/`.
* Restructured repository documentation into root hubs (`README.md`, `README.zh-CN.md`), task guides (`docs/guides/`), architecture chapters (`docs/main.md`, `docs/chapters/`), and a validation ledger (`docs/validation/README.md`); removed legacy `docs/example_scripts/mmc_demo_script.py` and `Jenkinsfile`, renamed `Felix_README.md` to `README.md`, and added automated documentation integrity tests.

## Updated 2026-11-06
* Added a simulation-only circle learning demo with MoveIt path validation,
  synchronized trajectory recording, RViz overlays, plots and a Chinese exercise guide.
* Aligned tutorials with Ubuntu 24.04 / ROS 2 Jazzy: current package paths,
  launch arguments, controller parameter files, and retained plugin aliases.
* Replaced machine-specific motion-generator instructions and corrected both
  generator entry points to validate five positional arguments independently of ROS options.

---

## Upstream History (Pre-Jazzy Fork)

### Added 04.02.26
* Added tools/ directory for one-click installation and start-up scripts utilizing docker.
* Updated the installation instructions, especially one-click setup.

### Added 28.11.23
* Added dual panda arm moveit configurations and launch files. Still some bugs remaining, but plan & execute works.

### Added 23.11.23
* Implemented control loop re-running upon error recovery

### Added 16.11.23
* Implemented the error recovery fix from 15.11.23 to multi-arm

### Added 15.11.23
* Fixed the issue where error recovery was not working at all. This is a monkey patch; it does not use `ros2_control`'s error return type handling at all.

### Added 18.10.23
* Added working `dual_joint_velocity_example_controller`

### Added 17.10.23
* Added `write` interface
* Fixed multi-arm hardware interface to work with Franka state broadcaster
* Parametrized `franka_robot_state`'s `robot_name_`
* Added working `dual_joint_impedance_example_controller`

### Added 16.10.23
* Added basic multi-arm hardware interface. Currently, initialization and `read()` function work.

### Added 12.10.23
* Added param setter services to allow run-time changing of stiffness, collision behavior, load, frames, etc.

### Added 11.10.23
* Added franka::ControlException handling in the control loop under `robot.cpp`
* Added error recovery server for triggering automatic recovery, under `franka_error_recovery_service_server`.
* Made corresponding changes to `franka_hardware_interface` and `robot`
* Added `ErrorRecovery.srv`
* Overhauled `prepare_command_mode_switch` to accommodate Cartesian interfaces with error checks
* Added Cartesian velocity interface and a corresponding example controller

### Added 10.10.23
* Added additional controller interfaces: joint position, joint velocity
* Added example controllers for the new interfaces
* Confirmed that switching between controllers at runtime with rqt_controller_manager works.

### Added 06.10.23
* Added `franka_semantic_components` adapted for panda
* Updated `FrankaState.msg` to fit the ROS2 requirements
* Added `Errors.msg`
* Added working FrankaState broadcaster, which is included in `franka.launch.py`

### Added 05.10.23
* Added `model_base.hpp` and `model.hpp`; copy-pasted mostly from `franka_ros`
* Extended `robot.xpp` to have a pointer to the robot's model
* Added `FrankaState` to `franka_hardware_interface`; not yet exposed as a published topic.

### [Old from Franka]
* CI tests in Jenkins
* `joint_effort_trajectory_controller` package that contains a version of the
  `joint_trajectory_controller` that can use the torque interface.
  [See this PR](https://github.com/ros-controls/ros2_controllers/pull/225)
* `franka_bringup` package that contains various launch files to start controller examples or MoveIt 2
* `franka_moveit_config` package that contains a minimal MoveIt config to control the robot
* `franka_example_controllers` package that contains some example controllers to use
* `franka_hardware` package that contains a plugin to access the robot
* `franka_msgs` package that contains common message, service and action type definitions
* `franka_description` package that contains all meshes and xacro files
* `franka_gripper` package that offers action and service interfaces to use the Franka Hand gripper
