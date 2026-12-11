# 真机单臂 Panda + 自适应触觉夹爪 + D435i 实操指南

本指南面向装配了 **DM4310 曲柄滑块自适应触觉夹爪**（双侧 `pts_2_0`）与**机载眼在手上 RealSense D435i** 的真实 Franka Panda 机械臂（ROS 2 Jazzy / `libfranka 0.9.2`）。

---

## 1. 上机前只读可视化与装配偏航核对

在连接真机执行运动前，先用只读入口核对 URDF 中的夹爪开合方向与 D435i 安装方向是否与实物一致（默认 `gripper_yaw = +π/4 = +45°` 绕 `panda_link8` Z 轴）：

```bash
source /home/developer/multipanda_ws/install/setup.bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_bringup franka_read_only.launch.py \
  robot_ip:=172.16.1.2 gripper_type:=adaptive_tactile
```

如需同时在 RViz 中查看真机状态与 D435i 点云（需先插好 D435i USB）：

```bash
./tools/launch_panda_d435i_rviz robot_ip:=172.16.1.2
```

- 确认 RViz 中 `panda_gripper_d435i_link`、夹爪指尖方向与实物一致；若物理装配角度不同，可通过 `gripper_yaw:=<弧度>` 调整。
- 实测中请确保**同时只有一个 FCI 客户端**连接 Panda；进入下一步控制前先 `Ctrl+C` 结束只读会话。

---

## 2. Franka Desk 末端负载（End-Effector / Load）配置

> [!IMPORTANT]
> 装上自适应触觉夹爪与 D435i 后，法兰不再是 `0 kg`。**上真机激活控制前，必须在 Franka Desk 的 End-Effector / Load 页面填入正确的质量、质心与惯量**（并保留 `set_default_robot_parameters:=false`），否则重力补偿偏差会导致下坠或触发力矩保护。

下表数值来自 [specs.yaml](../adaptive_tactile_gripper_description/config/specs.yaml) 中 `franka_desk_payload`（双侧 `pts_2_0`，名义抓取位 `q_drive = 0.75 rad`）。

由于夹爪相对于 `panda_link8` 法兰存在 **`gripper_yaw = +45°`（`+π/4 rad`）绕 Z 轴安装偏转**，Franka Desk 以**法兰坐标系（`panda_link8`）**为基准时应填写右列换算后的值（已按 $c_{\text{flange}} = R_z(45^\circ)\,c_{\text{gripper}}$、$I_{\text{flange}} = R_z(45^\circ)\,I_{\text{gripper}}\,R_z(45^\circ)^\top$ 计算）。另请注意：4 颗法兰 M6×12 螺钉约重 **20.5 g**，线缆实际垂重可按现场称重微调。

### 2.1 含机载 D435i 相机与支架（`with_camera_nominal_grasp`，推荐）

| 参数 | 夹爪基准系（`panda_gripper_base`） | 法兰基准系（`panda_link8`，`+45°` 旋转后，**填进 Desk**） |
| :--- | :--- | :--- |
| **质量 $m$** | `0.776955 kg`（约 `0.777 kg`；含 4 颗 M6 螺钉约 `0.797 kg`） | `0.776955 kg`（含螺钉约 `0.797 kg`） |
| **质心 $F\_x\_C_{ee}$ (m)** | `[0.001093, -0.008370, 0.050240]` | `[0.006691, -0.005146, 0.050240]` |
| **惯量 $F\_I_{ee}$ ($\text{kg}\cdot\text{m}^2$)** | `[[0.00161800, 0.00004368, 0.00003078],` <br> `[0.00004368, 0.00162369, -0.00024852],` <br> `[0.00003078, -0.00024852, 0.00106797]]` | `[[0.00157716, -0.00000284, 0.00019749],` <br> `[-0.00000284, 0.00166452, -0.00015397],` <br> `[0.00019749, -0.00015397, 0.00106797]]` |

### 2.2 拆下 D435i 相机与支架（`without_camera_nominal_grasp`）

| 参数 | 夹爪基准系（`panda_gripper_base`） | 法兰基准系（`panda_link8`，`+45°` 旋转后，**填进 Desk**） |
| :--- | :--- | :--- |
| **质量 $m$** | `0.686000 kg`（含 4 颗 M6 螺钉约 `0.706 kg`） | `0.686000 kg`（含螺钉约 `0.706 kg`） |
| **质心 $F\_x\_C_{ee}$ (m)** | `[0.000000, -0.000180, 0.055321]` | `[0.000127, -0.000127, 0.055321]` |
| **惯量 $F\_I_{ee}$ ($\text{kg}\cdot\text{m}^2$)** | `[[0.00106449, -0.00001013, 0.00000011],` <br> `[-0.00001013, 0.00142211, -0.00000628],` <br> `[0.00000011, -0.00000628, 0.00062481]]` | `[[0.00125343, -0.00017881, 0.00000452],` <br> `[-0.00017881, 0.00123317, -0.00000436],` <br> `[0.00000452, -0.00000436, 0.00062481]]` |

---

## 3. 启动真机 MoveIt 2 控制会话

### 3.1 启动 MoveIt（默认安全态：控制器 `inactive`，保留 Desk 参数）

```bash
source /home/developer/multipanda_ws/install/setup.bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_moveit_config tactile_panda_moveit.launch.py robot_ip:=172.16.1.2
```

- RViz 默认以 **`panda_manipulator`** 作为规划组，末端交互球位于 **`panda_gripper_tcp`**（法兰前方 `145.55 mm`），默认速度/加速度缩放为 **`0.05`**。
- 若未同时启动 `tactile_grasp` 的夹爪状态发布节点（`panda_gripper/joint_states`），夹爪关节默认保持在 `0.0`（全开最大包络位置，保证 MoveIt 避障安全）。

### 3.2 现场确认与激活控制器

确认工作空间清空、物理急停按钮在手边可立即拍下后，在另一个同域容器终端激活轨迹控制器：

```bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 control set_controller_state panda_arm_controller active
```

1. 初次调试从 `<current>` 出发，小幅微调目标（约 1–2 cm），先点 **Plan** 检查完整轨迹（特别是机载 D435i 与夹爪碰撞包络），再点 **Execute**。
2. 结束实验时先停用控制器再 `Ctrl+C` 结束 launch：

```bash
ros2 control set_controller_state panda_arm_controller inactive
```

---

## 4. 独立启动机载 D435i（与 MoveIt 解耦）

建议在单独终端启动 RealSense D435i 驱动，避免重启 MoveIt 时反复重启相机；使用相同的 `ROS_DOMAIN_ID` 即可在 RViz 中勾选开启 `D435i PointCloud2` / `D435i Color Image`：

```bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./tools/launch_d435i
```

- 默认发布命名空间为 `camera`，节点名为 `panda_gripper_d435i`，与 URDF 中的 `panda_gripper_d435i_link` 严格对应，并且 URDF 默认设置 `use_nominal_extrinsics:=false`，将内参/光学帧 TF 交给 `realsense2_camera` 唯一发布，避免 TF 冲突。
- 若多台传感器与 1000 Hz `ros2_control` 同机运行造成 CPU 紧张，可在参数中按需关闭 `pointcloud.enable:=false` 或降低深度分辨率。
