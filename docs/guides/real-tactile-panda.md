# 真机单臂 Panda + 自适应触觉夹爪 + D435i 实操指南

本指南面向装配了 **DM4310 曲柄滑块自适应触觉夹爪**（双侧 `pts_2_0`）与**机载眼在手上 RealSense D435i** 的真实 Franka Panda 机械臂（ROS 2 Jazzy / `libfranka 0.9.2`）。通用前置条件与安全规范见[真机操作与安全指南](real-robot.md)。

> 以下命令默认在仓库根目录进入 `pixi shell` 后执行（也可在仓库根目录直接使用 `pixi run status`、`pixi run ctl ...`）；同一会话的所有终端使用相同的 `ROS_DOMAIN_ID`（下文以 `72` 为例，位于跨平台安全的 `0–101` 区间）和 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。

---

## 1. 上机前只读可视化与装配偏航核对

在连接真机执行运动前，先用只读入口核对 URDF 中的夹爪开合方向与 D435i 安装方向是否与实物一致（默认 `gripper_yaw = +π/4 = +45°` 绕 `panda_link8` Z 轴）：

```bash
export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_bringup franka_read_only.launch.py \
  robot_ip:=172.16.1.2 gripper_type:=adaptive_tactile
```

如需同时在 RViz 中查看真机状态与 D435i 点云（需先插好 D435i USB）：

```bash
ros2 launch franka_bringup panda_d435i_rviz.launch.py robot_ip:=172.16.1.2
```

- 确认 RViz 中 `panda_gripper_d435i_link`、夹爪指尖方向与实物一致；若物理装配角度不同，可通过 `gripper_yaw:=<弧度>` 调整。
- 实测中请确保**同时只有一个 FCI 客户端**连接 Panda；进入下一步控制前先 `Ctrl+C` 结束只读会话。

---

## 2. Franka Desk 末端负载（End-Effector / Load）配置

> [!IMPORTANT]
> 装上自适应触觉夹爪与 D435i 后，法兰不再是 `0 kg`。**上真机激活控制前，必须在 Franka Desk 的 End-Effector / Load 页面填入正确的质量、质心与惯量**（并保留 `set_default_robot_parameters:=false`），否则重力补偿偏差会导致下坠或触发力矩保护。

下表数值来自 [specs.yaml](../../adaptive_tactile_gripper_description/config/specs.yaml) 中 `franka_desk_payload`（双侧 `pts_2_0`，名义抓取位 `q_drive = 0.75 rad`）。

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
export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_moveit_config tactile_panda_moveit.launch.py robot_ip:=172.16.1.2
```

- RViz 默认以 **`panda_manipulator`** 作为规划组，末端交互球位于 **`panda_gripper_tcp`**（法兰前方 `145.55 mm`），默认速度/加速度缩放为 **`0.05`**。
- 触觉夹爪、相机及支架的碰撞几何默认外扩 **5 mm**（`gripper_safety_distance:=0.005`，单位为米）。沿开合轴只向指背扩展，PTS 触点球保持原尺寸。MoveIt、只读显示和 D435i 预览使用相同默认值。
- 该参数只改变 URDF 碰撞几何。切换到阻抗控制后，受力偏移可能超过 5 mm。近桌操作前请核对[工作台场景](#5-可配置工作台避障场景moveit-planning-scene)、实际指尖位置和受力偏移。

#### 核对夹爪开度

同机运行时，`tactile_grasp` 和 Panda 各自在独立终端加载自己的环境，使用相同的通信域和发现范围。真机和仿真分域运行。`tactile_grasp` 的 `force_tracking` 自动启动只读同步节点。若只启动了独立电机驱动，可在 `tactile_grasp` 根目录单独运行一次以下命令。

```bash
source scripts/env.bash
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python -B -m tactile_grasp.ros.gripper_joint_states
```

- 在 Panda 终端用 `ros2 topic echo /panda_gripper/joint_states --once` 查看下一帧。驱动角和两个销轴角以弧度表示，`panda_gripper_left_finger_slide` 为单指闭合位移（米），右滑块由 URDF 自动跟随。
- 该节点只转换有效电机反馈。未收到首帧时模型默认全开，失能后反馈可能过期，断流后 MoveIt 会保留上次开度。请直接检查夹爪话题是否更新，合并后的 `/joint_states` 仍会随机械臂持续发布。

### 3.2 现场确认与激活控制器

确认工作空间清空、物理急停按钮在手边可立即拍下后，在同域另一终端激活轨迹控制器：

```bash
export ROS_DOMAIN_ID=72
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
export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_bringup d435i.launch.py
```

- 默认发布命名空间为 `camera`，节点名为 `panda_gripper_d435i`，与 URDF 中的 `panda_gripper_d435i_link` 严格对应，并且 URDF 默认设置 `use_nominal_extrinsics:=false`，将内参/光学帧 TF 交给 `realsense2_camera` 唯一发布，避免 TF 冲突。
- 若多台传感器与 1000 Hz `ros2_control` 同机运行造成 CPU 紧张，可在参数中按需关闭 `pointcloud.enable:=false` 或降低深度分辨率。

---

## 5. 可配置工作台避障场景（MoveIt Planning Scene）

默认 `load_workspace_scene:=false`，启动时不会自动加入[示例工作台](../../packages/franka_moveit_config/config/workspace_scene.yaml)。示例桌板为 1200 × 1000 × 50 mm，顶面与 `panda_link0` 的 Z=0 对齐，底座中心距后缘 250 mm。四个共面碰撞盒在底座周围留出 300 × 200 mm 的安装区，该区域没有桌板碰撞检测。旧版下层平面 `base_floor` 默认停用。

双侧 PTS 2.0 竖直朝下时，指体的名义碰撞盒比 `panda_gripper_tcp` 低约 14.3 mm。加上默认 5 mm 外扩，TCP 在水平桌面上方约 19.3 mm 时碰撞盒与桌面相切。该值仅适用于上述模型和姿态，真机还需考虑标定误差和受力偏移。

```bash
ros2 launch franka_moveit_config tactile_panda_moveit.launch.py \
  robot_ip:=172.16.1.2 load_workspace_scene:=true
```

- 上真机前请按实验室实测尺寸修改 `workspace_scene.yaml` 中的桌面高度/范围（以及可选的 `back_wall` / `left_guard` / `right_guard`）。
- 也可以在 MoveIt 运行期间在线加载或清空场景：

```bash
ros2 run franka_moveit_config publish_workspace_scene.py
ros2 run franka_moveit_config publish_workspace_scene.py --clear
```

---

## 6. 实时笛卡尔 / 关节阻抗控制与 MoveIt 模式切换

`tactile_panda_moveit.launch.py` 在真机模式下会自动加载：

- `panda_arm_controller`（MoveIt 轨迹跟踪，初始 `inactive`）
- `multi_mode_controller`（内置 `panda_joint_impedance_controller` 与 `panda_cartesian_impedance_controller`，初始 `inactive`）
- `franka_robot_state_broadcaster`（60 Hz 发布 `/franka_robot_state_broadcaster/robot_state`）

### 6.1 Franka Desk `F_T_EE` 控点说明

`libfranka` 实时阻抗控制读取的是机械臂返回的 `O_T_EE`：

- 如果 **Franka Desk** 中的 End-Effector 变换 `F_T_EE` 仍为单位阵，则笛卡尔阻抗的控点是法兰面 `panda_link8`。
- 若希望笛卡尔阻抗直接以指尖中心 **`panda_gripper_tcp`** 为控点，请在 Franka Desk 将 `F_T_EE` 设为相对法兰平移 `[0, 0, 0.14555] m`、绕 Z 轴旋转 **`+45°`**。

### 6.2 使用 `pixi run ctl` 切换模式与微调运动

在保持同 `ROS_DOMAIN_ID` 下使用 `pixi run status` 与 `pixi run ctl`（实现见 [panda_ctl.py](../../tools/ctl/panda_ctl.py)）：

```bash
export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# 1. 查看当前控制器、活跃 controllet、关节角、O_T_EE 与错误状态
pixi run status

# 2. 切到 MoveIt 轨迹模式（自动停用 multi_mode_controller）
pixi run ctl mode moveit

# 3. 切到实时笛卡尔阻抗模式（自动停用 panda_arm_controller，初始保持当前位姿）
pixi run ctl mode cartesian-impedance

# 4. 在线调节刚度（例：Z 向调软为 150 N/m，XY 为 400 N/m）
pixi run ctl set-cartesian-stiffness --trans 400 400 150 --rot 20 --damping 0.8 --nullspace 10

# 5. 平滑相对位姿微调（最小加加速度插值流式下发，安全上限默认 8 cm / 0.15 rad）
pixi run ctl cartesian-delta --dz 0.02 --duration 2.0

# 6. 切到实时关节阻抗模式并缩放刚度 / 微调单关节
pixi run ctl mode joint-impedance
pixi run ctl set-joint-stiffness --scale 0.5
pixi run ctl joint-delta --joint 7 --delta 0.05 --duration 2.0

# 7. 停用全部运动控制器 / 碰撞反射后错误恢复
pixi run ctl mode idle
pixi run ctl recover
```

### 6.3 只读记录一次模式切换

在已经启动上述单臂 MoveIt 会话、两个运动控制器均已加载且状态广播正常时，在另一个终端运行：

```bash
export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run ctl record-switch --expect cartesian-impedance
```

等到出现“基线已记录”后，再由操作人员在原控制终端按实验计划执行一次切换。
记录器只订阅状态和查询控制器，`--expect` 仅用于核对目标。它不会切换模式、下发运动或在退出时停用控制器。
如果已经处于指定模式，记录器会提示并退出。省略 `--expect` 可观察任意一次模式变化。

默认保留切换前 2 秒、切换后 3 秒作为分析窗口，基线建立后最多等待 60 秒。
用 `--before`、`--after`、`--wait` 调整秒数。观察期间的全部原始帧均保存在
`experiments/mode_switch/时间戳/data/`。查看同目录上一级的 `report.md`，
重点检查模式序列、帧间隔、末端位姿偏移与力矩变化。详见[指标定义和离线重算](experiments.md#单臂模式切换)。
