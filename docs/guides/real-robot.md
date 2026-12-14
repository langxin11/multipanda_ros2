# 真机单臂 Panda 操作与安全指南

本指南适用于未装夹爪或使用标准配置的单臂 Franka Panda 真机（ROS 2 Jazzy / `libfranka 0.9.2`）。

> 若机械臂装配了 **DM4310 自适应触觉夹爪与机载 D435i**，请直接使用专用实操与负载核对指南：[真机触觉夹爪 + D435i 指南](real-tactile-panda.md)。

## 前置条件

- Panda 系统版本需与 `libfranka 0.9.2` 匹配、已启用 FCI，宿主机具备实时调度权限和满足 1 kHz 控制周期的直连网络（Docker 共用宿主机内核，实时内核同样需在 Ubuntu 宿主机配置）。
- 以下命令在仓库根目录的 `pixi shell`、`./panda shell` 或 `./panda --docker shell` 中执行；同一会话的每个终端均需设置相同的 `ROS_DOMAIN_ID` 和发现范围。
- **同一时刻只允许一个 FCI 客户端连接机器人**；切换入口前先 `Ctrl+C` 停止上一个真机进程。
- 自动验证脚本不连接真机，仿真通过不代表真机实时性能通过；迁移后的真机行为必须在实际硬件上按最小步幅验证。

---

## 1. 无夹爪 Panda：只读状态与 RViz

首次连接真机建议先使用只读入口。它以约 30 Hz 读取 FCI 状态，发布七关节 `/joint_states` 并由 `robot_state_publisher` 生成 TF，在 RViz 中显示无夹爪模型。它不加载 `controller_manager`、运动控制器或夹爪节点，也不写入阻抗、碰撞阈值或负载参数。

```bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_bringup franka_read_only.launch.py robot_ip:=172.16.1.2
```

- 按实际设备替换 `robot_ip`。示例使用 `ROS_DOMAIN_ID=172` 与默认仿真域（181）隔离；无桌面环境可加 `use_rviz:=false`。
- 在同域另一终端检查关节反馈：

```bash
ros2 topic echo /joint_states --once
```

- 按 `Ctrl+C` 或关闭 RViz 窗口即可结束会话。此入口不能用于执行运动。
- Panda 系统 4.2.2 / FCI 服务端 5 / libfranka 0.9.2 的只读链路已实测，见[验证记录](../validation/README.md#真机只读补充验证2026-11-04)。

---

## 2. 真机 MoveIt 控制入口（推荐）

先关闭上面的只读会话，再启动单臂无夹爪 MoveIt：

```bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch franka_moveit_config moveit.launch.py \
  robot_ip:=172.16.1.2 load_gripper:=false
```

该入口默认保留机器人现有 Franka Desk 参数（`set_default_robot_parameters:=false`），并将轨迹控制器 `panda_arm_controller` 加载为 `inactive`：此时可观察真实姿态与规划，但不会执行运动。

### 安全激活与执行步骤

1. 现场确认工作空间清空、人员在机器人旁且**物理停止装置可立即拍下**。
2. 在同域另一终端激活轨迹控制器（激活即进入姿态保持控制）：

```bash
export ROS_DOMAIN_ID=172
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 control set_controller_state panda_arm_controller active
```

3. 核对 RViz 参数：默认规划组为 `panda_arm`，配置的速度/加速度缩放均为 `0.05`；若插件界面恢复为 `0.10`，请手动调回 `0.05`。
4. 首次从 `<current>` 出发，仅小幅调整末端目标（约 1 cm），先点 **Plan** 检查整条轨迹，再点 **Execute**。规划场景不会自动感知现实障碍物，界面 Stop 不能替代物理停止装置。
5. 结束时先停用控制器，再 `Ctrl+C` 停止 launch：

```bash
ros2 control set_controller_state panda_arm_controller inactive
```

- 常用可选参数：
  - `arm_controller_active:=true`：启动时直接激活控制器（仅在现场确认准备就绪后使用）。
  - `set_default_robot_parameters:=true`：恢复旧入口在初始化时写入默认阻抗/碰撞阈值的行为（默认 `false`）。
- 跑通单臂真机 MoveIt 后，可结合独立的[真机画圆流程](../../packages/franka_learning_demos/README.md#真机画圆)做轨迹跟踪测试。

### 基础 Bringup 入口

基础控制入口仍保留：

```bash
ros2 launch franka_bringup franka.launch.py robot_ip:=172.16.1.2
```

注意：该入口在硬件初始化时会写入默认阻抗与碰撞阈值，行为与上述只读入口及 MoveIt 默认安全态不同。

---

## 3. `libfranka` 笛卡尔阻抗体验

`cartesian_impedance_demo` 改编自 [libfranka 0.9.2 官方示例](https://github.com/frankarobotics/libfranka/blob/0.9.2/examples/cartesian_impedance_control.cpp)，直接调用 `libfranka`，不经过 MoveIt 或 `ros2_control`。运行前先停止其他真机 FCI 客户端：

```bash
# 仅查看状态，不启用控制
ros2 run franka_control2 cartesian_impedance_demo 172.16.1.2 --check

# 等待现场确认回车后进入阻抗控制
ros2 run franka_control2 cartesian_impedance_demo 172.16.1.2
```

- 保留平移刚度 150 N/m、旋转刚度 10 Nm/rad 与弹簧阻尼控制律，但不调用 `setDefaultBehavior`，不提高碰撞阈值或修改负载参数。
- 以第一个控制周期的实际末端位姿为平衡点，不先移动到预设姿态；无零空间姿态控制，不保证肘部静止，也不是自由拖动示教模式。
- 回车前确认空间无障碍、物理停止装置可用；避免握住关节或进入夹挤区。开始后轻推末端可感受回复力，`Ctrl+C` 请求退出，最长 60 秒自动结束（独立线程每秒刷新进度条，实时回调不打印日志）。
- 编译、取消路径与现场 60 秒运行记录见[验证记录](../validation/README.md#笛卡尔阻抗体验用户现场验证2026-11-04)。
