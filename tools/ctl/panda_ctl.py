#!/usr/bin/env python3
# Copyright 2026 multipanda_ros2 contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""CLI helper for safe single-arm Panda mode switching and impedance control."""

import argparse
import math
import sys
import time
from collections.abc import Sequence

ROBOT_MODE_NAMES = {
    0: 'OTHER',
    1: 'IDLE',
    2: 'MOVE',
    3: 'GUIDING',
    4: 'REFLEX',
    5: 'USER_STOPPED',
    6: 'AUTOMATIC_ERROR_RECOVERY',
}

PANDA_JOINT_LIMITS = [
    (-2.8973, 2.8973),
    (-1.7628, 1.7628),
    (-2.8973, 2.8973),
    (-3.0718, -0.0698),
    (-2.8973, 2.8973),
    (-0.0175, 3.7525),
    (-2.8973, 2.8973),
]

CONTROL_MODES = ['idle', 'moveit', 'joint-impedance', 'cartesian-impedance']


def normalize_quat_xyzw(
    qx: float, qy: float, qz: float, qw: float
) -> tuple[float, float, float, float]:
    """Normalize an (x, y, z, w) quaternion."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        raise ValueError('Quaternion norm is near zero')
    return (qx / norm, qy / norm, qz / norm, qw / norm)


def pose_from_o_t_ee(
    o_t_ee_col_major: Sequence[float],
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """Extract (position_xyz, quat_xyzw) from libfranka's 16-element column-major O_T_EE."""
    if len(o_t_ee_col_major) != 16:
        raise ValueError(f'Expected 16 elements in O_T_EE, got {len(o_t_ee_col_major)}')
    m = [float(v) for v in o_t_ee_col_major]
    if not all(math.isfinite(v) for v in m):
        raise ValueError('O_T_EE contains non-finite entries')

    px, py, pz = m[12], m[13], m[14]
    # Column-major 3x3 rotation block:
    r00, r10, r20 = m[0], m[1], m[2]
    r01, r11, r21 = m[4], m[5], m[6]
    r02, r12, r22 = m[8], m[9], m[10]

    trace = r00 + r11 + r22
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        qw = 0.25 * s
        qx = (r21 - r12) / s
        qy = (r02 - r20) / s
        qz = (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = 2.0 * math.sqrt(1.0 + r00 - r11 - r22)
        qw = (r21 - r12) / s
        qx = 0.25 * s
        qy = (r01 + r10) / s
        qz = (r02 + r20) / s
    elif r11 > r22:
        s = 2.0 * math.sqrt(1.0 + r11 - r00 - r22)
        qw = (r02 - r20) / s
        qx = (r01 + r10) / s
        qy = 0.25 * s
        qz = (r12 + r21) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r22 - r00 - r11)
        qw = (r10 - r01) / s
        qx = (r02 + r20) / s
        qy = (r12 + r21) / s
        qz = 0.25 * s

    return ((px, py, pz), normalize_quat_xyzw(qx, qy, qz, qw))


def rpy_to_quat_xyzw(
    roll: float, pitch: float, yaw: float
) -> tuple[float, float, float, float]:
    """Convert ZYX Euler angles (roll, pitch, yaw) in rad to normalized (x, y, z, w)."""
    cr = math.cos(0.5 * roll)
    sr = math.sin(0.5 * roll)
    cp = math.cos(0.5 * pitch)
    sp = math.sin(0.5 * pitch)
    cy = math.cos(0.5 * yaw)
    sy = math.sin(0.5 * yaw)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return normalize_quat_xyzw(qx, qy, qz, qw)


def quat_to_rpy_xyz(
    qx: float, qy: float, qz: float, qw: float
) -> tuple[float, float, float]:
    """Convert (x, y, z, w) quaternion to ZYX Euler angles (roll, pitch, yaw) in rad."""
    qx, qy, qz, qw = normalize_quat_xyzw(qx, qy, qz, qw)
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(0.5 * math.pi, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def quat_mul_xyzw(
    q_a: Sequence[float], q_b: Sequence[float]
) -> tuple[float, float, float, float]:
    """Multiply two (x, y, z, w) quaternions."""
    ax, ay, az, aw = q_a
    bx, by, bz, bw = q_b
    return normalize_quat_xyzw(
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_angle_distance(q_a: Sequence[float], q_b: Sequence[float]) -> float:
    """Return shortest angular distance in radians between two (x, y, z, w) quaternions."""
    ax, ay, az, aw = normalize_quat_xyzw(*q_a)
    bx, by, bz, bw = normalize_quat_xyzw(*q_b)
    dot = abs(ax * bx + ay * by + az * bz + aw * bw)
    dot = min(1.0, max(-1.0, dot))
    return 2.0 * math.acos(dot)


def slerp_xyzw(
    q0: Sequence[float], q1: Sequence[float], alpha: float
) -> tuple[float, float, float, float]:
    """Shortest-arc SLERP between two (x, y, z, w) quaternions for alpha in [0, 1]."""
    x0, y0, z0, w0 = normalize_quat_xyzw(*q0)
    x1, y1, z1, w1 = normalize_quat_xyzw(*q1)
    a = min(1.0, max(0.0, float(alpha)))

    dot = x0 * x1 + y0 * y1 + z0 * z1 + w0 * w1
    if dot < 0.0:
        x1, y1, z1, w1 = -x1, -y1, -z1, -w1
        dot = -dot

    if dot > 0.9995:
        return normalize_quat_xyzw(
            x0 + a * (x1 - x0),
            y0 + a * (y1 - y0),
            z0 + a * (z1 - z0),
            w0 + a * (w1 - w0),
        )

    theta_0 = math.acos(min(1.0, max(-1.0, dot)))
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * a
    s0 = math.sin(theta_0 - theta) / sin_theta_0
    s1 = math.sin(theta) / sin_theta_0
    return normalize_quat_xyzw(
        s0 * x0 + s1 * x1,
        s0 * y0 + s1 * y1,
        s0 * z0 + s1 * z1,
        s0 * w0 + s1 * w1,
    )


def min_jerk_profile(s: float) -> tuple[float, float]:
    """Return (position_scale, d_pos_ds) for normalized time s in [0, 1]."""
    u = min(1.0, max(0.0, float(s)))
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    u5 = u4 * u
    pos_scale = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
    vel_scale = 30.0 * u2 - 60.0 * u3 + 30.0 * u4
    return (pos_scale, vel_scale)


def expand_values(values: Sequence[float], count: int, label: str) -> list[float]:
    """Expand 1 value to `count` copies or validate exact length `count`."""
    nums = [float(v) for v in values]
    if not all(math.isfinite(v) for v in nums):
        raise ValueError(f'{label} contains non-finite values')
    if len(nums) == 1:
        return nums * count
    if len(nums) == count:
        return nums
    raise ValueError(f'{label} expects 1 or {count} values, got {len(nums)}')


def build_cartesian_stiffness_matrix(
    trans_3: Sequence[float], rot_3: Sequence[float]
) -> list[float]:
    """Build 36-element column-major diagonal stiffness matrix with safety bounds."""
    trans = expand_values(trans_3, 3, 'translational stiffness')
    rot = expand_values(rot_3, 3, 'rotational stiffness')
    for idx, k in enumerate(trans):
        if k < 0.0 or k > 3000.0:
            raise ValueError(f'trans[{idx}]={k} outside [0, 3000] N/m')
    for idx, k in enumerate(rot):
        if k < 0.0 or k > 300.0:
            raise ValueError(f'rot[{idx}]={k} outside [0, 300] Nm/rad')
    diag = trans + rot
    mat = [0.0] * 36
    for i, val in enumerate(diag):
        mat[i * 6 + i] = val
    return mat


def _active_errors_list(errors_msg) -> list[str]:
    active = []
    for slot in getattr(errors_msg, '__slots__', []):
        field = slot.lstrip('_')
        if getattr(errors_msg, field, False):
            active.append(field)
    return active


class _PandaCtlClient:
    """Thin rclpy wrapper around controller_manager, MMC, and Franka services."""

    def __init__(self, timeout_s: float = 10.0):
        import rclpy
        from franka_msgs.msg import FrankaState
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState

        self._rclpy = rclpy
        self.timeout_s = timeout_s
        rclpy.init()
        self.node = rclpy.create_node('panda_ctl')
        self.latest_joint_state: JointState | None = None
        self.latest_franka_state: FrankaState | None = None
        self.node.create_subscription(
            JointState, '/joint_states', self._on_joint_state, qos_profile_sensor_data
        )
        self.node.create_subscription(
            FrankaState,
            '/franka_robot_state_broadcaster/robot_state',
            self._on_franka_state,
            qos_profile_sensor_data,
        )

    def _on_joint_state(self, msg) -> None:
        self.latest_joint_state = msg

    def _on_franka_state(self, msg) -> None:
        self.latest_franka_state = msg

    def close(self) -> None:
        self.node.destroy_node()
        self._rclpy.shutdown()

    def call_service(self, srv_type, name: str, request, timeout_s: float | None = None):
        wait_s = self.timeout_s if timeout_s is None else timeout_s
        cli = self.node.create_client(srv_type, name)
        try:
            if not cli.wait_for_service(timeout_sec=wait_s):
                raise RuntimeError(f'Service unavailable: {name}')
            fut = cli.call_async(request)
            deadline = time.monotonic() + wait_s
            while time.monotonic() < deadline and not fut.done():
                self._rclpy.spin_once(self.node, timeout_sec=0.05)
            if not fut.done():
                raise TimeoutError(f'Service call timed out: {name}')
            return fut.result()
        finally:
            self.node.destroy_client(cli)

    def list_controllers(self) -> dict:
        from controller_manager_msgs.srv import ListControllers

        reply = self.call_service(
            ListControllers,
            '/controller_manager/list_controllers',
            ListControllers.Request(),
        )
        return {c.name: c.state for c in reply.controller}

    def switch_controllers(self, activate: list[str], deactivate: list[str]) -> None:
        from controller_manager_msgs.srv import SwitchController

        if not activate and not deactivate:
            return
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.STRICT
        req.timeout.sec = int(max(5, math.ceil(self.timeout_s)))
        reply = self.call_service(
            SwitchController, '/controller_manager/switch_controller', req
        )
        if not reply.ok:
            raise RuntimeError(
                f'switch_controller failed (activate={activate}, deactivate={deactivate})'
            )

    def get_mmc_controllers(self) -> list[tuple[str, list[str]]]:
        from multi_mode_control_msgs.srv import GetControllers

        reply = self.call_service(
            GetControllers,
            '/multi_mode_controller/get_controllers',
            GetControllers.Request(),
        )
        return [(c.name, list(c.resources)) for c in reply.controllers]

    def set_mmc_controller(self, controllet_name: str, arm_id: str = 'panda') -> None:
        from multi_mode_control_msgs.msg import Controller
        from multi_mode_control_msgs.srv import SetControllers

        req = SetControllers.Request()
        req.controllers = [Controller(name=controllet_name, resources=[arm_id])]
        self.call_service(SetControllers, '/multi_mode_controller/set_controllers', req)

    def read_franka_state(self, wait_s: float = 2.0):
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline and self.latest_franka_state is None:
            self._rclpy.spin_once(self.node, timeout_sec=0.05)
        if self.latest_franka_state is not None:
            return self.latest_franka_state

        from multi_mode_control_msgs.srv import GetRobotStates

        reply = self.call_service(
            GetRobotStates, '/panda/get_robot_states', GetRobotStates.Request(), timeout_s=wait_s
        )
        if not reply.states:
            raise RuntimeError(
                'Unable to read FrankaState from broadcaster or /panda/get_robot_states'
            )
        return reply.states[0]

    def read_joint_positions(self, wait_s: float = 2.0) -> list[float] | None:
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline and self.latest_joint_state is None:
            self._rclpy.spin_once(self.node, timeout_sec=0.05)
        if self.latest_joint_state is None:
            return None
        name_map = dict(
            zip(self.latest_joint_state.name, self.latest_joint_state.position)
        )
        names = [f'panda_joint{i}' for i in range(1, 8)]
        if all(n in name_map for n in names):
            return [float(name_map[n]) for n in names]
        return None


def _cmd_status(client: _PandaCtlClient, _args) -> int:
    controllers = client.list_controllers()
    print('ros2_control controllers:')
    for name in sorted(controllers):
        print(f'  - {name}: {controllers[name]}')

    if 'multi_mode_controller' in controllers:
        try:
            mmc_active = client.get_mmc_controllers()
            print('multi_mode_controller controllets:')
            for cname, res in mmc_active:
                print(f'  - {cname}: {res}')
        except Exception as exc:  # noqa: BLE001
            print(f'multi_mode_controller controllets: unavailable ({exc})')

    try:
        fs = client.read_franka_state(wait_s=1.5)
        pos, quat = pose_from_o_t_ee(fs.o_t_ee)
        rpy = quat_to_rpy_xyz(*quat)
        mode_str = ROBOT_MODE_NAMES.get(fs.robot_mode, str(fs.robot_mode))
        errs = _active_errors_list(fs.current_errors)
        print(f'robot_mode: {mode_str}')
        print(f'current_errors: {errs if errs else "none"}')
        print('joints (rad): [' + ', '.join(f'{v:.4f}' for v in fs.q) + ']')
        print(
            f'O_T_EE pos (m): [{pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f}]  '
            f'rpy (rad): [{rpy[0]:.4f}, {rpy[1]:.4f}, {rpy[2]:.4f}]'
        )
    except Exception as exc:  # noqa: BLE001
        joints = client.read_joint_positions(wait_s=1.0)
        if joints is not None:
            print('joints (rad): [' + ', '.join(f'{v:.4f}' for v in joints) + ']')
        print(f'FrankaState unavailable: {exc}')
    return 0


def _cmd_mode(client: _PandaCtlClient, args) -> int:
    target = args.target_mode
    controllers = client.list_controllers()
    arm_state = controllers.get('panda_arm_controller')
    mmc_state = controllers.get('multi_mode_controller')

    if target == 'idle':
        to_deactivate = [
            name for name in ('panda_arm_controller', 'multi_mode_controller')
            if controllers.get(name) == 'active'
        ]
        client.switch_controllers(activate=[], deactivate=to_deactivate)
        print('Switched to idle (all motion controllers inactive).')
        return 0

    if target == 'moveit':
        if arm_state is None:
            raise RuntimeError('panda_arm_controller is not loaded')
        if arm_state != 'active':
            deact = ['multi_mode_controller'] if mmc_state == 'active' else []
            client.switch_controllers(activate=['panda_arm_controller'], deactivate=deact)
        print('Switched to MoveIt mode (panda_arm_controller active).')
        return 0

    if mmc_state is None:
        raise RuntimeError(
            'multi_mode_controller is not loaded (not available on mock_components)'
        )

    controllet = (
        'panda_cartesian_impedance_controller'
        if target == 'cartesian-impedance'
        else 'panda_joint_impedance_controller'
    )
    client.set_mmc_controller(controllet, arm_id='panda')
    if mmc_state != 'active':
        deact = ['panda_arm_controller'] if arm_state == 'active' else []
        client.switch_controllers(activate=['multi_mode_controller'], deactivate=deact)

    controllers_after = client.list_controllers()
    mmc_after = client.get_mmc_controllers()
    if controllers_after.get('multi_mode_controller') != 'active':
        raise RuntimeError(f'multi_mode_controller failed to activate: {controllers_after}')
    if not any(name == controllet for name, _res in mmc_after):
        raise RuntimeError(f'Controllet {controllet} not active: {mmc_after}')
    print(f'Switched to {target} ({controllet} active).')
    return 0


def _cmd_set_cartesian_stiffness(client: _PandaCtlClient, args) -> int:
    from multi_mode_control_msgs.srv import SetCartesianImpedance

    if args.nullspace < 0.0 or args.nullspace > 100.0:
        raise ValueError(f'nullspace stiffness {args.nullspace} outside [0, 100]')
    damping = expand_values(args.damping, 6, 'damping')
    for idx, d in enumerate(damping):
        if d < 0.0 or d > 2.0:
            raise ValueError(f'damping[{idx}]={d} outside [0, 2]')
    stiffness = build_cartesian_stiffness_matrix(args.trans, args.rot)

    req = SetCartesianImpedance.Request()
    req.stiffness = stiffness
    req.damping_ratio = damping
    req.nullspace_stiffness = float(args.nullspace)
    client.call_service(
        SetCartesianImpedance,
        '/panda/panda_cartesian_impedance_controller/parameters',
        req,
    )
    print(
        f'Updated Cartesian impedance: trans={expand_values(args.trans, 3, "trans")}, '
        f'rot={expand_values(args.rot, 3, "rot")}, damping={damping}, '
        f'nullspace={args.nullspace}'
    )
    return 0


def _cmd_set_joint_stiffness(client: _PandaCtlClient, args) -> int:
    from multi_mode_control_msgs.srv import SetJointImpedance

    if not math.isfinite(args.scale) or args.scale < 0.0 or args.scale > 1.5:
        raise ValueError(f'stiffness scale {args.scale} outside [0, 1.5]')
    req = SetJointImpedance.Request()
    req.stiffness_scale = float(args.scale)
    client.call_service(
        SetJointImpedance,
        '/panda/panda_joint_impedance_controller/parameters',
        req,
    )
    print(f'Updated joint impedance stiffness_scale={args.scale}')
    return 0


def _require_controllet_active(client: _PandaCtlClient, controllet: str) -> None:
    controllers = client.list_controllers()
    if controllers.get('multi_mode_controller') != 'active':
        raise RuntimeError(
            'multi_mode_controller is not active; run `./panda ctl mode ...` first'
        )
    active = [c for c, _r in client.get_mmc_controllers()]
    if controllet not in active:
        raise RuntimeError(
            f'{controllet} is not active (active={active}); switch mode first'
        )


def _cmd_cartesian_delta(client: _PandaCtlClient, args) -> int:
    from multi_mode_control_msgs.msg import CartesianImpedanceGoal

    _require_controllet_active(client, 'panda_cartesian_impedance_controller')
    if args.duration < 0.5:
        raise ValueError(f'duration {args.duration}s is below safe minimum 0.5s')
    if args.rate < 10.0 or args.rate > 200.0:
        raise ValueError(f'rate {args.rate} Hz outside [10, 200]')

    trans_norm = math.sqrt(args.dx * args.dx + args.dy * args.dy + args.dz * args.dz)
    if trans_norm > args.max_trans:
        raise ValueError(
            f'Translation norm {trans_norm:.4f} m exceeds --max-trans {args.max_trans:.4f} m'
        )
    q_delta = rpy_to_quat_xyzw(args.droll, args.dpitch, args.dyaw)
    rot_angle = quat_angle_distance((0.0, 0.0, 0.0, 1.0), q_delta)
    if rot_angle > args.max_rot:
        raise ValueError(
            f'Rotation angle {rot_angle:.4f} rad exceeds --max-rot {args.max_rot:.4f} rad'
        )

    fs = client.read_franka_state(wait_s=2.0)
    p0, q0 = pose_from_o_t_ee(fs.o_t_ee)
    q_n0 = [float(v) for v in fs.q]
    p1 = (p0[0] + args.dx, p0[1] + args.dy, p0[2] + args.dz)
    q1 = quat_mul_xyzw(q_delta, q0)

    pub = client.node.create_publisher(
        CartesianImpedanceGoal,
        '/panda/panda_cartesian_impedance_controller/desired_pose',
        10,
    )
    try:
        deadline = time.monotonic() + 3.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            client._rclpy.spin_once(client.node, timeout_sec=0.05)
        if pub.get_subscription_count() == 0:
            raise RuntimeError(
                'No subscriber on /panda/panda_cartesian_impedance_controller/desired_pose'
            )

        steps = max(2, round(args.duration * args.rate))
        dt = args.duration / steps
        t_start = time.monotonic()
        for step in range(1, steps + 1):
            s = step / float(steps)
            pos_scale, _ = min_jerk_profile(s)
            pt = (
                p0[0] + pos_scale * (p1[0] - p0[0]),
                p0[1] + pos_scale * (p1[1] - p0[1]),
                p0[2] + pos_scale * (p1[2] - p0[2]),
            )
            qt = slerp_xyzw(q0, q1, pos_scale)
            msg = CartesianImpedanceGoal()
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pt
            (
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ) = qt
            msg.q_n = q_n0
            pub.publish(msg)
            client._rclpy.spin_once(client.node, timeout_sec=0.0)
            target_t = t_start + step * dt
            sleep_s = target_t - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        print(
            f'Completed Cartesian impedance delta: '
            f'[{args.dx:+.4f}, {args.dy:+.4f}, {args.dz:+.4f}] m over {args.duration:.2f}s'
        )
        return 0
    finally:
        client.node.destroy_publisher(pub)


def _cmd_joint_delta(client: _PandaCtlClient, args) -> int:
    from multi_mode_control_msgs.msg import JointGoal

    _require_controllet_active(client, 'panda_joint_impedance_controller')
    if args.joint < 1 or args.joint > 7:
        raise ValueError(f'--joint must be in 1..7, got {args.joint}')
    if args.duration < 0.5:
        raise ValueError(f'duration {args.duration}s is below safe minimum 0.5s')
    if abs(args.delta) > args.max_delta:
        raise ValueError(
            f'|delta|={abs(args.delta):.4f} rad exceeds --max-delta {args.max_delta:.4f} rad'
        )

    fs = client.read_franka_state(wait_s=2.0)
    q0 = [float(v) for v in fs.q]
    idx = args.joint - 1
    target_val = q0[idx] + args.delta
    low, high = PANDA_JOINT_LIMITS[idx]
    if target_val < low + 0.02 or target_val > high - 0.02:
        raise ValueError(
            f'Target panda_joint{args.joint}={target_val:.4f} too close to limits [{low}, {high}]'
        )

    pub = client.node.create_publisher(
        JointGoal, '/panda/panda_joint_impedance_controller/desired_pose', 10
    )
    try:
        deadline = time.monotonic() + 3.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            client._rclpy.spin_once(client.node, timeout_sec=0.05)
        if pub.get_subscription_count() == 0:
            raise RuntimeError(
                'No subscriber on /panda/panda_joint_impedance_controller/desired_pose'
            )

        steps = max(2, round(args.duration * args.rate))
        dt = args.duration / steps
        t_start = time.monotonic()
        for step in range(1, steps + 1):
            s = step / float(steps)
            pos_scale, vel_scale = min_jerk_profile(s)
            q_cmd = list(q0)
            qd_cmd = [0.0] * 7
            q_cmd[idx] = q0[idx] + pos_scale * args.delta
            qd_cmd[idx] = (vel_scale * args.delta / args.duration) if step < steps else 0.0
            msg = JointGoal()
            msg.q = q_cmd
            msg.qd = qd_cmd
            pub.publish(msg)
            client._rclpy.spin_once(client.node, timeout_sec=0.0)
            target_t = t_start + step * dt
            sleep_s = target_t - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        print(
            f'Completed joint impedance delta: panda_joint{args.joint} '
            f'{args.delta:+.4f} rad over {args.duration:.2f}s'
        )
        return 0
    finally:
        client.node.destroy_publisher(pub)


def _cmd_recover(client: _PandaCtlClient, _args) -> int:
    from franka_msgs.srv import ErrorRecovery

    reply = client.call_service(
        ErrorRecovery,
        '/panda_error_recovery_service_server/error_recovery',
        ErrorRecovery.Request(),
    )
    if not reply.success:
        raise RuntimeError(f'Error recovery failed: {reply.error}')
    print('Franka error recovery succeeded.')
    return 0


def build_parser() -> argparse.ArgumentParser:
    """Construct the CLI argument parser."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--timeout', type=float, default=10.0, help='ROS service timeout in seconds'
    )
    sub = parser.add_subparsers(dest='command', required=True)

    sub.add_parser('status', help='Show controllers, controllets, joints, and O_T_EE pose')

    record = sub.add_parser('record-switch', help='Observe one external mode change (read only)')
    record.add_argument(
        '--expect', choices=CONTROL_MODES, help='Expected destination, never commanded'
    )
    record.add_argument('--before', type=float, default=2.0, help='Baseline seconds (default 2)')
    record.add_argument('--after', type=float, default=3.0, help='Follow-up seconds (default 3)')
    record.add_argument('--wait', type=float, default=60.0, help='Seconds to wait after baseline')

    p_mode = sub.add_parser('mode', help='Switch active Panda control mode')
    p_mode.add_argument(
        'target_mode',
        choices=CONTROL_MODES,
    )

    p_cart_k = sub.add_parser(
        'set-cartesian-stiffness', help='Update Cartesian impedance stiffness and damping'
    )
    p_cart_k.add_argument(
        '--trans', type=float, nargs='+', default=[400.0],
        help='1 or 3 translational stiffness values (N/m, [0..3000])',
    )
    p_cart_k.add_argument(
        '--rot', type=float, nargs='+', default=[20.0],
        help='1 or 3 rotational stiffness values (Nm/rad, [0..300])',
    )
    p_cart_k.add_argument(
        '--damping', type=float, nargs='+', default=[0.8],
        help='1 or 6 damping ratios ([0..2])',
    )
    p_cart_k.add_argument(
        '--nullspace', type=float, default=10.0,
        help='Nullspace stiffness ([0..100])',
    )

    p_joint_k = sub.add_parser(
        'set-joint-stiffness', help='Scale joint impedance stiffness'
    )
    p_joint_k.add_argument(
        '--scale', type=float, required=True, help='Stiffness multiplier ([0..1.5])'
    )

    p_cd = sub.add_parser(
        'cartesian-delta', help='Stream a smooth relative Cartesian impedance motion'
    )
    p_cd.add_argument('--dx', type=float, default=0.0)
    p_cd.add_argument('--dy', type=float, default=0.0)
    p_cd.add_argument('--dz', type=float, default=0.0)
    p_cd.add_argument('--droll', type=float, default=0.0)
    p_cd.add_argument('--dpitch', type=float, default=0.0)
    p_cd.add_argument('--dyaw', type=float, default=0.0)
    p_cd.add_argument('--duration', type=float, default=2.0)
    p_cd.add_argument('--rate', type=float, default=50.0)
    p_cd.add_argument('--max-trans', type=float, default=0.08)
    p_cd.add_argument('--max-rot', type=float, default=0.15)

    p_jd = sub.add_parser(
        'joint-delta', help='Stream a smooth single-joint impedance motion'
    )
    p_jd.add_argument('--joint', type=int, required=True, help='Joint index 1..7')
    p_jd.add_argument('--delta', type=float, required=True, help='Relative angle (rad)')
    p_jd.add_argument('--duration', type=float, default=2.0)
    p_jd.add_argument('--rate', type=float, default=50.0)
    p_jd.add_argument('--max-delta', type=float, default=0.20)

    sub.add_parser('recover', help='Call Franka automatic error recovery service')
    return parser


def main(argv=None) -> int:
    """CLI entrypoint."""
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command == 'record-switch':
        if __package__:
            from . import record_switch
        else:
            import record_switch

        durations = (args.before, args.after, args.wait, args.timeout)
        if not all(math.isfinite(t) and t > 0 for t in durations):
            parser.error('Recording durations and timeout must be finite and positive')
        return record_switch.record(args)

    client = _PandaCtlClient(timeout_s=args.timeout)
    try:
        dispatch = {
            'status': _cmd_status,
            'mode': _cmd_mode,
            'set-cartesian-stiffness': _cmd_set_cartesian_stiffness,
            'set-joint-stiffness': _cmd_set_joint_stiffness,
            'cartesian-delta': _cmd_cartesian_delta,
            'joint-delta': _cmd_joint_delta,
            'recover': _cmd_recover,
        }
        return dispatch[args.command](client, args)
    except Exception as exc:  # noqa: BLE001
        print(f'Error: {exc}', file=sys.stderr)
        return 1
    finally:
        client.close()


if __name__ == '__main__':
    sys.exit(main())
