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

"""Launch Franka Panda model + eye-in-hand RealSense D435i PointCloud2/RGB in RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

READY_ZEROS = {
    'panda_joint1': 0.0,
    'panda_joint2': -0.7854,
    'panda_joint3': 0.0,
    'panda_joint4': -2.3562,
    'panda_joint5': 0.0,
    'panda_joint6': 1.5708,
    'panda_joint7': 0.7854,
    'panda_finger_joint1': 0.035,
    'panda_finger_joint2': 0.035,
}


def _launch_setup(context):
    load_gripper = LaunchConfiguration('load_gripper').perform(context).strip()
    gripper_type = LaunchConfiguration('gripper_type').perform(context).strip()
    left_sensor = LaunchConfiguration('left_sensor').perform(context).strip()
    right_sensor = LaunchConfiguration('right_sensor').perform(context).strip()
    with_camera = LaunchConfiguration('with_camera').perform(context).strip().lower()
    use_nominal_extrinsics = (
        LaunchConfiguration('use_nominal_extrinsics').perform(context).strip().lower()
    )
    gripper_yaw = LaunchConfiguration('gripper_yaw').perform(context).strip()
    gripper_safety_distance = (
        LaunchConfiguration('gripper_safety_distance').perform(context).strip()
    )
    robot_ip = LaunchConfiguration('robot_ip').perform(context).strip()
    use_jsp_gui = LaunchConfiguration('use_jsp_gui').perform(context).strip().lower()
    use_rviz = LaunchConfiguration('use_rviz').perform(context).strip().lower()
    serial_no = LaunchConfiguration('serial_no').perform(context).strip()
    camera_name = LaunchConfiguration('camera_name').perform(context).strip()
    enable_imu = LaunchConfiguration('enable_imu').perform(context).strip().lower()
    parent_frame = LaunchConfiguration('parent_frame').perform(context).strip()

    use_adaptive_camera_tf = (
        gripper_type == 'adaptive_tactile' and with_camera == 'true'
    )
    use_gripper_joints = (
        gripper_type == 'adaptive_tactile'
        or gripper_type == 'franka_hand'
        or (gripper_type == '' and load_gripper.lower() == 'true')
    )

    if not parent_frame:
        if gripper_type == 'franka_hand' or (
            gripper_type == '' and load_gripper.lower() == 'true'
        ):
            parent_frame = 'panda_hand'
        else:
            parent_frame = 'panda_link8'

    cam_x = LaunchConfiguration('cam_x').perform(context).strip()
    cam_y = LaunchConfiguration('cam_y').perform(context).strip()
    cam_z = LaunchConfiguration('cam_z').perform(context).strip()
    cam_roll = LaunchConfiguration('cam_roll').perform(context).strip()
    cam_pitch = LaunchConfiguration('cam_pitch').perform(context).strip()
    cam_yaw = LaunchConfiguration('cam_yaw').perform(context).strip()

    franka_desc_share = get_package_share_directory('franka_description')
    franka_xacro_file = os.path.join(
        franka_desc_share, 'robots', 'real', 'panda_arm.urdf.xacro'
    )
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            franka_xacro_file,
            ' hand:=',
            load_gripper,
            ' gripper_type:=',
            gripper_type,
            ' left_sensor:=',
            left_sensor,
            ' right_sensor:=',
            right_sensor,
            ' with_camera:=',
            with_camera,
            ' use_nominal_extrinsics:=',
            use_nominal_extrinsics,
            ' gripper_yaw:=',
            gripper_yaw,
            ' gripper_safety_distance:=',
            gripper_safety_distance,
        ]),
        value_type=str,
    )

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        ),
    ]

    if robot_ip:
        read_only_remappings = (
            [('joint_states', 'franka_read_only/joint_states')]
            if use_gripper_joints
            else []
        )
        actions.append(
            Node(
                package='franka_control2',
                executable='franka_read_only_node',
                name='franka_read_only_node',
                output='screen',
                parameters=[{'robot_ip': robot_ip, 'use_sim_time': False}],
                remappings=read_only_remappings,
                on_exit=Shutdown(),
            )
        )
        if use_gripper_joints:
            actions.append(
                Node(
                    package='joint_state_publisher',
                    executable='joint_state_publisher',
                    name='joint_state_publisher',
                    output='screen',
                    parameters=[{
                        'source_list': [
                            'franka_read_only/joint_states',
                            'panda_gripper/joint_states',
                        ],
                        'rate': 30,
                        'use_sim_time': False,
                    }],
                )
            )
    elif use_jsp_gui == 'true':
        actions.append(
            Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                name='joint_state_publisher_gui',
                output='screen',
                parameters=[{'zeros': READY_ZEROS}],
                on_exit=Shutdown(),
            )
        )
    else:
        actions.append(
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                output='screen',
                parameters=[{'zeros': READY_ZEROS}],
            )
        )

    if not use_adaptive_camera_tf:
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='panda_to_d435i_tf',
                output='screen',
                arguments=[
                    '--x', cam_x,
                    '--y', cam_y,
                    '--z', cam_z,
                    '--roll', cam_roll,
                    '--pitch', cam_pitch,
                    '--yaw', cam_yaw,
                    '--frame-id', parent_frame,
                    '--child-frame-id', f'{camera_name}_link',
                ],
            )
        )

    bringup_share = get_package_share_directory('franka_bringup')
    d435i_launch = os.path.join(bringup_share, 'launch', 'real', 'd435i.launch.py')
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(d435i_launch),
            launch_arguments={
                'camera_name': camera_name,
                'serial_no': serial_no,
                'enable_imu': enable_imu,
            }.items(),
        )
    )

    if use_rviz == 'true':
        rviz_cfg = os.path.join(bringup_share, 'rviz', 'panda_d435i.rviz')
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': False}],
                on_exit=Shutdown(),
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'load_gripper',
            default_value='false',
            description='Legacy flag for Franka Hand when gripper_type is empty',
        ),
        DeclareLaunchArgument(
            'gripper_type',
            default_value='adaptive_tactile',
            description="Gripper type: 'adaptive_tactile', 'franka_hand', or 'none'",
        ),
        DeclareLaunchArgument('left_sensor', default_value='pts_2_0'),
        DeclareLaunchArgument('right_sensor', default_value='pts_2_0'),
        DeclareLaunchArgument('with_camera', default_value='true'),
        DeclareLaunchArgument('use_nominal_extrinsics', default_value='false'),
        DeclareLaunchArgument('gripper_yaw', default_value='0.7853981633974483'),
        DeclareLaunchArgument(
            'gripper_safety_distance', default_value='0.005',
            description='Adaptive tactile gripper collision padding in metres',
        ),
        DeclareLaunchArgument(
            'camera_name',
            default_value='panda_gripper_d435i',
            description='RealSense camera name matching URDF link prefix',
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='',
            description='Real Panda FCI IP for read-only joint_states (empty uses JSP)',
        ),
        DeclareLaunchArgument(
            'use_jsp_gui',
            default_value='true',
            description='Launch joint_state_publisher_gui sliders when robot_ip is empty',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 window',
        ),
        DeclareLaunchArgument(
            'serial_no',
            default_value="''",
            description='Optional RealSense device serial number (use e.g. "\'262722073478\'")',
        ),
        DeclareLaunchArgument(
            'enable_imu',
            default_value='false',
            description='Enable D435i gyro/accel and fused /imu topic',
        ),
        DeclareLaunchArgument(
            'parent_frame',
            default_value='',
            description='Fallback parent link for static TF (panda_hand or panda_link8)',
        ),
        DeclareLaunchArgument(
            'cam_x', default_value='0.06', description='Fallback hand-eye X offset (m)'
        ),
        DeclareLaunchArgument(
            'cam_y', default_value='0.0', description='Fallback hand-eye Y offset (m)'
        ),
        DeclareLaunchArgument(
            'cam_z', default_value='0.03', description='Fallback hand-eye Z offset (m)'
        ),
        DeclareLaunchArgument(
            'cam_roll',
            default_value='3.14159265',
            description='Fallback hand-eye roll (rad)',
        ),
        DeclareLaunchArgument(
            'cam_pitch',
            default_value='-1.57079633',
            description='Fallback hand-eye pitch (rad)',
        ),
        DeclareLaunchArgument(
            'cam_yaw', default_value='0.0', description='Fallback hand-eye yaw (rad)'
        ),
        OpaqueFunction(function=_launch_setup),
    ])
