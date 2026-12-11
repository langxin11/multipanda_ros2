# Copyright 2026 multipanda_ros2 contributors
# Licensed under the Apache License, Version 2.0.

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
    robot_ip = LaunchConfiguration('robot_ip').perform(context).strip()
    use_jsp_gui = LaunchConfiguration('use_jsp_gui').perform(context).strip().lower()
    use_rviz = LaunchConfiguration('use_rviz').perform(context).strip().lower()
    serial_no = LaunchConfiguration('serial_no').perform(context).strip()
    enable_imu = LaunchConfiguration('enable_imu').perform(context).strip().lower()
    parent_frame = LaunchConfiguration('parent_frame').perform(context).strip()

    if not parent_frame:
        parent_frame = 'panda_hand' if load_gripper.lower() == 'true' else 'panda_link8'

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
        actions.append(
            Node(
                package='franka_control2',
                executable='franka_read_only_node',
                name='franka_read_only_node',
                output='screen',
                parameters=[{'robot_ip': robot_ip, 'use_sim_time': False}],
                on_exit=Shutdown(),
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
                '--child-frame-id', 'd435i_link',
            ],
        )
    )

    rs_launch = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py'
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments={
                'camera_namespace': 'camera',
                'camera_name': 'd435i',
                'serial_no': serial_no,
                'enable_color': 'true',
                'rgb_camera.color_profile': '1280x720x30',
                'enable_depth': 'true',
                'depth_module.depth_profile': '848x480x30',
                'align_depth.enable': 'true',
                'pointcloud.enable': 'true',
                'enable_sync': 'true',
                'enable_gyro': enable_imu,
                'enable_accel': enable_imu,
                'unite_imu_method': '2' if enable_imu == 'true' else '0',
            }.items(),
        )
    )

    if use_rviz == 'true':
        rviz_cfg = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), 'panda_d435i.rviz'
        )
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
            default_value='true',
            description='Whether to attach the Franka Hand gripper to Panda URDF',
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='',
            description='Real Panda FCI IP for read-only joint_states (empty uses joint_state_publisher)',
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
            description='Parent link for d435i_link (defaults to panda_hand or panda_link8)',
        ),
        DeclareLaunchArgument('cam_x', default_value='0.06', description='Hand-eye X offset (m)'),
        DeclareLaunchArgument('cam_y', default_value='0.0', description='Hand-eye Y offset (m)'),
        DeclareLaunchArgument('cam_z', default_value='0.03', description='Hand-eye Z offset (m)'),
        DeclareLaunchArgument('cam_roll', default_value='3.14159265', description='Hand-eye roll (rad)'),
        DeclareLaunchArgument('cam_pitch', default_value='-1.57079633', description='Hand-eye pitch (rad)'),
        DeclareLaunchArgument('cam_yaw', default_value='0.0', description='Hand-eye yaw (rad)'),
        OpaqueFunction(function=_launch_setup),
    ])
