# Copyright 2026 multipanda_ros2 contributors
# Licensed under the Apache License, Version 2.0.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context):
    description = FindPackageShare('franka_description')
    gripper_type = LaunchConfiguration('gripper_type').perform(context).strip()
    hand_arg = 'true' if gripper_type == 'franka_hand' else 'false'
    # The URDF contains ros2_control metadata, but no controller manager is
    # started here. Only the independent libfranka reader connects to hardware.
    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([description, 'robots', 'real', 'panda_arm.urdf.xacro']),
        ' hand:=', hand_arg,
        ' gripper_type:=', LaunchConfiguration('gripper_type'),
        ' left_sensor:=', LaunchConfiguration('left_sensor'),
        ' right_sensor:=', LaunchConfiguration('right_sensor'),
        ' with_camera:=', LaunchConfiguration('with_camera'),
        ' use_nominal_extrinsics:=', LaunchConfiguration('use_nominal_extrinsics'),
        ' gripper_yaw:=', LaunchConfiguration('gripper_yaw'),
        ' gripper_safety_distance:=', LaunchConfiguration('gripper_safety_distance'),
    ]), value_type=str)

    use_gripper_jsp = gripper_type in ('adaptive_tactile', 'franka_hand')
    read_only_remappings = (
        [('joint_states', 'franka_read_only/joint_states')] if use_gripper_jsp else []
    )
    actions = [
        Node(
            package='franka_control2',
            executable='franka_read_only_node',
            parameters=[{'robot_ip': LaunchConfiguration('robot_ip'), 'use_sim_time': False}],
            remappings=read_only_remappings,
            output='screen',
            on_exit=Shutdown(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
            output='screen',
        ),
    ]
    if use_gripper_jsp:
        actions.append(
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                parameters=[{
                    'source_list': [
                        'franka_read_only/joint_states',
                        'panda_gripper/joint_states',
                    ],
                    'rate': 30,
                    'use_sim_time': False,
                }],
                output='screen',
            )
        )
    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution([
                description, 'rviz', 'visualize_franka.rviz'])],
            parameters=[{'use_sim_time': False}],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen',
            on_exit=Shutdown(),
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', description='Panda IP address'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('gripper_type', default_value=''),
        DeclareLaunchArgument('left_sensor', default_value='pts_2_0'),
        DeclareLaunchArgument('right_sensor', default_value='pts_2_0'),
        DeclareLaunchArgument('with_camera', default_value='true'),
        DeclareLaunchArgument('use_nominal_extrinsics', default_value='false'),
        DeclareLaunchArgument('gripper_yaw', default_value='0.7853981633974483'),
        DeclareLaunchArgument(
            'gripper_safety_distance', default_value='0.005',
            description='Adaptive tactile gripper collision padding in metres',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
