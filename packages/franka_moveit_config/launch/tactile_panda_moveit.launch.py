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

"""Real-robot MoveIt 2 launch for Panda + adaptive tactile gripper + D435i."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    moveit_share = get_package_share_directory('franka_moveit_config')
    default_rviz = os.path.join(moveit_share, 'rviz', 'real_tactile_moveit.rviz')
    moveit_launch = os.path.join(moveit_share, 'launch', 'moveit.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_ip',
            description='Hostname or IP address of the Panda robot.',
        ),
        DeclareLaunchArgument('use_fake_hardware', default_value='false'),
        DeclareLaunchArgument('fake_sensor_commands', default_value='false'),
        DeclareLaunchArgument('arm_controller_active', default_value='false'),
        DeclareLaunchArgument('load_multi_mode_controller', default_value='true'),
        DeclareLaunchArgument('load_workspace_scene', default_value='false'),
        DeclareLaunchArgument('workspace_scene_config', default_value=''),
        DeclareLaunchArgument('set_default_robot_parameters', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('left_sensor', default_value='pts_2_0'),
        DeclareLaunchArgument('right_sensor', default_value='pts_2_0'),
        DeclareLaunchArgument('with_camera', default_value='true'),
        DeclareLaunchArgument('use_nominal_extrinsics', default_value='false'),
        DeclareLaunchArgument('gripper_yaw', default_value='0.7853981633974483'),
        DeclareLaunchArgument(
            'gripper_safety_distance', default_value='0.005',
            description='Adaptive tactile gripper collision padding in metres',
        ),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(moveit_launch),
            launch_arguments={
                'robot_ip': LaunchConfiguration('robot_ip'),
                'use_fake_hardware': LaunchConfiguration('use_fake_hardware'),
                'fake_sensor_commands': LaunchConfiguration('fake_sensor_commands'),
                'arm_controller_active': LaunchConfiguration('arm_controller_active'),
                'load_multi_mode_controller': LaunchConfiguration('load_multi_mode_controller'),
                'load_workspace_scene': LaunchConfiguration('load_workspace_scene'),
                'workspace_scene_config': LaunchConfiguration('workspace_scene_config'),
                'set_default_robot_parameters': LaunchConfiguration(
                    'set_default_robot_parameters'
                ),
                'use_rviz': LaunchConfiguration('use_rviz'),
                'load_gripper': 'false',
                'gripper_type': 'adaptive_tactile',
                'left_sensor': LaunchConfiguration('left_sensor'),
                'right_sensor': LaunchConfiguration('right_sensor'),
                'with_camera': LaunchConfiguration('with_camera'),
                'use_nominal_extrinsics': LaunchConfiguration('use_nominal_extrinsics'),
                'gripper_yaw': LaunchConfiguration('gripper_yaw'),
                'gripper_safety_distance': LaunchConfiguration('gripper_safety_distance'),
                'rviz_config': LaunchConfiguration('rviz_config'),
            }.items(),
        ),
    ])
