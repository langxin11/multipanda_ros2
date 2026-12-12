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

"""Launch eye-in-hand Intel RealSense D435i with defaults matching the tactile gripper URDF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _launch_setup(context):
    enable_imu = LaunchConfiguration('enable_imu').perform(context).strip().lower()
    rs_launch = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py'
    )
    launch_arguments = {
        'camera_namespace': LaunchConfiguration('camera_namespace'),
        'camera_name': LaunchConfiguration('camera_name'),
        'serial_no': LaunchConfiguration('serial_no'),
        'enable_color': LaunchConfiguration('enable_color'),
        'rgb_camera.color_profile': LaunchConfiguration('rgb_camera.color_profile'),
        'enable_depth': LaunchConfiguration('enable_depth'),
        'depth_module.depth_profile': LaunchConfiguration('depth_module.depth_profile'),
        'align_depth.enable': LaunchConfiguration('align_depth.enable'),
        'pointcloud.enable': LaunchConfiguration('pointcloud.enable'),
        'enable_sync': LaunchConfiguration('enable_sync'),
        'enable_gyro': 'true' if enable_imu == 'true' else 'false',
        'enable_accel': 'true' if enable_imu == 'true' else 'false',
        'unite_imu_method': '2' if enable_imu == 'true' else '0',
    }
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments=launch_arguments.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_namespace', default_value='camera'),
        DeclareLaunchArgument(
            'camera_name',
            default_value='panda_gripper_d435i',
            description='RealSense camera name matching URDF link prefix',
        ),
        DeclareLaunchArgument(
            'serial_no',
            default_value="''",
            description="Optional RealSense device serial number (e.g. \"'262722073478'\")",
        ),
        DeclareLaunchArgument('enable_color', default_value='true'),
        DeclareLaunchArgument('rgb_camera.color_profile', default_value='1280x720x30'),
        DeclareLaunchArgument('enable_depth', default_value='true'),
        DeclareLaunchArgument('depth_module.depth_profile', default_value='848x480x30'),
        DeclareLaunchArgument('align_depth.enable', default_value='true'),
        DeclareLaunchArgument('pointcloud.enable', default_value='true'),
        DeclareLaunchArgument('enable_sync', default_value='true'),
        DeclareLaunchArgument(
            'enable_imu',
            default_value='false',
            description='Enable D435i gyro/accel and linear-interpolation fused IMU topic',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
