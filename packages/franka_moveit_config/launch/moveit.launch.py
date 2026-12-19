#  Copyright (c) 2021 Franka Emika GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

# This file is an adapted version of
# https://github.com/ros-planning/moveit_resources/blob/ca3f7930c630581b5504f3b22c40b4f82ee6369d/panda_moveit_config/launch/demo.launch.py

import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except OSError:  # parent of IOError, OSError *and* WindowsError where available
        return None


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_ip',
            description='Hostname or IP address of the robot.',
        ),
        DeclareLaunchArgument(
            'use_fake_hardware',
            default_value='false',
            description='Use fake hardware',
        ),
        DeclareLaunchArgument(
            'fake_sensor_commands',
            default_value='false',
            description="Fake sensor commands. Only valid when 'use_fake_hardware' is true",
        ),
        DeclareLaunchArgument(
            'load_gripper',
            default_value='false',
            description='Use Franka Gripper as an end-effector, otherwise, the robot is loaded '
                        'without an end-effector.',
        ),
        DeclareLaunchArgument(
            'gripper_type',
            default_value='',
            description="Gripper type override: '', 'none', 'franka_hand', or 'adaptive_tactile'",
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
        DeclareLaunchArgument('arm_controller_active', default_value='false',
                              description='Activate real trajectory control at startup'),
        DeclareLaunchArgument(
            'load_multi_mode_controller',
            default_value='true',
            description='Spawn inactive multi_mode_controller when using real hardware',
        ),
        DeclareLaunchArgument(
            'load_workspace_scene',
            default_value='false',
            description='Publish static workspace collision scene into MoveIt planning scene',
        ),
        DeclareLaunchArgument(
            'workspace_scene_config',
            default_value='',
            description='Optional YAML path for workspace collision objects',
        ),
        DeclareLaunchArgument('set_default_robot_parameters', default_value='false',
                              description='Overwrite robot impedance and collision parameters'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value='',
            description='Optional RViz2 config path (defaults to real_moveit.rviz)',
        ),
        DeclareLaunchArgument('db', default_value='False', description='Database flag'),
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context):
    robot_ip_parameter_name = 'robot_ip'
    use_fake_hardware_parameter_name = 'use_fake_hardware'
    load_gripper_parameter_name = 'load_gripper'
    fake_sensor_commands_parameter_name = 'fake_sensor_commands'

    robot_ip = LaunchConfiguration(robot_ip_parameter_name)
    use_fake_hardware = LaunchConfiguration(use_fake_hardware_parameter_name)
    load_gripper = LaunchConfiguration(load_gripper_parameter_name)
    fake_sensor_commands = LaunchConfiguration(fake_sensor_commands_parameter_name)
    gripper_type_val = LaunchConfiguration('gripper_type').perform(context).strip()
    load_gripper_val = load_gripper.perform(context).strip().lower()
    use_franka_hand = (
        gripper_type_val == 'franka_hand'
        or (gripper_type_val == '' and load_gripper_val in ('true', '1'))
    )

    # planning_context
    franka_xacro_file = os.path.join(get_package_share_directory('franka_description'), 'robots', 'real',
                                     'panda_arm.urdf.xacro')
    robot_description_config = Command(
        [FindExecutable(name='xacro'), ' ', franka_xacro_file, ' hand:=', load_gripper,
         ' gripper_type:=', LaunchConfiguration('gripper_type'),
         ' left_sensor:=', LaunchConfiguration('left_sensor'),
         ' right_sensor:=', LaunchConfiguration('right_sensor'),
         ' with_camera:=', LaunchConfiguration('with_camera'),
         ' use_nominal_extrinsics:=', LaunchConfiguration('use_nominal_extrinsics'),
         ' gripper_yaw:=', LaunchConfiguration('gripper_yaw'),
         ' gripper_safety_distance:=', LaunchConfiguration('gripper_safety_distance'),
         ' robot_ip:=', robot_ip, ' use_fake_hardware:=', use_fake_hardware,
         ' fake_sensor_commands:=', fake_sensor_commands,
         ' set_default_robot_parameters:=', LaunchConfiguration('set_default_robot_parameters')])

    robot_description = {'robot_description': robot_description_config}

    franka_semantic_xacro_file = os.path.join(get_package_share_directory('franka_moveit_config'),
                                              'srdf',
                                              'panda_arm.srdf.xacro')
    robot_description_semantic_config = Command(
        [FindExecutable(name='xacro'), ' ', franka_semantic_xacro_file,
         ' hand:=', load_gripper,
         ' gripper_type:=', LaunchConfiguration('gripper_type'),
         ' left_sensor:=', LaunchConfiguration('left_sensor'),
         ' right_sensor:=', LaunchConfiguration('right_sensor'),
         ' with_camera:=', LaunchConfiguration('with_camera'),
         ' use_nominal_extrinsics:=', LaunchConfiguration('use_nominal_extrinsics')]
    )
    robot_description_semantic = {
        'robot_description_semantic': robot_description_semantic_config
    }

    kinematics_yaml = load_yaml(
        'franka_moveit_config', 'config/kinematics.yaml'
    )

    joint_limits = load_yaml('franka_moveit_config', 'config/joint_limits.yaml')
    joint_limits['default_velocity_scaling_factor'] = 0.05
    joint_limits['default_acceleration_scaling_factor'] = 0.05

    # Planning Functionality
    ompl_planning_pipeline_config = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugins': ['ompl_interface/OMPLPlanner'],
            'request_adapters': [
                'default_planning_request_adapters/ResolveConstraintFrames',
                'default_planning_request_adapters/ValidateWorkspaceBounds',
                'default_planning_request_adapters/CheckStartStateBounds',
                'default_planning_request_adapters/CheckStartStateCollision',
            ],
            'response_adapters': [
                'default_planning_response_adapters/AddTimeOptimalParameterization',
                'default_planning_response_adapters/ValidateSolution',
                'default_planning_response_adapters/DisplayMotionPath',
            ],
        },
    }
    ompl_planning_yaml = load_yaml(
        'franka_moveit_config', 'config/ompl_planning.yaml'
    )
    ompl_planning_pipeline_config['ompl'].update(ompl_planning_yaml)

    # Trajectory Execution Functionality
    moveit_simple_controllers_yaml = load_yaml(
        'franka_moveit_config', 'config/panda_controllers.yaml'
    )
    if not use_franka_hand:
        moveit_simple_controllers_yaml['controller_names'].remove('panda_gripper')
        moveit_simple_controllers_yaml.pop('panda_gripper', None)
    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_simple_controllers_yaml,
        'moveit_controller_manager': 'moveit_simple_controller_manager'
                                     '/MoveItSimpleControllerManager',
    }

    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }

    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    # Start the actual move_group node/action server
    run_move_group_node = Node(
        # Keep plugin code mapped while Jazzy destroys controller callback groups.
        additional_env={'LD_PRELOAD': ':'.join(filter(None, [
            os.path.join(get_package_prefix('moveit_simple_controller_manager'),
                         'lib', 'libmoveit_simple_controller_manager.so'),
            os.environ.get('LD_PRELOAD', ''),
        ]))},
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            {'robot_description_kinematics': kinematics_yaml},
            {'robot_description_planning': joint_limits},
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
        ],
    )

    # RViz
    rviz_base = os.path.join(get_package_share_directory('franka_moveit_config'), 'rviz')
    rviz_config_arg = LaunchConfiguration('rviz_config').perform(context).strip()
    rviz_full_config = rviz_config_arg if rviz_config_arg else os.path.join(rviz_base, 'real_moveit.rviz')

    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration('use_rviz', default='true')),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_full_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            {'robot_description_kinematics': kinematics_yaml},
            {'robot_description_planning': joint_limits},
        ],
    )

    # Publish TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    ros2_controllers_path = os.path.join(
        get_package_share_directory('franka_moveit_config'),
        'config',
        'panda_ros_controllers.yaml',
    )
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[ros2_controllers_path],
        remappings=[('joint_states', 'franka/joint_states')],
        output={
            'stdout': 'screen',
            'stderr': 'screen',
        },
        on_exit=Shutdown(),
    )

    # Load controllers
    use_fake_hw_val = use_fake_hardware.perform(context).strip().lower() in ('true', '1')
    load_mmc_val = (
        LaunchConfiguration('load_multi_mode_controller').perform(context).strip().lower()
        in ('true', '1')
    )
    load_controllers = []
    for controller in ['panda_arm_controller', 'joint_state_broadcaster']:
        arguments = [controller, '--param-file', ros2_controllers_path]
        if controller == 'panda_arm_controller' and \
                LaunchConfiguration('arm_controller_active').perform(context).lower() not in ('true', '1'):
            arguments.append('--inactive')
        load_controllers += [
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=arguments,
                output='screen',
            )
        ]
    if not use_fake_hw_val:
        load_controllers += [
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['franka_robot_state_broadcaster', '--param-file', ros2_controllers_path],
                output='screen',
            )
        ]
        if load_mmc_val:
            load_controllers += [
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=[
                        'multi_mode_controller',
                        '--param-file',
                        ros2_controllers_path,
                        '--inactive',
                    ],
                    output='screen',
                )
            ]

    # Warehouse mongodb server
    db_config = LaunchConfiguration('db')
    mongodb_server_node = Node(
        package='warehouse_ros_mongo',
        executable='mongo_wrapper_ros.py',
        parameters=[
            {'warehouse_port': 33829},
            {'warehouse_host': 'localhost'},
            {'warehouse_plugin': 'warehouse_ros_mongo::MongoDatabaseConnection'},
        ],
        output='screen',
        condition=IfCondition(db_config)
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[
            {'source_list': ['joint_state_broadcaster/joint_states', 'panda_gripper/joint_states'], 'rate': 30}],
    )
    nodes = [
        rviz_node,
        robot_state_publisher,
        run_move_group_node,
        ros2_control_node,
        mongodb_server_node,
        joint_state_publisher,
    ]
    if LaunchConfiguration('load_workspace_scene').perform(context).strip().lower() in ('true', '1'):
        scene_cfg_arg = LaunchConfiguration('workspace_scene_config').perform(context).strip()
        scene_cfg = scene_cfg_arg if scene_cfg_arg else os.path.join(
            get_package_share_directory('franka_moveit_config'),
            'config',
            'workspace_scene.yaml',
        )
        nodes.append(
            Node(
                package='franka_moveit_config',
                executable='publish_workspace_scene.py',
                name='publish_workspace_scene',
                arguments=['--config', scene_cfg],
                output='screen',
            )
        )
    if use_franka_hand:
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([PathJoinSubstitution(
                    [FindPackageShare('franka_gripper'), 'launch', 'gripper.launch.py'])]),
                launch_arguments={'robot_ip': robot_ip,
                                  use_fake_hardware_parameter_name: use_fake_hardware}.items(),
            )
        )
    return nodes + load_controllers
