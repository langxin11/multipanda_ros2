"""Start an isolated, simulation-only Panda circle experiment."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from franka_learning_demos.records import default_run_directory


def start(context):
    def value(name):
        return context.launch_configurations[name]

    gui = value('gui').lower() == 'true'
    keep_alive = value('keep_alive').lower() == 'true'
    share = Path(get_package_share_directory('franka_learning_demos'))
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('franka_moveit_config')) /
                                          'launch/sim_moveit.launch.py')),
        launch_arguments={'unpause': 'true', 'headless': str(not gui).lower(),
                          'no_render': str(not gui).lower(), 'use_rviz': 'false',
                          'verbose': value('verbose'), 'db': 'false'}.items())
    parameters = {
        'use_sim_time': True, 'output_dir': value('output_dir'), 'keep_alive': keep_alive,
        'plan_only': value('plan_only').lower() == 'true',
    }
    if value('config_file'):
        parameters['config_file'] = value('config_file')
    for name in ('radius', 'waypoints', 'velocity_scale', 'acceleration_scale'):
        if value(name):
            parameters[name] = int(value(name)) if name == 'waypoints' else float(value(name))
    demo = Node(
        package='franka_learning_demos', executable='circle_demo', output='screen',
        parameters=[parameters])
    actions = [RegisterEventHandler(OnProcessExit(
        target_action=demo, on_exit=[EmitEvent(event=Shutdown(reason='Circle demo finished'))])),
        simulation, demo]
    if gui:
        actions.append(Node(
            package='franka_moveit_config', executable='panda_rviz',
            arguments=['-d', str(share / 'rviz/circle.rviz')],
            parameters=[{'use_sim_time': True}], output='log'))
    return actions


def generate_launch_description():
    arguments = [
        ('gui', 'true', 'Open MuJoCo and RViz windows'),
        ('verbose', 'false', 'Show MuJoCo debug messages'),
        ('keep_alive', 'true', 'Keep the result visible until Ctrl+C; false for batch runs'),
        ('plan_only', 'false', 'Compute and validate the path without executing it'),
        ('config_file', '', 'Simulation YAML file (defaults to the installed circle_sim.yaml)'),
        ('radius', '', 'Circle radius in metres, 0.005 to 0.08'),
        ('waypoints', '', 'Number of circle segments, 20 to 720'),
        ('velocity_scale', '', 'Joint velocity scaling, 0.01 to 0.3'),
        ('acceleration_scale', '', 'Joint acceleration scaling, 0.01 to 0.3'),
        ('domain_id', '181', 'Dedicated ROS domain for this simulation session'),
        ('output_dir', str(default_run_directory()),
         'New output directory; an existing directory is never overwritten'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=description)
         for name, default, description in arguments] + [
            OpaqueFunction(function=lambda context: [
                SetEnvironmentVariable('ROS_DOMAIN_ID', context.launch_configurations['domain_id']),
                SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
            ]),
            OpaqueFunction(function=start),
        ])
