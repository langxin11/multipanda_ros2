"""Start an isolated, simulation-only Panda circle experiment."""
import atexit
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from franka_learning_demos.records import default_run_directory


def initial_pose(config):
    simulation = config.get('simulation', {})
    if 'initial_joint_positions' not in simulation:
        return {}  # Older configurations use sim_moveit.launch.py's default.
    angles = simulation['initial_joint_positions']
    if (not isinstance(angles, list) or len(angles) != 7 or
            any(type(q) not in (int, float) or not math.isfinite(q) for q in angles)):
        raise ValueError('simulation.initial_joint_positions 必须包含七个有限的关节角，单位 rad')

    # The MJCF and URDF limits differ, notably for joint 6.
    description = Path(get_package_share_directory('franka_description'))
    model = ET.parse(description / 'mujoco/franka/panda.xml')
    arm = ET.parse(description / 'robots/common/panda_arm.xacro')
    for i, q in enumerate(angles, 1):
        joint = model.find(f".//joint[@name='panda_joint{i}']")
        limit = arm.find(f".//joint[@name='${{arm_id}}_joint{i}']/limit")
        lower, upper = map(float, joint.attrib['range'].split())
        lower = max(lower, float(limit.attrib['lower']))
        upper = min(upper, float(limit.attrib['upper']))
        if not lower <= q <= upper:
            raise ValueError(f'initial_joint_positions 的 J{i}={q} 超出 [{lower}, {upper}] rad')

    # The xacro command consumes the seven numbers as one quoted argument.
    return {'initial_positions': '"' + ' '.join(str(float(q)) for q in angles) + '"'}


def visualization_config(settings, moveit):
    if not settings.pop('enabled', False):
        return {}
    # ROS parameters require homogeneous arrays, even for [0, 0, 0.1].
    for group in settings.values():
        for key in ('xyz', 'rpy', 'color'):
            if key in group:
                group[key] = [float(x) for x in group[key]]
        for key in ('axis_length', 'width'):
            if key in group:
                group[key] = float(group[key])
    # Only the MuJoCo server needs the extra plugin. Keep spawner parameters unchanged.
    params = yaml.safe_load((moveit / 'config/sim_panda_ros_controllers.yaml').read_text())
    plugins = params['mujoco_server']['ros__parameters']['MujocoPlugins']
    plugins['names'].append('panda_visualization')
    plugins['panda_visualization'] = {'type': 'franka_mujoco_visualization::Visualization'}
    if settings:
        params['panda_visualization'] = {'ros__parameters': settings}
    with NamedTemporaryFile('w', suffix='.yaml', delete=False) as stream:
        atexit.register(Path(stream.name).unlink, missing_ok=True)
        yaml.safe_dump(params, stream)
    return {'sim_plugin_config': stream.name}


def start(context):
    def value(name):
        return context.launch_configurations[name]

    gui = value('gui').lower() == 'true'
    keep_alive = value('keep_alive').lower() == 'true'
    share = Path(get_package_share_directory('franka_learning_demos'))
    moveit = Path(get_package_share_directory('franka_moveit_config'))
    config = (Path(value('config_file')).expanduser() if value('config_file')
              else share / 'config/circle_sim.yaml')
    settings = yaml.safe_load(config.read_text())
    sim_args = initial_pose(settings)
    if gui:
        sim_args.update(visualization_config(settings.get('visualization', {}), moveit))
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(moveit / 'launch/sim_moveit.launch.py')),
        launch_arguments={**sim_args, 'unpause': 'true', 'headless': str(not gui).lower(),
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
