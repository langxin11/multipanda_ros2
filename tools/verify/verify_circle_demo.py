#!/usr/bin/env python3
"""Validate the circle learning demo in fresh MuJoCo sessions; never use real hardware."""
import argparse
import json
import os
import re
import signal
import subprocess
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

SIM_CONFIG = Path(__file__).resolve().parents[2] / 'packages/franka_learning_demos/config/circle_sim.yaml'


def stop(process, *, terminal=False):
    if process.poll() is None:
        if terminal:
            # Ctrl+C reaches the foreground group once. Noninteractive launch
            # instead forwards SIGINT itself, so only signal its parent below.
            os.killpg(process.pid, signal.SIGINT)
        else:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)


def run(command, logfile, env, ready=None, screenshot=None):
    with logfile.open('w') as stream, ExitStack() as fds:
        stdin = subprocess.DEVNULL
        if ready is not None:
            master, stdin = os.openpty()
            fds.callback(os.close, master)
            fds.callback(os.close, stdin)
        process = subprocess.Popen(command, env=env, stdin=stdin,
                                   stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + 150
            while process.poll() is None and time.monotonic() < deadline:
                if ready and ready.exists():
                    time.sleep(1.)
                    if screenshot:
                        from PIL import ImageGrab
                        ImageGrab.grab().save(screenshot)
                    return
                time.sleep(0.2)
            if process.poll() is None:
                raise TimeoutError(f'Timed out: {logfile}')
        finally:
            stop(process, terminal=ready is not None)


def shutdown_clean(logs):
    # A statistics worker can fail even when mujoco_node itself exits with 0.
    return not any(marker in logs for marker in (
        'failed to terminate', 'process has died', 'Exception in publisher thread'))


def launch_case(root, name, extra, domain, gui=False, screenshot=False):
    destination = root / name
    args = ['ros2', 'launch', 'franka_learning_demos', 'circle.launch.py',
            f'gui:={str(gui).lower()}', f'keep_alive:={str(gui).lower()}',
            f'config_file:={SIM_CONFIG}', f'output_dir:={destination}', f'domain_id:={domain}', *extra]
    run(args, root / f'{name}.log', os.environ,
        ready=destination / 'report.md' if gui else None,
        screenshot=root / 'gui.png' if screenshot else None)
    result = json.loads((destination / 'data/summary.json').read_text())
    logs = (root / f'{name}.log').read_text()
    visual = yaml.safe_load(SIM_CONFIG.read_text()).get('visualization', {})
    enabled = gui and visual.get('enabled', False)
    assert ('MuJoCo axes (m)' in logs) == enabled, 'Unexpected MuJoCo visualization plugin state'
    for path_name in ('target', 'actual'):
        expected = enabled and visual.get(path_name, {}).get('enabled', True)
        assert (f'Drawing {path_name} path in MuJoCo' in logs) == expected, f'Unexpected {path_name} display'
    result['shutdown_clean'] = shutdown_clean(logs)
    result['shutdown_escalated'] = 'failed to terminate' in logs
    result['demo_shutdown_clean'] = bool(re.search(r'\[circle_demo-\d+\]: process has finished cleanly', logs))
    if gui:
        result['rviz_shutdown_clean'] = bool(re.search(r'\[panda_rviz-\d+\]: process has finished cleanly', logs))
        assert result['rviz_shutdown_clean'], f'RViz did not exit cleanly, see {root / (name + ".log")}'
    return result


def blocked_case(root, domain):
    """Put a collision object over the initial workspace, then require refusal."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    with (root / 'blocked-simulation.log').open('w') as log:
        simulation = subprocess.Popen([
            'ros2', 'launch', '-n', 'franka_moveit_config', 'sim_moveit.launch.py', 'unpause:=true',
            'headless:=true', 'no_render:=true', 'use_rviz:=false'], env=env,
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            # A subprocess gets the same isolated domain before rclpy initialization.
            injection = '''
import rclpy
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import CollisionObject
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
rclpy.init()
node = rclpy.create_node('circle_test_obstacle')
client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
assert client.wait_for_service(timeout_sec=40.)
request = ApplyPlanningScene.Request()
request.scene.is_diff = True
request.scene.robot_state.is_diff = True
box = CollisionObject(id='circle_test_obstacle', operation=CollisionObject.ADD)
box.header.frame_id = 'panda_link0'
box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.5, 0.5, 0.5])]
pose = Pose()
pose.orientation.w = 1.
pose.position.x, pose.position.z = 0.3, 0.6
box.primitive_poses = [pose]
request.scene.world.collision_objects = [box]
future = client.call_async(request)
rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
assert future.result().success
node.destroy_node()
rclpy.shutdown()
'''
            subprocess.run(['python3', '-c', injection], env=env, check=True, timeout=60,
                           stdout=log, stderr=subprocess.STDOUT)
            target = root / 'blocked'
            run(['ros2', 'run', 'franka_learning_demos', 'circle_demo', '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', 'keep_alive:=false', '-p', f'output_dir:={target}'],
                root / 'blocked.log', env)
            result = json.loads((target / 'data/summary.json').read_text())
            # The box covers the initial pose, so even joint-space preparation must be refused.
            assert result['status'] == 'failed' and result['stage'] == 'ready_planning'
            assert '未通过 MoveIt 状态有效性检查' in result['reason']
            assert not result['ready']['execution_success'] and result['fraction'] is None
            assert not result['execution_success'] and result['samples'] == 0
        finally:
            stop(simulation)
    logs = (root / 'blocked-simulation.log').read_text()
    result['shutdown_clean'] = shutdown_clean(logs)
    assert result['shutdown_clean'] and simulation.returncode == 0, 'Blocked simulation shutdown failed'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[2] / 'experiments/validation/circle' / datetime.now().strftime('%Y%m%d-%H%M%S'))
    parser.add_argument('--domain-id', type=int, default=183)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--circle-only', action='store_true', help='Run only the motion/display check')
    parser.add_argument('--screenshot', action='store_true', help='Capture the test display; use with Xvfb and --gui')
    args = parser.parse_args()
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    results = {}
    full = launch_case(root, 'circle', [], args.domain_id, args.gui, args.screenshot)
    assert full['status'] == 'completed' and full['execution_success'] and full['fraction'] == 1.
    assert full['demo_shutdown_clean'] and full['shutdown_clean'], 'Unexpected child exit or statistics worker failure'
    assert full['stage'] == 'finished' and full['circle_start_source'] == 'measured_ready'
    ready = full['ready']
    assert ready['max_joint_error_rad'] <= full['config']['ready_joint_tolerance']
    if ready['skipped']:
        np.testing.assert_allclose(ready['start_joints_rad'], ready['target_joints_rad'],
                                   rtol=0, atol=full['config']['ready_joint_tolerance'])
    else:
        assert ready['execution_success'] and ready['planned_duration_s'] > 0.
        assert len((root / 'circle/data/ready_planned.csv').read_text().splitlines()) > 2
    plan = np.genfromtxt(root / 'circle/data/planned.csv', delimiter=',', names=True)
    first_q = [plan[f'q_rad_{i}'][0] for i in range(1, 8)]
    np.testing.assert_allclose(first_q, ready['actual_joints_rad'], rtol=0, atol=1e-6)
    assert 0.9 <= full['recorded_time_coverage'] <= 1.
    assert full['fk_crosscheck_max_error'] < 1e-6
    data = np.genfromtxt(root / 'circle/data/tracking.csv', delimiter=',', names=True)
    radius = full['config']['radius']
    assert np.ptp(data['actual_x_m']) > 1.8 * radius
    assert np.ptp(data['actual_y_m']) > 1.8 * radius
    errors = np.sqrt(sum((data[f'actual_{axis}_m'] - data[f'ref_{axis}_m'])**2 for axis in 'xyz'))
    rmse = float(np.sqrt(np.mean(errors**2)))
    assert abs(rmse - full['metrics']['position_rmse_m']) < 1e-12
    assert rmse < 0.005 and full['metrics']['max_sample_gap_s'] <= 0.25
    results['circle'] = full
    if args.circle_only:
        (root / 'results.json').write_text(json.dumps({'passed': True, 'cases': results}, indent=2, ensure_ascii=False) + '\n')
        print(f'画圆、显示及演示节点关闭通过；全部子节点正常关闭={full["shutdown_clean"]}：{root}')
        return
    planned = launch_case(root, 'plan-only', ['plan_only:=true', 'radius:=0.02'], args.domain_id + 1)
    assert planned['status'] == 'planned_only' and planned['fraction'] == 1.
    assert planned['config']['radius'] == 0.02 and planned['circle_start_source'] == 'predicted_ready'
    assert not planned['ready']['execution_success'] and 'actual_joints_rad' not in planned['ready']
    assert not planned['execution_success'] and planned['samples'] == 0
    assert planned['shutdown_clean'], 'Plan-only simulation shutdown failed'
    results['plan_only'] = planned
    results['blocked'] = blocked_case(root, args.domain_id + 2)
    for name, parameter in [('invalid-radius', 'radius:=-0.01'), ('reject-non-simulation', 'use_sim_time:=false')]:
        destination = root / name
        run(['ros2', 'run', 'franka_learning_demos', 'circle_demo', '--ros-args',
             '-p', 'use_sim_time:=true', '-p', 'keep_alive:=false', '-p', parameter,
             '-p', f'output_dir:={destination}'], root / f'{name}.log',
            dict(os.environ, ROS_DOMAIN_ID=str(args.domain_id + 3), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'))
        result = json.loads((destination / 'data/summary.json').read_text())
        assert result['status'] == 'failed' and not result['execution_success'] and result['samples'] == 0
        results[name] = result
    (root / 'results.json').write_text(json.dumps({'passed': True, 'cases': results}, indent=2, ensure_ascii=False) + '\n')
    print(f'通过：画圆、仅规划、碰撞拒绝、无效半径、非仿真时间拒绝。结果：{root}')


if __name__ == '__main__':
    main()
