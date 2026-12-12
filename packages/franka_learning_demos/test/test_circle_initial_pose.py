"""Simulation startup and task preparation must use independent joint vectors."""

from pathlib import Path
import runpy
import shlex

import pytest
import yaml


ROOT = Path(__file__).parents[1]
initial_pose = runpy.run_path(str(ROOT / 'launch/circle.launch.py'))['initial_pose']


def test_old_config_keeps_moveit_default():
    assert initial_pose({}) == {}


def test_custom_start_is_one_xacro_argument_and_preserves_ready_pose():
    config = yaml.safe_load((ROOT / 'config/circle_sim.yaml').read_text())
    params = config['panda_circle_demo']['ros__parameters']
    ready = params['ready_joint_positions'].copy()
    start = [0, -0.785, 0, -2.356, 0, 1.45, 0.785]
    config['simulation']['initial_joint_positions'] = start
    argument, = shlex.split(initial_pose(config)['initial_positions'])
    assert list(map(float, argument.split())) == start
    assert params['ready_joint_positions'] == ready


@pytest.mark.parametrize('angles', [None, [0] * 6, [0] * 8, [True] * 7, [float('nan')] * 7])
def test_invalid_initial_pose(angles):
    with pytest.raises(ValueError, match='initial_joint_positions'):
        initial_pose({'simulation': {'initial_joint_positions': angles}})


@pytest.mark.parametrize('joint6', [0.0, 4.0])
def test_joint6_must_fit_both_models(joint6):
    angles = [0, -0.785, 0, -2.356, 0, joint6, 0.785]
    with pytest.raises(ValueError, match='J6'):
        initial_pose({'simulation': {'initial_joint_positions': angles}})
