"""Regressions for the boundary between preparation and real circle execution."""
from types import SimpleNamespace
from pathlib import Path
import sys
from unittest.mock import Mock, call

import pytest
import yaml
from moveit_msgs.msg import RobotState, RobotTrajectory
from sensor_msgs.msg import JointState

from franka_learning_demos.circle_demo import CircleDemo
from franka_learning_demos.records import read_run


def test_node_saves_standard_run_without_importing_plotting(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, 'franka_learning_demos.plotting', None)
    node = SimpleNamespace(
        real=True, summary={'status': 'planned_only', 'execution_success': False,
                            'simulation_only': False, 'config': {'radius': 0.15},
                            'frame': 'panda_link0', 'tip': 'panda_link8'},
        target=[], plan_rows=[], samples=[], ready_rows=[], get_logger=Mock())
    CircleDemo.save(node, tmp_path)
    assert read_run(tmp_path).summary['status'] == 'planned_only'
    assert (tmp_path / 'data/ready_planned.csv').is_file()
    assert (tmp_path / 'analysis/metrics.json').is_file()
    assert (tmp_path / 'report.md').is_file()


@pytest.mark.parametrize('plan_only', [True, False])
@pytest.mark.parametrize('radius,valid', [(0.15, True), (0.1501, False)])
def test_real_radius_limit_applies_to_preview_and_execution(monkeypatch, plan_only, radius, valid):
    config_path = Path(__file__).parents[1] / 'config/circle_real.yaml'
    config = yaml.safe_load(config_path.read_text())['panda_circle_demo']['ros__parameters']
    config.update(radius=radius, plan_only=plan_only)
    node = SimpleNamespace(real=True, config=config,
                           get_parameter=lambda name: SimpleNamespace(value=False))
    monkeypatch.setattr('sys.stdin', SimpleNamespace(isatty=lambda: True))
    if valid:
        CircleDemo.validate_config(node)
    else:
        with pytest.raises(ValueError, match='radius'):
            CircleDemo.validate_config(node)


@pytest.fixture
def workflow():
    target = [0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854]
    actual = [0.001, *target[1:]]
    ready, circle = RobotTrajectory(), RobotTrajectory()
    return SimpleNamespace(
        names=[f'panda_joint{i}' for i in range(1, 8)],
        config={'plan_only': False, 'ready_joint_positions': target, 'ready_joint_tolerance': 0.003},
        summary={'execution_success': False, 'ready': {}},
        plan_ready=Mock(return_value=(ready, target)),
        plan=Mock(return_value=circle),
        state=lambda q: RobotState(joint_state=JointState(position=q)),
        display_plan=Mock(), confirm_motion=Mock(), execute=Mock(),
        await_real_planning_state=Mock(return_value=actual),
    )


def test_circle_precheck_failure_prevents_all_motion(workflow):
    workflow.plan.side_effect = RuntimeError('incomplete circle')
    with pytest.raises(RuntimeError, match='incomplete circle'):
        CircleDemo.run_real(workflow, [0.0] * 7)
    workflow.execute.assert_not_called()
    workflow.confirm_motion.assert_not_called()
    assert workflow.summary['stage'] == 'circle_precheck'


def test_plan_only_previews_both_stages_without_confirmation(workflow):
    workflow.config['plan_only'] = True
    CircleDemo.run_real(workflow, [0.0] * 7)
    workflow.execute.assert_not_called()
    workflow.confirm_motion.assert_not_called()
    workflow.await_real_planning_state.assert_not_called()
    assert len(workflow.display_plan.publish.call_args.args[0].trajectory) == 2
    assert workflow.summary['status'] == 'planned_only'


def test_circle_replanned_from_measured_arrival_and_recorded_separately(workflow):
    start = [0.0] * 7
    CircleDemo.run_real(workflow, start)
    target = workflow.config['ready_joint_positions']
    actual = workflow.await_real_planning_state.return_value
    assert workflow.plan.call_args_list == [call(target), call(actual)]
    assert workflow.execute.call_args_list == [
        call(workflow.plan_ready.return_value[0], start, record_circle=False),
        call(workflow.plan.return_value, actual),
    ]
    assert [args.args[0] for args in workflow.confirm_motion.call_args_list] == ['PREPARE', 'EXECUTE']
    assert workflow.summary['circle_start_source'] == 'measured_ready'


def test_arrival_error_stops_before_circle_confirmation(workflow):
    workflow.await_real_planning_state.return_value = [0.1, *workflow.config['ready_joint_positions'][1:]]
    with pytest.raises(RuntimeError, match='到位误差'):
        CircleDemo.run_real(workflow, [0.0] * 7)
    assert workflow.execute.call_count == 1
    assert workflow.confirm_motion.call_count == 1
    assert workflow.plan.call_count == 1
    assert workflow.summary['stage'] == 'ready_arrival'
    assert workflow.summary['ready']['max_error_joint'] == 'panda_joint1'
    assert workflow.summary['ready']['joint_errors_rad'][0] == pytest.approx(0.1)


@pytest.mark.parametrize('error,accepted', [(0.0168537854, True), (0.0201, False)])
def test_ready_acceptance_uses_configured_tolerance_and_measured_circle_start(workflow, error, accepted):
    workflow.config['ready_joint_tolerance'] = 0.02
    actual = list(workflow.config['ready_joint_positions'])
    actual[6] += error
    workflow.await_real_planning_state.return_value = actual
    if accepted:
        CircleDemo.run_real(workflow, [0.0] * 7)
        workflow.plan.assert_called_with(actual)
        workflow.execute.assert_called_with(workflow.plan.return_value, actual)
    else:
        with pytest.raises(RuntimeError, match='panda_joint7'):
            CircleDemo.run_real(workflow, [0.0] * 7)
        assert workflow.execute.call_count == 1


def test_preparation_failure_stops_before_circle_execution(workflow):
    workflow.execute.side_effect = RuntimeError('controller failed')
    with pytest.raises(RuntimeError, match='controller failed'):
        CircleDemo.run_real(workflow, [0.0] * 7)
    workflow.await_real_planning_state.assert_not_called()
    assert workflow.execute.call_count == 1


def test_already_ready_still_rechecks_measured_position(workflow):
    target = workflow.config['ready_joint_positions']
    workflow.plan_ready.return_value = (None, target)
    CircleDemo.run_real(workflow, target)
    workflow.await_real_planning_state.assert_called_once()
    workflow.execute.assert_called_once_with(workflow.plan.return_value,
                                             workflow.await_real_planning_state.return_value)
    assert workflow.confirm_motion.call_args.args[0] == 'EXECUTE'
