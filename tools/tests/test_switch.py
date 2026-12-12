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


import json
import sys
from math import cos, radians, sin
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ctl import panda_ctl, record_switch  # noqa: E402
from ctl.analyze_switch import analyze, compute, mode_of  # noqa: E402


def pose(mm=0, degrees=0):
    c, s = cos(radians(degrees)), sin(radians(degrees))
    return [c, s, 0.0, 0.0, -s, c, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, mm / 1000.0, 0.0, 0.0, 1.0]


def poll(start, mode):
    return {
        'start': start,
        'end': start + 0.01,
        'controllers': {
            'panda_arm_controller': 'active' if mode == 'moveit' else 'inactive',
            'multi_mode_controller': 'active' if mode.endswith('impedance') else 'inactive',
        },
        'controllets': [
            {'name': f'panda_{mode.replace("-", "_")}_controller', 'resources': ['panda']}
        ]
        if mode.endswith('impedance')
        else [],
    }


@pytest.fixture
def run():
    polls = [poll(i / 5, 'moveit' if i <= 3 else 'cartesian-impedance') for i in range(9)]
    rows = [
        {
            't': i / 50,
            'stamp_ns': i * 20000000,
            'robot_s': i / 50,
            'robot_mode': 2,
            'errors': [],
            'o_t_ee': pose(),
            'f_t_ee': pose(),
            'q': [0.0] * 7,
            'dq': [0.0] * 7,
            'tau_j': [-3.0] * 7,
            'tau_j_d': [1.0] * 7,
        }
        for i in range(80)
    ]
    return (
        {
            'polls': polls,
            'status': 'finished',
            'samples': len(rows),
            'before': 0.5,
            'after': 0.5,
            'expect': 'cartesian-impedance',
            'poll_s': 0.2,
        },
        rows,
    )


def test_distinguish_controllets_and_unknown_states():
    for mode in panda_ctl.CONTROL_MODES:
        assert mode_of(poll(0, mode)) == mode
    p = poll(0, 'joint-impedance')
    p['controllets'][0]['resources'] = ['other_arm']
    assert mode_of(p) == 'unknown'
    p['controllers']['panda_arm_controller'] = 'active'
    assert mode_of(p) == 'unknown'
    assert mode_of({'controllers': {}}) == 'unknown'


def test_peaks_and_bracket(run):
    summary, rows = run
    rows[31]['o_t_ee'] = pose(3, -10)
    rows[35]['dq'][2] = -0.23
    rows[42]['tau_j'][3] = -5
    rows[63]['tau_j_d'][4] = -2
    m = compute(summary, rows)
    assert not m['issues']
    assert m['bracket_s'] == pytest.approx([0.6, 0.81])
    assert m['reference_s'] == 0.58
    p = m['peaks']
    assert p['before']['position_mm'] == 0
    assert p['during']['position_mm'] == pytest.approx(3)
    assert p['during']['angle_deg'] == pytest.approx(10)
    assert p['during']['abs_dq_rad_s'][2] == 0.23
    assert p['after']['delta_tau_j_nm'][3] == 2
    assert p['after']['delta_tau_j_d_nm'][4] == 3


def test_incomplete_or_unexpected(run):
    summary, rows = run
    for update in [
        {'status': 'interrupted'},
        {'before': 1},
        {'after': 1},
        {'expect': 'idle'},
        {'polls': summary['polls'][:4]},
        {'polls': summary['polls'] + [poll(2, 'idle')]},
    ]:
        assert compute({**summary, **update}, rows)['issues']
    assert compute({**summary, 'samples': 0}, [])['issues']


@pytest.mark.parametrize(
    'update',
    [
        {'errors': ['joint_reflex']},
        {'robot_mode': 5},
        {'robot_s': 0},
        {'stamp_ns': 0},
        {'f_t_ee': pose(5)},
    ],
)
def test_flags_faults_and_stale_data(run, update):
    summary, rows = run
    rows[36].update(update)
    assert compute(summary, rows)['issues']


def test_missing_interval(run):
    summary, rows = run
    del rows[30:41]
    summary['samples'] = len(rows)
    m = compute(summary, rows)
    assert m['issues'] and 'peaks' not in m


def test_offline_replay_rejects_corruption_and_preserves_data(tmp_path, run):
    summary, rows = run
    data = tmp_path / 'data'
    data.mkdir()
    (data / 'summary.json').write_text(json.dumps(summary))
    raw = data / 'states.jsonl'
    content = ''.join(json.dumps(r) + '\n' for r in rows)
    raw.write_text(content)
    assert analyze(tmp_path) == 0
    assert raw.read_text() == content
    assert 'moveit → cartesian-impedance' in (tmp_path / 'report.md').read_text()
    for bad in [{'dq': [float('nan')] * 7}, {'t': 0}, {'o_t_ee': [0] * 16}, {'q': []}]:
        rows[1].update(bad)
        raw.write_text(''.join(json.dumps(r) + '\n' for r in rows))
        assert analyze(tmp_path) == 1
        rows[1] = json.loads(content.splitlines()[1])
    raw.write_text(content.splitlines()[0])
    assert analyze(tmp_path) == 1


def test_recorder_is_separate_from_actuation(monkeypatch):
    monkeypatch.setattr(panda_ctl, '_PandaCtlClient', lambda **kw: pytest.fail('control client'))
    monkeypatch.setattr(record_switch, 'record', lambda args: args.expect)
    assert panda_ctl.main(['record-switch', '--expect', 'idle']) == 'idle'
    for bad in ['-1', '0', 'nan', 'inf']:
        with pytest.raises(SystemExit):
            panda_ctl.main(['record-switch', '--before', bad])


@pytest.mark.parametrize('scenario', ['switch', 'timeout', 'interrupt'])
def test_ros_read_only_capture(tmp_path, monkeypatch, scenario):
    """Exercise real Jazzy serialization and service discovery in one isolated process."""
    rclpy = pytest.importorskip('rclpy')
    from controller_manager_msgs.msg import ControllerState
    from controller_manager_msgs.srv import ListControllers
    from multi_mode_control_msgs.msg import Controller
    from multi_mode_control_msgs.srv import GetControllers

    from franka_msgs.msg import FrankaState

    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.setenv('ROS_DOMAIN_ID', '216')
    monkeypatch.setattr(
        record_switch, '__file__', str(tmp_path / 'tools' / 'ctl' / 'record_switch.py')
    )
    original_init = rclpy.init
    calls = 0

    def manager(request, response):
        response.controller = [
            ControllerState(name='panda_arm_controller', state='inactive'),
            ControllerState(name='multi_mode_controller', state='active'),
        ]
        return response

    def mmc(request, response):
        nonlocal calls
        calls += 1
        kind = 'joint' if calls <= 5 or scenario != 'switch' else 'cartesian'
        response.controllers = [
            Controller(name=f'panda_{kind}_impedance_controller', resources=['panda'])
        ]
        return response

    def init_with_source(args):
        remaps = ['--ros-args']
        for endpoint in (
            record_switch.TOPIC,
            '/controller_manager/list_controllers',
            '/multi_mode_controller/get_controllers',
        ):
            remaps += ['-r', f'{endpoint}:=/switch_test{endpoint}']
        original_init(args=args + remaps)
        source = rclpy.create_node('synthetic_switch_source')
        source.create_service(ListControllers, '/controller_manager/list_controllers', manager)
        source.create_service(GetControllers, '/multi_mode_controller/get_controllers', mmc)
        pub = source.create_publisher(FrankaState, record_switch.TOPIC, 5)

        def publish():
            now = source.get_clock().now()
            state = FrankaState()
            state.header.stamp = now.to_msg()
            state.time = now.nanoseconds * 1e-9
            state.robot_mode = 2
            state.o_t_ee = pose(2 if calls > 5 else 0)
            state.f_t_ee = pose()
            pub.publish(state)

        source.create_timer(1 / 60, publish)
        rclpy.get_global_executor().add_node(source)

    monkeypatch.setattr(rclpy, 'init', init_with_source)
    if scenario == 'interrupt':
        original_poll = record_switch.Observer.poll

        def interrupted_poll(observer):
            if calls >= 2:
                raise KeyboardInterrupt
            return original_poll(observer)

        monkeypatch.setattr(record_switch.Observer, 'poll', interrupted_poll)

    code = panda_ctl.main(
        [
            '--timeout',
            '2',
            'record-switch',
            '--before',
            '0.4',
            '--after',
            '0.4',
            '--wait',
            '0.4' if scenario == 'timeout' else '2',
            '--expect',
            'cartesian-impedance',
        ]
    )
    root = next((tmp_path / 'experiments' / 'mode_switch').iterdir())
    m = json.loads((root / 'analysis' / 'metrics.json').read_text())
    if scenario != 'switch':
        assert code == 1 and m['samples'] > 0 and m['issues']
        assert m['status'] == ('interrupted' if scenario == 'interrupt' else 'incomplete')
        assert 'peaks' not in m
        if scenario == 'timeout':
            assert '等待外部切换超时' in m['issues']
        return
    assert code == 0
    assert m['modes'] == ['joint-impedance', 'cartesian-impedance']
    assert m['peaks']['after']['position_mm'] == pytest.approx(2)
