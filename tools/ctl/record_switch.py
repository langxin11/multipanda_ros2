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

"""Observe one externally initiated Panda mode change without commanding the arm."""

import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

if __package__:
    from .analyze_switch import analyze, mode_of
    from .panda_ctl import _active_errors_list
else:
    from analyze_switch import analyze, mode_of
    from panda_ctl import _active_errors_list

TOPIC = '/franka_robot_state_broadcaster/robot_state'
POLL_S = 0.2


class Observer:
    """Only FrankaState and the two read-only controller services are needed."""

    def __init__(self, node, stream, timeout):
        import rclpy
        from controller_manager_msgs.srv import ListControllers
        from multi_mode_control_msgs.srv import GetControllers
        from rclpy.qos import qos_profile_sensor_data

        from franka_msgs.msg import FrankaState

        self.node = node
        self.ros = rclpy
        self.stream = stream
        self.timeout = timeout
        self.manager = node.create_client(ListControllers, '/controller_manager/list_controllers')
        self.mmc = node.create_client(GetControllers, '/multi_mode_controller/get_controllers')
        self.start = time.monotonic()
        self.first = self.last = None
        self.count = 0
        node.create_subscription(FrankaState, TOPIC, self.on_state, qos_profile_sensor_data)

    def now(self):
        return time.monotonic() - self.start

    def on_state(self, msg):
        t = self.now()
        stamp = msg.header.stamp
        row = {
            't': t,
            'stamp_ns': stamp.sec * 10**9 + stamp.nanosec,
            'robot_s': msg.time,
            'robot_mode': msg.robot_mode,
            'errors': _active_errors_list(msg.current_errors),
            'last_motion_errors': _active_errors_list(msg.last_motion_errors),
            **{
                key: list(getattr(msg, key))
                for key in ('q', 'dq', 'tau_j', 'tau_j_d', 'o_t_ee', 'f_t_ee')
            },
        }
        self.stream.write(json.dumps(row, allow_nan=False) + '\n')
        if self.first is None:
            self.first = t
        self.last = t
        self.count += 1

    def spin(self, seconds):
        if not self.ros.ok():
            raise KeyboardInterrupt
        self.ros.spin_once(self.node, timeout_sec=max(0.0, min(seconds, 0.05)))

    def query(self, client):
        # Keep processing state callbacks during both discovery and RPC latency.
        deadline = self.now() + self.timeout
        while not client.service_is_ready() and self.now() < deadline:
            self.spin(deadline - self.now())
        if not client.service_is_ready():
            raise TimeoutError(f'服务不可用 {client.srv_name}')
        future = client.call_async(client.srv_type.Request())
        while not future.done() and self.now() < deadline:
            self.spin(deadline - self.now())
        if not future.done():
            raise TimeoutError(f'服务超时 {client.srv_name}')
        return future.result()

    def poll(self):
        start = self.now()
        controllers = {c.name: c.state for c in self.query(self.manager).controller}
        active = []
        if controllers.get('multi_mode_controller') == 'active':
            active = [
                {'name': c.name, 'resources': list(c.resources)}
                for c in self.query(self.mmc).controllers
            ]
        return {
            'start': start,
            'end': self.now(),
            'controllers': controllers,
            'controllets': active,
        }


def observe(observer, summary):
    polls = summary['polls']
    ready = changed = None
    while True:
        poll = observer.poll()
        polls.append(poll)
        mode = mode_of(poll)
        initial = mode_of(polls[0])
        now = poll['end']
        if mode == 'unknown':
            raise RuntimeError('无法唯一确定单臂控制模式')
        if initial == summary['expect']:
            raise RuntimeError('初始模式已是预期目标，未观察到切换')
        if observer.last is None:
            if now > observer.timeout:
                raise TimeoutError(f'未收到 {TOPIC}')
        elif now - observer.last > 1.0:
            raise TimeoutError('FrankaState 数据中断超过 1 秒')

        if changed is None and mode != initial:
            changed = now
            print(f'观察到 {initial} → {mode}，继续记录 {summary["after"]} 秒。', flush=True)
        elif changed is not None:
            if poll['start'] >= changed + summary['after']:
                return
        elif ready is None:
            if (
                observer.first is not None
                and poll['start'] >= max(observer.first, polls[0]['end']) + summary['before']
            ):
                ready = now
                print(
                    f'基线已记录，当前为 {mode}。等待外部切换，记录器不会控制机械臂。', flush=True
                )
        elif now - ready >= summary['wait']:
            raise TimeoutError('等待外部切换超时')

        while observer.now() < poll['start'] + POLL_S:
            observer.spin(poll['start'] + POLL_S - observer.now())


def record(args):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    started = datetime.now().astimezone()
    root = Path(__file__).resolve().parents[2] / 'experiments' / 'mode_switch'
    run = root / started.strftime('%Y%m%d-%H%M%S-%f')
    data = run / 'data'
    data.mkdir(parents=True)
    print(f'只读记录目录 {run}', flush=True)
    summary = {
        'started': started.isoformat(),
        'domain': os.getenv('ROS_DOMAIN_ID', '0'),
        'topic': TOPIC,
        'poll_s': POLL_S,
        'expect': args.expect,
        'before': args.before,
        'after': args.after,
        'wait': args.wait,
        'timeout': args.timeout,
        'polls': [],
        'status': 'incomplete',
    }
    node = observer = None
    try:
        rclpy.init(args=[])
        node = rclpy.create_node('panda_switch_observer')
        summary['topic'] = node.resolve_topic_name(TOPIC)
        with (data / 'states.jsonl').open('x', buffering=1) as stream:
            observer = Observer(node, stream, args.timeout)
            observe(observer, summary)
        summary['status'] = 'finished'
    except (KeyboardInterrupt, ExternalShutdownException):
        summary['status'] = 'interrupted'
    except Exception as exc:  # noqa: BLE001 - retain partial data on ROS callback failures
        summary['error'] = str(exc)
        print(f'记录未完成，{exc}', file=sys.stderr)
    finally:
        summary['samples'] = observer.count if observer else 0
        (data / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False))
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return analyze(run)
