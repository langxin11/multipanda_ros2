#!/usr/bin/env python3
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

"""Recompute a single mode-switch report from raw observations, without ROS."""

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

if __package__:
    from .panda_ctl import ROBOT_MODE_NAMES, pose_from_o_t_ee, quat_angle_distance
else:
    from panda_ctl import ROBOT_MODE_NAMES, pose_from_o_t_ee, quat_angle_distance

# Data quality checks for the 60 Hz broadcaster, not motion limits.
MAX_GAP_S = 0.1
CONTROLLETS = {
    'panda_cartesian_impedance_controller': 'cartesian-impedance',
    'panda_joint_impedance_controller': 'joint-impedance',
}


def mode_of(poll):
    controllers = poll['controllers']
    arm = controllers.get('panda_arm_controller')
    mmc = controllers.get('multi_mode_controller')
    if arm == 'inactive' and mmc == 'inactive':
        return 'idle'
    if arm == 'active' and mmc == 'inactive':
        return 'moveit'
    if arm == 'inactive' and mmc == 'active':
        names = [c['name'] for c in poll['controllets'] if 'panda' in c['resources']]
        if len(names) == 1:
            return CONTROLLETS.get(names[0], 'unknown')
    return 'unknown'


def validate(rows, summary):
    for field in ('before', 'after', 'poll_s'):
        if not 0 < summary[field] < math.inf:
            raise ValueError(f'摘要中的 {field} 时间异常')
    if len(rows) != summary['samples']:
        raise ValueError('原始样本数与摘要不一致')
    last = -1
    for poll in summary['polls']:
        if not (0 <= poll['start'] <= poll['end'] < math.inf and poll['start'] >= last):
            raise ValueError('轮询时间异常')
        last = poll['end']
    last = -1
    for i, row in enumerate(rows, 1):
        if not (0 <= row['t'] < math.inf and row['t'] > last):
            raise ValueError(f'第 {i} 帧接收时间异常')
        last = row['t']
        if not (math.isfinite(row['robot_s']) and isinstance(row['stamp_ns'], int)):
            raise ValueError(f'第 {i} 帧时间戳异常')
        for key in ('q', 'dq', 'tau_j', 'tau_j_d', 'o_t_ee', 'f_t_ee'):
            v = row[key]
            if len(v) != (16 if key.endswith('_ee') else 7) or not all(map(math.isfinite, v)):
                raise ValueError(f'第 {i} 帧 {key} 数据异常')
            if key.endswith('_ee'):
                x, y, z = v[:3], v[4:7], v[8:11]
                cross = [
                    x[1] * y[2] - x[2] * y[1],
                    x[2] * y[0] - x[0] * y[2],
                    x[0] * y[1] - x[1] * y[0],
                ]
                if (
                    math.dist(v[3::4], [0, 0, 0, 1]) > 1e-4
                    or math.dist(cross, z) > 1e-4
                    or abs(sum(a * b for a, b in zip(x, y))) > 1e-4
                    or any(abs(math.hypot(*axis) - 1) > 1e-4 for axis in (x, y, z))
                ):
                    raise ValueError(f'第 {i} 帧 {key} 非有效刚体变换')


def peaks(rows, reference):
    pos, quat = pose_from_o_t_ee(reference['o_t_ee'])
    poses = [pose_from_o_t_ee(r['o_t_ee']) for r in rows]

    def per_joint(key, delta=False):
        return [
            max(abs(r[key][j] - (reference[key][j] if delta else 0)) for r in rows)
            for j in range(7)
        ]

    return {
        'samples': len(rows),
        'position_mm': 1000 * max(math.dist(pos, p) for p, _ in poses),
        'angle_deg': math.degrees(max(quat_angle_distance(quat, q) for _, q in poses)),
        'abs_dq_rad_s': per_joint('dq'),
        'delta_q_rad': per_joint('q', True),
        'delta_tau_j_nm': per_joint('tau_j', True),
        'delta_tau_j_d_nm': per_joint('tau_j_d', True),
    }


def compute(summary, rows):
    validate(rows, summary)
    polls = summary['polls']
    modes = [mode_of(p) for p in polls]
    issues = []
    result = {
        'status': summary['status'],
        'samples': len(rows),
        'issues': issues,
        'expect': summary['expect'],
        'modes': [m for i, m in enumerate(modes) if not i or modes[i - 1] != m],
        'errors': sorted({error for r in rows for error in r['errors']}),
        'robot_modes': sorted({ROBOT_MODE_NAMES.get(r['robot_mode'], 'UNKNOWN') for r in rows}),
    }
    if summary['status'] != 'finished':
        issues.append(summary.get('error', '记录被中断'))
    if result['errors'] or any(r['robot_mode'] not in (1, 2) for r in rows):
        issues.append('存在当前错误或 IDLE/MOVE 以外的机器人状态')
    if 'unknown' in modes or len(result['modes']) != 2:
        issues.append('未观察到唯一、可识别的模式切换')
        return result
    if summary['expect'] and result['modes'][1] != summary['expect']:
        issues.append(f'目标与预期 {summary["expect"]} 不符')

    change = modes.index(result['modes'][1])
    # Conservatively include the full duration of both service queries.
    lo, hi = polls[change - 1]['start'], polls[change]['end']
    start, end = lo - summary['before'], hi + summary['after']
    result['bracket_s'] = [lo, hi]
    if hi - lo > 2 * summary['poll_s']:
        issues.append('模式变化区间超过两个轮询周期')
    if polls[-1]['start'] < end or polls[0]['end'] > start:
        issues.append('前后模式观察时长不足')
    window = [r for r in rows if start <= r['t'] <= end]
    before = [r for r in window if r['t'] < lo]
    during = [r for r in window if lo <= r['t'] <= hi]
    after = [r for r in window if r['t'] > hi]
    if len(before) < 2 or not during or len(after) < 2:
        issues.append('切换前、区间内或切换后样本不足')
        return result

    gaps = {}
    for key, scale in [('t', 1), ('stamp_ns', 1e-9), ('robot_s', 1)]:
        intervals = [(r[key] - l[key]) * scale for l, r in itertools.pairwise(window)]
        gaps[key] = max(intervals)
        if min(intervals) <= 0 or max(intervals) > MAX_GAP_S:
            issues.append(f'{key} 不递增或采样间隔超过 {MAX_GAP_S} 秒')
    result['max_gap_s'] = gaps
    result['received_hz'] = (len(window) - 1) / (window[-1]['t'] - window[0]['t'])
    if before[0]['t'] - start > MAX_GAP_S or end - after[-1]['t'] > MAX_GAP_S:
        issues.append('采样未覆盖分析窗口两端')
    ref = before[-1]
    if any(math.dist(r['f_t_ee'], ref['f_t_ee']) > 1e-5 for r in window):
        issues.append('F_T_EE 在窗口内发生变化，末端参考点可能不一致')
    result['reference_s'] = ref['t']
    result['peaks'] = {
        key: peaks(part, ref)
        for key, part in (('before', before), ('during', during), ('after', after))
    }
    return result


def report(metrics):
    issues = metrics['issues']
    lines = [
        '# 单臂模式切换观察',
        '',
        ' → '.join(metrics['modes']) or '无模式观测',
        f'\n记录状态 `{metrics["status"]}`，共 {metrics["samples"]} 帧。'
        + ('需要复核。' if issues else '已覆盖观察窗口。'),
        '机器人状态 ' + (', '.join(metrics['robot_modes']) or '无数据') + '。',
        '当前错误 ' + (', '.join(metrics['errors']) or '未观测到') + '。',
        *[f'- {issue}' for issue in issues],
    ]
    if 'bracket_s' in metrics:
        lo, hi = metrics['bracket_s']
        lines += [
            '',
            (
                f'相对记录起点的轮询区间为 {lo:.4f} 至 {hi:.4f} s，宽 {(hi - lo) * 1000:.1f} ms。'
                '区间宽度不代表控制器切换耗时。'
            ),
        ]
    if 'peaks' in metrics:
        lines += [
            '',
            (
                f'以切换区间前最后一帧（{metrics["reference_s"]:.4f} s）为基准。'
                '位置和姿态取 O_T_EE，关节速度取绝对值，其余为相对基准的变化量。均列出采样峰值。'
            ),
            '',
            '| 阶段 | 帧数 | 位移 mm | 转角 ° | 速度 rad/s | 实测力矩变化 N·m | 期望力矩变化 N·m |',
            '|---|---:|---:|---:|---:|---:|---:|',
        ]
        for key, title in [('before', '切换前'), ('during', '轮询区间'), ('after', '切换后')]:
            p = metrics['peaks'][key]
            lines.append(
                f'| {title} | {p["samples"]} | {p["position_mm"]:.3f} | '
                f'{p["angle_deg"]:.3f} | {max(p["abs_dq_rad_s"]):.4f} | '
                f'{max(p["delta_tau_j_nm"]):.3f} | {max(p["delta_tau_j_d_nm"]):.3f} |'
            )
        lines += [
            '',
            f'分析窗口内平均接收频率 {metrics["received_hz"]:.1f} Hz。最大帧间隔（ms） '
            + '，'.join(f'{k} {v * 1000:.2f}' for k, v in metrics['max_gap_s'].items()),
        ]
    lines += [
        '',
        (
            '按接收时间分段。状态广播和轮询可能漏掉短暂变化。'
            '本报告仅描述观测数据，不判定运动安全性或实时控制稳定性。'
        ),
        '',
    ]
    return '\n'.join(lines)


def analyze(run):
    data = run / 'data'
    try:
        summary = json.loads((data / 'summary.json').read_text())
        with (data / 'states.jsonl').open() as f:
            metrics = compute(summary, [json.loads(line) for line in f])
        output = run / 'analysis'
        output.mkdir(exist_ok=True)
        (output / 'metrics.json').write_text(
            json.dumps(metrics, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
        )
        (run / 'report.md').write_text(report(metrics))
    except (OSError, KeyError, TypeError, ValueError, OverflowError, AttributeError) as exc:
        print(f'分析失败，{exc}', file=sys.stderr)
        return 1
    print(f'报告 {run / "report.md"}')
    for issue in metrics['issues']:
        print(f'需要复核：{issue}', file=sys.stderr)
    return int(bool(metrics['issues']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Experiment directory containing data/')
    sys.exit(analyze(parser.parse_args().run))
