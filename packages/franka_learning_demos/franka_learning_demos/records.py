"""Shared raw-data format and metrics; recording does not load plotting tools."""
import csv
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path

import numpy as np


TARGET_COLUMNS = ['x_m', 'y_m', 'z_m']
PLAN_COLUMNS = ['time_s', *TARGET_COLUMNS] + [
    f'{kind}_{i}' for kind in ('q_rad', 'dq_rad_s', 'ddq_rad_s2') for i in range(1, 8)]
TRACKING_COLUMNS = ['stamp_s', 'trajectory_time_s', 'ref_x_m', 'ref_y_m', 'ref_z_m',
                    'actual_x_m', 'actual_y_m', 'actual_z_m', 'position_error_m',
                    'orientation_error_rad'] + [
    f'{kind}_q{i}_rad' for kind in ('ref', 'actual') for i in range(1, 8)]


def experiment_root():
    """Find the source checkout in both the host and the Docker workspace."""
    for candidate in (Path(__file__).resolve().parents[3], Path.cwd(), Path.cwd() / 'src'):
        if (candidate / 'packages/franka_learning_demos/package.xml').is_file():
            return candidate / 'experiments'
    return Path.cwd() / 'experiments'


def default_run_directory(real=False):
    return experiment_root() / 'circle' / ('real' if real else 'sim') / datetime.now().strftime('%Y%m%d-%H%M%S-%f')


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')


def read_csv(path, columns):
    # The recorder writes UTF-8; also accept the BOM added by Excel.
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or not set(columns) <= set(reader.fieldnames):
            raise ValueError(f'{path}: 缺少必需的 CSV 列')
        rows = [[float(row[column]) for column in columns] for row in reader]
    values = np.asarray(rows, dtype=float).reshape((-1, len(columns)))
    if not np.all(np.isfinite(values)):
        raise ValueError(f'{path}: 包含非有限数据')
    return values


def calculate_metrics(summary, target, tracking):
    """Use synchronous reference/feedback FK, preserving every recorded sample."""
    if not len(tracking):
        return {}
    if not np.all(np.isfinite(tracking)) or not np.all(np.diff(tracking[:, 1]) > 0.0):
        raise ValueError('采样必须有限，控制器轨迹时间必须严格递增')
    errors = np.linalg.norm(tracking[:, 5:8] - tracking[:, 2:5], axis=1)
    if not np.allclose(errors, tracking[:, 8], rtol=1e-8, atol=1e-12):
        raise ValueError('CSV 位置误差与同一时刻的参考/反馈位置不一致')
    metrics = {
        'position_rmse_m': float(np.sqrt(np.mean(errors**2))),
        'position_max_m': float(np.max(errors)),
        'position_p95_m': float(np.percentile(errors, 95)),
        'orientation_max_rad': float(np.max(tracking[:, 9])),
        'max_sample_gap_s': float(np.max(np.diff(tracking[:, 1]))) if len(tracking) > 1 else None,
    }
    if 'center_m' in summary:
        delta = tracking[:, 5:8] - np.asarray(summary['center_m'])
        distance = np.hypot(np.linalg.norm(delta[:, :2], axis=1) - summary['config']['radius'], delta[:, 2])
        metrics['circle_distance_rmse_m'] = float(np.sqrt(np.mean(distance**2)))
    if len(target):
        metrics['final_target_error_m'] = float(np.linalg.norm(tracking[-1, 5:8] - target[-1]))
    return metrics


@dataclass
class CircleRun:
    root: Path
    data: Path
    summary: dict
    target: np.ndarray
    planned: np.ndarray
    tracking: np.ndarray
    metrics: dict

    @property
    def completed(self):
        return self.summary['status'] == 'completed' and self.summary['execution_success']


def read_run(directory):
    """Accept a run root, its data/ directory, or a legacy flat log directory."""
    directory = Path(directory).expanduser().resolve()
    if (directory / 'data/summary.json').is_file():
        root, data = directory, directory / 'data'
    else:
        root, data = (directory.parent if directory.name == 'data' else directory), directory
    summary = json.loads((data / 'summary.json').read_text(encoding='utf-8'))
    target = read_csv(data / 'target.csv', TARGET_COLUMNS)
    planned = read_csv(data / 'planned.csv', PLAN_COLUMNS)
    tracking = read_csv(data / 'tracking.csv', TRACKING_COLUMNS)
    if len(tracking) != summary['samples']:
        raise ValueError('采样数量与 summary.json 不一致')
    if summary['status'] == 'completed' and (not summary['execution_success'] or len(tracking) < 2):
        raise ValueError('completed 记录必须执行成功且包含至少两个同步样本')
    metrics = calculate_metrics(summary, target, tracking)
    for name, recorded in summary.get('metrics', {}).items():
        if name not in metrics:
            raise ValueError(f'无法从原始采样验证指标：{name}')
        computed = metrics[name]
        if recorded is None and computed is None:
            continue
        if recorded is None or computed is None or not np.isclose(recorded, computed, rtol=1e-8, atol=1e-12):
            raise ValueError(f'重新计算的指标与原始摘要不一致：{name}')
    return CircleRun(root, data, summary, target, planned, tracking, metrics)


def save_run(directory, summary, target, planned, tracking, ready=None):
    """Write a new raw dataset. Existing evidence is never overwritten."""
    data = Path(directory) / 'data'
    data.mkdir(parents=True, exist_ok=False)
    tables = [('target.csv', TARGET_COLUMNS, target), ('planned.csv', PLAN_COLUMNS, planned),
              ('tracking.csv', TRACKING_COLUMNS, tracking)]
    if ready is not None:
        tables.append(('ready_planned.csv', PLAN_COLUMNS, ready))
    for name, columns, rows in tables:
        with (data / name).open('w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(rows)
    summary.update(schema_version=2, samples=len(tracking))
    # Persist status and samples even if subsequent numeric validation fails.
    write_json(data / 'summary.json', summary)
    summary['metrics'] = calculate_metrics(
        summary, np.asarray(target, dtype=float).reshape((-1, 3)),
        np.asarray(tracking, dtype=float).reshape((-1, len(TRACKING_COLUMNS))))
    write_json(data / 'summary.json', summary)
