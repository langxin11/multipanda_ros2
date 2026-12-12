"""Analyze one circle experiment without modifying its raw data."""
import argparse
import hashlib
import os
import platform
from pathlib import Path

import numpy as np

from .records import read_run, write_json


def write_report(directory, *, plots=False, figure_dir=None):
    run = read_run(directory)
    output = run.root / 'analysis'
    figures = Path(figure_dir).expanduser().resolve() if figure_dir else run.root / 'figures'
    if figures == run.data or (run.data != run.root and run.data in figures.parents):
        raise ValueError('图表目录不能位于原始 data 目录中')
    output.mkdir(exist_ok=True)
    figure_paths, plotting = {}, None
    if plots and run.completed:
        from .plotting import plot_run
        figure_paths, plotting = plot_run(run, figures)
    summary = run.summary
    metrics = {'schema_version': 1, 'status': summary['status'],
               'execution_success': summary['execution_success'],
               'completed': run.completed, 'samples': len(run.tracking), 'metrics': run.metrics}
    write_json(output / 'metrics.json', metrics)
    source_files = [run.data / 'summary.json', *sorted(run.data.glob('*.csv'))]
    provenance = {
        'schema_version': 1,
        'raw_sha256': {str(path.relative_to(run.root)): hashlib.sha256(path.read_bytes()).hexdigest()
                       for path in source_files},
        'analysis_code_sha256': {name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                                 for name in ('records.py', 'report.py')},
        'python_version': platform.python_version(), 'numpy_version': np.__version__,
        'plotting': plotting,
    }
    write_json(output / 'provenance.json', provenance)
    radius = summary['config']['radius']
    radius_text = f'{radius * 1000:g} mm' if isinstance(radius, (int, float)) and np.isfinite(radius) else f'无效参数 `{radius}`'
    lines = ['# Panda 画圆实验分析', '',
             (
                 f"模式：{'仿真' if summary.get('simulation_only', True) else '真机'}。"
                 f"状态：`{summary['status']}`。采样数：{len(run.tracking)}。"
             ), '',
             (
                 f'半径：{radius_text}。'
                 f"参考点：`{summary['tip']}`，坐标系：`{summary['frame']}`。"
             ), '',
             '| 指标 | 数值 |', '|---|---|']
    for key, label, scale, unit in [
            ('position_rmse_m', '位置跟踪 RMSE', 1000, 'mm'),
            ('position_max_m', '最大位置跟踪误差', 1000, 'mm'),
            ('position_p95_m', '位置误差 P95', 1000, 'mm'),
            ('circle_distance_rmse_m', '到请求圆的距离 RMSE', 1000, 'mm'),
            ('orientation_max_rad', '最大姿态误差', 1, 'rad'),
            ('max_sample_gap_s', '最大采样间隔', 1000, 'ms'),
            ('final_target_error_m', '最后采样点到目标终点距离', 1000, 'mm')]:
        if run.metrics.get(key) is not None:
            lines.append(f'| {label} | {run.metrics[key] * scale:.3f} {unit} |')
    if not run.metrics:
        lines.append('| 跟踪指标 | 无执行采样，不计算 |')
    if not run.completed:
        lines += ['', '**此记录未完成执行，不能作为成功实验或完整跟踪性能的证据。**',
                  f"原因：{summary.get('reason', summary['status'])}。"]
    lines += ['',
              (
                  '误差来自同一控制器消息中参考与关节反馈的 URDF 正运动学，'
                  '不是外部绝对定位精度。跟踪误差包含相位滞后；到圆的距离包含径向和高度偏差。'
              ),
              '所有计算使用原始样本，不平滑、不插值、不移动时间原点。', '',
              (
                  f'[原始摘要]({os.path.relpath(run.data / "summary.json", run.root)}) · '
                  '[数值指标](analysis/metrics.json) · [输入校验与软件版本](analysis/provenance.json)'
              ), '']
    for label, paths in figure_paths.items():
        png, pdf = (os.path.relpath(path, run.root) for path in paths)
        lines += [f'![{label}]({png})', '', f'[{label} PDF]({pdf})', '']
    if not figure_paths:
        lines += ['本次仅生成数值分析。对完成的实验运行统一绘图入口可生成论文图。', '']
    (run.root / 'report.md').write_text('\n'.join(lines), encoding='utf-8')
    return run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='实验目录、data 目录或旧版平铺日志目录')
    parser.add_argument('--no-plots', action='store_true', help='只计算指标和报告，不加载绘图依赖')
    parser.add_argument('--output-dir', type=Path, help='可选的图表目录；默认使用实验目录下的 figures/')
    args = parser.parse_args()
    run = write_report(args.directory, plots=not args.no_plots, figure_dir=args.output_dir)
    print(f'分析报告：{run.root / "report.md"}')
    print(f'状态：{run.summary["status"]}；样本数：{len(run.tracking)}')


if __name__ == '__main__':
    main()
