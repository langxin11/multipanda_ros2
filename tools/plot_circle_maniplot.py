#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = [
#     "matplotlib==3.10.8",
#     "numpy==2.2.6",
# ]
# ///
"""Plot a completed circle run using maniplot's Chinese thesis preset."""
import argparse
import json
import sys
from pathlib import Path

for candidate in (Path.home() / 'maniplot', Path(__file__).resolve().parent):
    if (candidate / 'maniplot' / '__init__.py').exists() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import maniplot as mplt


def read_run(directory):
    summary = json.loads((directory / 'summary.json').read_text(encoding='utf-8'))
    if summary['status'] != 'completed' or not summary['execution_success']:
        raise ValueError('需要 completed 状态且执行成功的实验记录')
    _, tracking = mplt.load_csv(directory / 'tracking.csv')
    _, target = mplt.load_csv(directory / 'target.csv')
    time = tracking['trajectory_time_s']
    reference = np.column_stack([tracking[f'ref_{axis}_m'] for axis in 'xyz'])
    actual = np.column_stack([tracking[f'actual_{axis}_m'] for axis in 'xyz'])
    requested = np.column_stack([target[f'{axis}_m'] for axis in 'xyz'])
    if len(time) != summary['samples'] or len(time) < 2:
        raise ValueError('采样数量与 summary.json 不一致或样本不足')
    if not all(np.all(np.isfinite(values)) for values in (time, reference, actual, requested)):
        raise ValueError('原始记录包含缺失或非有限数据')
    if not np.all(np.diff(time) > 0.0):
        raise ValueError('控制器轨迹时间必须严格递增')

    # Compare reference and feedback from the same controller-state message.
    # Keep every raw sample. Do not interpolate, smooth or shift the time origin.
    errors = actual - reference
    norm = np.linalg.norm(errors, axis=1)
    center = np.asarray(summary['center_m'])
    delta = actual - center
    circle_distance = np.hypot(np.linalg.norm(delta[:, :2], axis=1) - summary['config']['radius'],
                               delta[:, 2])
    metrics = {
        'position_rmse_m': float(np.sqrt(np.mean(norm**2))),
        'position_max_m': float(np.max(norm)),
        'circle_distance_rmse_m': float(np.sqrt(np.mean(circle_distance**2))),
    }
    np.testing.assert_allclose(norm, tracking['position_error_m'], rtol=1e-8, atol=1e-12)
    for name, value in metrics.items():
        np.testing.assert_allclose(value, summary['metrics'][name], rtol=1e-8, atol=1e-12)
    return summary, time, reference, actual, requested, errors, norm, circle_distance, metrics


def plot_geometry(summary, time, reference, actual, requested, output):
    center = np.asarray(summary['center_m'])
    desired_mm = (requested - center) * 1000.0
    reference_mm = (reference - center) * 1000.0
    actual_mm = (actual - center) * 1000.0
    radius_mm = summary['config']['radius'] * 1000.0
    fig, axes = mplt.subplots(nrows=1, ncols=2, layout='thesis_full', height=3.15)
    xy, height = axes

    xy.plot(desired_mm[:, 0], desired_mm[:, 1], color='#64748B', linestyle='--',
            linewidth=1.0, label='请求圆')
    xy.plot(reference_mm[:, 0], reference_mm[:, 1], color='#111827', linestyle='--',
            linewidth=1.0, label='控制器参考')
    xy.plot(actual_mm[:, 0], actual_mm[:, 1], color=mplt.XYZ_COLORS['z'],
            linewidth=1.2, label=r'关节反馈 $\mathrm{FK}$')
    xy.set(xlabel=r'$x-x_c$ ($\mathrm{mm}$)', ylabel=r'$y-y_c$ ($\mathrm{mm}$)',
           xlim=(-1.12 * radius_mm, 1.12 * radius_mm),
           ylim=(-1.12 * radius_mm, 1.12 * radius_mm))
    xy.set_aspect('equal', adjustable='box')
    xy.set_title(r'圆轨迹的 $XY$ 投影')

    height.plot(time, reference_mm[:, 2], color='#111827', linestyle='--',
                linewidth=1.0, label='控制器参考')
    height.plot(time, actual_mm[:, 2], color=mplt.XYZ_COLORS['z'],
                label=r'关节反馈 $\mathrm{FK}$')
    height.set(xlabel=r'轨迹时间 $t$ ($\mathrm{s}$)', ylabel=r'高度偏差 $z-z_c$ ($\mathrm{mm}$)',
               xlim=(0.0, summary['planned_duration_s']))
    height.set_title('法兰高度偏差')
    fig.legend(*xy.get_legend_handles_labels(), loc='outside upper center', ncol=3)
    mplt.add_panel_labels(axes, loc=(0.06, 1.03))
    for axis in axes:
        axis.tick_params(labelfontfamily='Liberation Serif')
        axis.texts[-1].set_fontfamily('Liberation Serif')
    mplt.savefig(fig, f'{output}-trajectory')
    plt.close(fig)


def plot_errors(summary, time, errors, norm, circle_distance, metrics, output):
    fig, axes = mplt.subplots(nrows=2, ncols=1, layout='thesis_full', height=4.65, sharex=True)
    for index, axis in enumerate('xyz'):
        axes[0].plot(time, errors[:, index] * 1000.0, color=mplt.XYZ_COLORS[axis],
                     label=rf'$e_{axis}$')
    axes[0].axhline(0.0, color='#64748B', linestyle=':', linewidth=0.7)
    axes[0].set_ylabel(r'位置误差 $e_i$ ($\mathrm{mm}$)')
    axes[0].set_title('同一时刻的反馈位置减参考位置')
    axes[0].legend(loc='lower center', bbox_to_anchor=(0.5, 1.15), ncol=3)

    axes[1].plot(time, norm * 1000.0, color='#D55E00', label=r'跟踪误差 $\|\mathbf{e}_p\|_2$')
    axes[1].plot(time, circle_distance * 1000.0, color='#005596', label=r'到请求圆的距离 $d_c$')
    axes[1].set(xlabel=r'轨迹时间 $t$ ($\mathrm{s}$)', ylabel=r'距离 ($\mathrm{mm}$)',
                xlim=(0.0, summary['planned_duration_s']), ylim=(0.0, None))
    axes[1].set_title(r'跟踪 $\mathrm{RMSE}$ '
                      rf"$ {metrics['position_rmse_m']*1000:.3f}\,\mathrm{{mm}}$"
                      rf"    最大值 $ {metrics['position_max_m']*1000:.3f}\,\mathrm{{mm}}$")
    axes[1].legend(loc='lower center', bbox_to_anchor=(0.5, 1.15), ncol=2)
    mplt.add_panel_labels(axes, loc=(0.025, 1.03))
    for axis in axes:
        axis.tick_params(labelfontfamily='Liberation Serif')
        axis.texts[-1].set_fontfamily('Liberation Serif')
    mplt.savefig(fig, f'{output}-errors')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='含 summary.json、target.csv 和 tracking.csv 的目录')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    data = read_run(args.directory)
    summary, time, reference, actual, requested, errors, norm, circle_distance, metrics = data
    mplt.use_style('cn_thesis')
    # MathText needs a CJK-capable default font for labels containing Chinese and
    # equations together. Equations/units use STIX and numeric ticks use Liberation.
    # Use TrueType Song/Ming fonts: CFF-based Noto TTC files can produce PDF
    # font-type mismatches with Matplotlib's Type 42 export.
    available_fonts = {font.name for font in matplotlib.font_manager.fontManager.ttflist}
    chinese_fonts = [font for font in ('SimSun', 'AR PL UMing CN') if font in available_fonts]
    if not chinese_fonts:
        raise RuntimeError('请安装宋体或 fonts-arphic-uming，以导出嵌入 TrueType 字体的中文图')
    plt.rcParams['font.family'] = chinese_fonts[:1]
    args.output_dir.mkdir(parents=True, exist_ok=True)
    mode = 'sim' if summary.get('simulation_only', True) else 'real'
    output = args.output_dir / f"panda-circle-{mode}-{summary['config']['radius']*100:g}cm"
    plot_geometry(summary, time, reference, actual, requested, output)
    plot_errors(summary, time, errors, norm, circle_distance, metrics, output)
    print(json.dumps({'samples': len(time), 'metrics': metrics, 'maniplot_version': mplt.__version__,
                      'matplotlib_version': matplotlib.__version__, 'numpy_version': np.__version__,
                      'style': 'cn_thesis', 'chinese_font': chinese_fonts[0],
                      'output_dir': str(args.output_dir.resolve())},
                     ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
