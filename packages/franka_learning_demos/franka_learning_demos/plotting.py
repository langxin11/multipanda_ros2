"""The single maniplot renderer used by both offline circle analysis entry points."""
import hashlib
import sys
from pathlib import Path

for candidate in (
    Path.home() / 'Workspace' / 'tools' / 'maniplot',
    Path.home() / 'maniplot',
    Path(__file__).resolve().parent,
):
    if (candidate / 'maniplot' / '__init__.py').exists() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import matplotlib

matplotlib.use('Agg')
import maniplot as mplt
import matplotlib.pyplot as plt
import numpy as np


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
    mplt.savefig(fig, output / 'trajectory')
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
    mplt.savefig(fig, output / 'errors')
    plt.close(fig)


def plot_run(run, output):
    """Render completed runs only; partial/plan-only records still get numeric reports."""
    if not run.completed:
        raise ValueError('正式跟踪图需要 completed 状态且执行成功的记录')
    summary, tracking = run.summary, run.tracking
    time, reference, actual = tracking[:, 1], tracking[:, 2:5], tracking[:, 5:8]
    errors = actual - reference
    norm = np.linalg.norm(errors, axis=1)
    delta = actual - np.asarray(summary['center_m'])
    circle_distance = np.hypot(np.linalg.norm(delta[:, :2], axis=1) - summary['config']['radius'], delta[:, 2])
    mplt.use_style('cn_thesis')
    # CJK-capable MathText default, with TrueType outlines for valid Type 42 PDF
    # embedding. Numeric ticks use Liberation Serif; equations use STIX.
    available = {font.name for font in matplotlib.font_manager.fontManager.ttflist}
    chinese_fonts = [font for font in ('SimSun', 'AR PL UMing CN') if font in available]
    if not chinese_fonts:
        raise RuntimeError('请安装宋体或 fonts-arphic-uming，以导出嵌入 TrueType 字体的中文图')
    plt.rcParams['font.family'] = chinese_fonts[:1]
    output.mkdir(parents=True, exist_ok=True)
    plot_geometry(summary, time, reference, actual, run.target, output)
    plot_errors(summary, time, errors, norm, circle_distance, run.metrics, output)
    paths = {title: (output / f'{name}.png', output / f'{name}.pdf')
             for title, name in [('轨迹与高度偏差', 'trajectory'), ('跟踪误差', 'errors')]}
    metadata = {'maniplot_version': mplt.__version__, 'matplotlib_version': matplotlib.__version__,
                'style': 'cn_thesis', 'chinese_font': chinese_fonts[0], 'png_dpi': 600,
                'plotting_code_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    return paths, metadata
