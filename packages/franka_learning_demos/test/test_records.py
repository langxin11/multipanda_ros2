"""Protect experimental evidence across recording, migration and reanalysis."""
import csv
import json
import shutil
import sys

import numpy as np
import pytest

from franka_learning_demos.records import read_run, save_run
from franka_learning_demos.report import write_report


def record(directory, status='completed', samples=3):
    summary = {'status': status, 'execution_success': status == 'completed',
               'simulation_only': False, 'config': {'radius': 0.1},
               'frame': 'panda_link0', 'tip': 'panda_link8', 'center_m': [0., 0., 0.]}
    rows = [[100. + i / 10, i / 10, 0.1, 0., 0., 0.1 + (i+1)/1000, 0., 0.,
             (i+1)/1000, 0., *([0.] * 14)] for i in range(samples)]
    save_run(directory, summary, [[0.1, 0., 0.]], [], rows, ready=[])
    return directory


def raw_bytes(directory):
    return {file.name: file.read_bytes() for file in directory.iterdir() if file.is_file()}


@pytest.mark.parametrize('layout', ['root', 'data', 'legacy'])
def test_reanalysis_preserves_evidence_and_recomputes_known_errors(tmp_path, monkeypatch, layout):
    root = record(tmp_path / 'recorded')
    if layout == 'legacy':
        root = tmp_path / 'legacy'
        shutil.copytree(tmp_path / 'recorded/data', root)
    data = root if layout == 'legacy' else root / 'data'
    before = raw_bytes(data)
    # Numerical recording/analysis must work without a plotting installation.
    monkeypatch.setitem(sys.modules, 'matplotlib', None)
    run = write_report(data if layout == 'data' else root)
    assert run.root == root
    expected = np.sqrt(14 / 3) / 1000
    assert run.metrics['position_rmse_m'] == pytest.approx(expected)
    assert run.metrics['circle_distance_rmse_m'] == pytest.approx(expected)
    assert run.metrics['position_max_m'] == pytest.approx(0.003)
    assert all((data / name).read_bytes() == content for name, content in before.items())
    assert json.loads((root / 'analysis/metrics.json').read_text())['completed'] is True
    manifest = json.loads((root / 'analysis/provenance.json').read_text())
    assert len(manifest['raw_sha256']) == 5
    assert (root / 'report.md').exists()


@pytest.mark.parametrize('status,samples', [('planned_only', 0), ('failed', 0), ('cancelled', 1)])
def test_incomplete_runs_are_reported_without_success_plots(tmp_path, monkeypatch, status, samples):
    root = record(tmp_path, status=status, samples=samples)
    before = raw_bytes(root / 'data')
    monkeypatch.setitem(sys.modules, 'franka_learning_demos.plotting', None)
    run = write_report(root, plots=True)
    assert not run.completed
    assert bool(run.metrics) == bool(samples)
    assert '此记录未完成执行' in (root / 'report.md').read_text()
    assert not (root / 'figures').exists()
    assert raw_bytes(root / 'data') == before


@pytest.mark.parametrize('column,value,reason', [
    ('trajectory_time_s', '0', '严格递增'),
    ('actual_x_m', 'nan', '非有限'),
    ('position_error_m', '1', '位置误差'),
])
def test_corrupt_samples_are_rejected_before_analysis_outputs(tmp_path, column, value, reason):
    root = record(tmp_path)
    path = root / 'data/tracking.csv'
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        names, rows = reader.fieldnames, list(reader)
    rows[1][column] = value
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=names)
        writer.writeheader()
        writer.writerows(rows)
    with pytest.raises(ValueError, match=reason):
        write_report(root)
    assert not (root / 'analysis').exists()


@pytest.mark.parametrize('field,value,reason', [('samples', 4, '采样数量'),
    ('execution_success', False, 'completed'), ('metrics', {'position_rmse_m': 0.}, '指标')])
def test_inconsistent_summary_is_rejected(tmp_path, field, value, reason):
    record(tmp_path)
    path = tmp_path / 'data/summary.json'
    summary = json.loads(path.read_text())
    summary[field] = value
    path.write_text(json.dumps(summary))
    with pytest.raises(ValueError, match=reason):
        read_run(tmp_path)


def test_recording_cannot_overwrite_raw_data(tmp_path):
    record(tmp_path)
    before = raw_bytes(tmp_path / 'data')
    with pytest.raises(FileExistsError):
        record(tmp_path)
    assert raw_bytes(tmp_path / 'data') == before


def test_figures_cannot_be_written_into_raw_data(tmp_path):
    record(tmp_path)
    with pytest.raises(ValueError, match='原始 data'):
        write_report(tmp_path, figure_dir=tmp_path / 'data/figures')


def test_invalid_parameter_failure_still_has_a_report(tmp_path):
    record(tmp_path, status='failed', samples=0)
    path = tmp_path / 'data/summary.json'
    summary = json.loads(path.read_text())
    summary['config']['radius'] = 'nan'
    path.write_text(json.dumps(summary))
    write_report(tmp_path)
    assert '无效参数 `nan`' in (tmp_path / 'report.md').read_text()
