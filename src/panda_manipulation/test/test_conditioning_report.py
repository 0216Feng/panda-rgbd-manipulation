"""Publication figures must retain the fixed matrix and reject missing metrics."""

from copy import deepcopy
import csv
import importlib.util
from pathlib import Path
import sys

import pytest

pytest.importorskip('matplotlib')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('conditioning_plot', ROOT / 'scripts/plot_conditioning_ablation.py')
plot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plot)


def sample():
    rows = [dict(task_id=task, seed=str(seed), planner=planner, mode=mode,
                 plan_passed=True, conditioning_integrated_cost=1.0,
                 minimum_clearance_m=.01 if task.endswith('barrier') else None,
                 planner_interface_total_s=3.0)
            for task in plot.TASKS for seed in (42, 71, 103)
            for planner in plot.PLANNERS for mode in plot.MODES]
    groups = [dict(task_id=task, planner=planner, mode=mode, attempts=3, successes=3)
              for task in plot.TASKS for planner in plot.PLANNERS for mode in plot.MODES]
    return dict(complete=True, completed_trials=90, groups=groups), dict(development_subset=False), rows


def test_complete_figure_matrix():
    plot.validate_study(*sample())


@pytest.mark.parametrize('change', ['duplicate', 'subset', 'counts', 'missing_cost', 'clearance', 'negative_time'])
def test_invalid_figure_observations_rejected(change):
    summary, manifest, rows = deepcopy(sample())
    if change == 'duplicate':
        rows[-1] = deepcopy(rows[0])
    elif change == 'subset':
        manifest['development_subset'] = True
    elif change == 'counts':
        summary['groups'][0]['successes'] = 2
    elif change == 'missing_cost':
        rows[0]['conditioning_integrated_cost'] = None
    elif change == 'clearance':
        next(row for row in rows if row['task_id'].endswith('barrier'))['minimum_clearance_m'] = 0
    else:
        rows[0]['planner_interface_total_s'] = -1
    with pytest.raises(ValueError):
        plot.validate_study(summary, manifest, rows)


@pytest.mark.parametrize('field,value', [('plan_passed', 'yes'),
                                        ('conditioning_integrated_cost', 'nan'),
                                        ('minimum_clearance_m', 'inf')])
def test_bad_csv_values_rejected(tmp_path, field, value):
    row = dict(plan_passed='False', conditioning_integrated_cost='', minimum_clearance_m='',
               planner_interface_total_s='3')
    row[field] = value
    path = tmp_path / 'measurements.csv'
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(row))
        writer.writeheader()
        writer.writerow(row)
    with pytest.raises(ValueError):
        plot.load_rows(path)


def test_failed_plan_does_not_require_zero_cost():
    summary, manifest, rows = sample()
    rows[0]['plan_passed'] = False
    rows[0]['conditioning_integrated_cost'] = None
    summary['groups'][0]['successes'] = 2
    plot.validate_study(summary, manifest, rows)
