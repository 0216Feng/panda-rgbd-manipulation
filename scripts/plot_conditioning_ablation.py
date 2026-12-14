#!/usr/bin/env python3
"""Render source-bound conditioning-study figures without editing observations."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np


MODES = ['upstream', 'control', 'objective']
LABELS = ['Original', 'Wrapper control', 'Custom objective']
COLORS = ['#2763AA', '#6C7178', '#20865A']
TASKS = ['baseline_free', 'baseline_barrier', 'mirrored_barrier', 'wide_free', 'wide_barrier']
TASK_LABELS = ['Baseline free', 'Baseline barrier', 'Mirrored barrier', 'Wide free', 'Wide barrier']
PLANNERS = ['PRMkConfigDefault', 'RRTstarkConfigDefault']
PLANNER_LABELS = ['PRM', 'RRTstar']


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_rows(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    numeric = ['minimum_clearance_m', 'conditioning_integrated_cost', 'planner_interface_total_s']
    for row in rows:
        if row['plan_passed'] not in ('True', 'False'):
            raise ValueError('CSV has invalid plan status')
        row['plan_passed'] = row['plan_passed'] == 'True'
        for name in numeric:
            value = row[name]
            row[name] = None if value == '' else float(value)
            if row[name] is not None and not math.isfinite(row[name]):
                raise ValueError(f'nonfinite plotted metric: {name}')
    return rows


def save(fig, output, name):
    fig.savefig(output / f'{name}.png', dpi=160, facecolor='white')
    fig.savefig(output / f'{name}.svg', facecolor='white')
    plt.close(fig)


def validate_study(summary, manifest, rows):
    expected = {(task, str(seed), planner, mode) for task in TASKS
                for seed in (42, 71, 103) for planner in PLANNERS for mode in MODES}
    actual = [(r['task_id'], r['seed'], r['planner'], r['mode']) for r in rows]
    if (not summary.get('complete') or summary.get('completed_trials') != 90 or
            manifest.get('development_subset') is not False or
            len(actual) != 90 or set(actual) != expected):
        raise ValueError('plots require all 90 unique protocol cells, not a subset')
    groups = {(g['planner'], g['task_id'], g['mode']): g for g in summary['groups']}
    if len(groups) != 30:
        raise ValueError('summary group inventory differs from the matrix')
    for key, group in groups.items():
        selected = [r for r in rows if (r['planner'], r['task_id'], r['mode']) == key]
        if group['attempts'] != len(selected) or group['successes'] != sum(r['plan_passed'] for r in selected):
            raise ValueError('summary counts differ from observations')
    for row in rows:
        if row['plan_passed'] and row['conditioning_integrated_cost'] is None:
            raise ValueError('successful plan has no diagnostic cost')
        if row['plan_passed'] and row['task_id'].endswith('barrier'):
            if row['minimum_clearance_m'] is None or row['minimum_clearance_m'] <= 0:
                raise ValueError('successful barrier plan has no positive clearance')
        if row['planner_interface_total_s'] is not None and row['planner_interface_total_s'] < 0:
            raise ValueError('negative pipeline timing')


def format_axis(ax):
    ax.spines[['top', 'right']].set_visible(False)
    ax.grid(axis='y', color='#E5E7EB', linewidth=.7)
    ax.set_axisbelow(True)


def success_matrix(summary, output):
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 5.1), layout='constrained')
    cmap = ListedColormap(['#F1D1D3', '#F4DFC3', '#D4DFEC', '#C3E3D6'])
    for planner, title, ax in zip(PLANNERS, PLANNER_LABELS, axes):
        groups = {(g['task_id'], g['mode']): g for g in summary['groups'] if g['planner'] == planner}
        values = np.array([[groups[(task, mode)]['successes'] for mode in MODES] for task in TASKS])
        ax.imshow(values, cmap=cmap, vmin=0, vmax=3, aspect='auto')
        for y, task in enumerate(TASKS):
            for x, mode in enumerate(MODES):
                group = groups[(task, mode)]
                ax.text(x, y, f'{group["successes"]} / {group["attempts"]}', ha='center', va='center', fontsize=13)
        ax.set_xticks(range(3), ['Original', 'Control', 'Custom'])
        ax.set_yticks(range(5), TASK_LABELS)
        ax.set_title(title, fontsize=12)
        ax.tick_params(length=0)
        ax.spines[:].set_visible(False)
    fig.suptitle('Audited joint-space plan success', fontsize=15)
    fig.supxlabel('Every attempted seed remains in the denominator. These are not physical grasp results.', fontsize=9)
    save(fig, output, 'plan_success')


def matched_cost(summary, output):
    fig, axes = plt.subplots(1, 2, figsize=(14, 5.9), layout='constrained', sharey=True)
    labels = [f'{planner}\n{label}' for planner in PLANNER_LABELS for label in TASK_LABELS]
    all_values = [100 * p['relative_cost_reduction'] for p in summary['matched_success_pairs']]
    for reference, ax in zip(['upstream', 'control'], axes):
        for i, (planner, task) in enumerate((p, t) for p in PLANNERS for t in TASKS):
            pairs = [p for p in summary['matched_success_pairs'] if
                     (p['reference'], p['planner'], p['task_id']) == (reference, planner, task)]
            values = [100 * p['relative_cost_reduction'] for p in pairs]
            if pairs:
                offsets = np.linspace(-.12, .12, len(pairs)) if len(pairs) > 1 else [0]
                ax.scatter(i + np.array(offsets), values, s=32,
                           color=COLORS[0 if planner == PLANNERS[0] else 2], zorder=3)
                ax.plot([i-.22, i+.22], [np.median(values)] * 2, color='#202428', linewidth=1.3)
            ax.text(i, .98, f'n={len(pairs)}', transform=ax.get_xaxis_transform(), ha='center', va='top', fontsize=8)
        ax.axhline(0, color='#6C7178', linewidth=.9)
        ax.axhline(5, color='#B35E32', linewidth=1, linestyle='--', label='5% descriptive target')
        ax.set_xticks(range(10), labels, rotation=48, ha='right', fontsize=8)
        ax.set_title('Custom vs ' + ('original' if reference == 'upstream' else 'wrapper control'))
        if all_values and max(abs(v) for v in all_values) > 100:
            ax.set_yscale('symlog', linthresh=5)
        format_axis(ax)
    axes[0].set_ylabel('Relative diagnostic cost reduction (%)\nPositive values favor custom cost')
    axes[1].legend(loc='lower left', fontsize=8)
    fig.suptitle('Successful matched pairs only', fontsize=15)
    fig.supxlabel('Dots: individual seeds. Lines: group medians. Failures have no assigned zero cost.', fontsize=9)
    save(fig, output, 'matched_cost')


def clearances(rows, output):
    fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.8), layout='constrained', sharey=True)
    barriers = [TASKS[i] for i in (1, 2, 4)]
    for planner, title, ax in zip(PLANNERS, PLANNER_LABELS, axes):
        for task_index, task in enumerate(barriers):
            for mode_index, mode in enumerate(MODES):
                selected = [r for r in rows if (r['planner'], r['task_id'], r['mode']) == (planner, task, mode)]
                values = [1000 * r['minimum_clearance_m'] for r in selected
                          if r['plan_passed'] and r['minimum_clearance_m'] is not None]
                x = task_index + (mode_index-1) * .24
                if values:
                    offsets = np.linspace(-.045, .045, len(values)) if len(values) > 1 else [0]
                    ax.scatter(x + np.array(offsets), values, s=35, color=COLORS[mode_index],
                               label=LABELS[mode_index] if task_index == 0 else None, zorder=3)
                ax.text(x, .98, f'{len(values)}/{len(selected)}', transform=ax.get_xaxis_transform(),
                        ha='center', va='top', fontsize=8, color=COLORS[mode_index])
        ax.axhline(5, linestyle='--', color='#B35E32', linewidth=1, label='5 mm margin')
        ax.set_xticks(range(3), ['Baseline barrier', 'Mirrored barrier', 'Wide barrier'])
        ax.set_xlim(-.5, 2.5)
        ax.set_title(title)
        ax.set_yscale('log')
        format_axis(ax)
    axes[0].set_ylabel('Minimum world clearance (mm, log scale)')
    handles = [plt.Line2D([], [], marker='o', linestyle='', color=color, label=label)
               for color, label in zip(COLORS, LABELS)]
    axes[1].legend(handles=handles, loc='lower left', fontsize=8)
    fig.suptitle('Clearance of audited successful plans', fontsize=15)
    fig.supxlabel('Labels show plotted successes / all attempts. Failed plans are missing measurements, not zero clearance.', fontsize=9)
    save(fig, output, 'world_clearance')


def pipeline_times(rows, output):
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 5.2), layout='constrained', sharey=True)
    for planner, title, ax in zip(PLANNERS, PLANNER_LABELS, axes):
        for index, mode in enumerate(MODES):
            selected = [r for r in rows if (r['planner'], r['mode']) == (planner, mode)]
            observed = [r for r in selected if r['planner_interface_total_s'] is not None]
            for j, row in enumerate(observed):
                offset = -.15 + .30 * j / max(1, len(observed)-1)
                ax.scatter(index + offset, row['planner_interface_total_s'], s=19,
                           marker='o' if row['plan_passed'] else 'x',
                           color=COLORS[index], alpha=.75, zorder=3)
            ax.text(index, .98, f'n={len(observed)}/{len(selected)}', transform=ax.get_xaxis_transform(), ha='center', va='top', fontsize=9)
        ax.set_xticks(range(3), ['Original', 'Control', 'Custom'])
        ax.set_title(title)
        format_axis(ax)
    axes[0].set_ylabel('Total pipeline call wall time (s)')
    axes[1].legend(handles=[plt.Line2D([], [], marker='o', linestyle='', color='#44484D', label='Audited success'),
                           plt.Line2D([], [], marker='x', linestyle='', color='#44484D', label='Failure')], loc='lower left')
    fig.suptitle('Pipeline timings include every observed attempt', fontsize=15)
    fig.supxlabel('Failures may stop before three stages. Timings include adapters, retiming and audit, not pure solver or physics time.', fontsize=9)
    save(fig, output, 'pipeline_time')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    summary = json.loads((args.study / 'summary.json').read_text())
    manifest = json.loads((args.study / 'study_manifest.json').read_text())
    rows = load_rows(args.study / 'measurements.csv')
    validate_study(summary, manifest, rows)
    args.output.mkdir(parents=True, exist_ok=False)
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10,
                         'axes.titlesize': 12, 'axes.labelsize': 10, 'svg.fonttype': 'none'})
    success_matrix(summary, args.output)
    matched_cost(summary, args.output)
    clearances(rows, args.output)
    pipeline_times(rows, args.output)
    metadata = dict(source_commit=manifest['source_commit'], dataset_valid=summary['dataset_valid'],
                    complete=True, plotted_trials=len(rows), physical_execution_verified=False,
                    source_sha256={name: sha(args.study / name) for name in
                                   ('study_manifest.json', 'summary.json', 'measurements.csv')},
                    plotting_script_sha256=sha(Path(__file__)), matplotlib_version=matplotlib.__version__)
    (args.output / 'plot_manifest.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print(json.dumps(metadata))


if __name__ == '__main__':
    main()
