#!/usr/bin/env python3
"""Plot verified negative range results without hiding coverage faults."""

import argparse
import hashlib
import json
from pathlib import Path

from archive_conditioning_barrier_range import verify, native_groups


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('use a new figure directory')
    snapshot, rows, measured, _ = verify(args.study)
    groups = native_groups(args.study, rows, snapshot['protocol'])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import PercentFormatter

    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10})
    labels = ['Original OMPL', 'Wrapper control', 'Custom objective']
    colors = ['#6b7280', '#2563eb', '#c43c39']
    figure, axis = plt.subplots(figsize=(10, 5.3))
    for index, (label, color) in enumerate(zip(labels, colors)):
        for range_index in range(2):
            group = groups[range_index * 3 + index]
            passed, total = group['native_contract_plans_passed'], group['attempts']
            rate, x = passed / total, range_index + (index - 1) * .25
            axis.bar(x, rate, width=.22, color=color, hatch='///' if index == 0 else None,
                     label=label if range_index == 0 else None)
            lower, upper = group['native_plan_rate_wilson95']
            axis.errorbar(x, rate, yerr=[[rate - lower], [upper - rate]], fmt='none',
                          color=color, capsize=4)
            axis.text(x, upper + .025, f'{passed}/{total}', ha='center')
    axis.set_ylim(0, 1.04)
    axis.yaxis.set_major_formatter(PercentFormatter(1))
    axis.set_ylabel('Native three-stage plan outcome / all attempts')
    axis.set_xticks([0, 1], ['Automatic range', 'Range 0.4'])
    axis.legend(frameon=False, loc='upper left')
    axis.set_title('18 attempts: range tuning did not improve custom task success')
    figure.text(.5, .075, 'Bars use native task outcomes, not the incomplete study-observation verdict. All quality passes: 0/18.', ha='center', fontsize=9)
    figure.text(.5, .035, 'Hatched original OMPL: 6 missing search-statistics logs. Wilson 95% intervals are descriptive, not reliability guarantees.', ha='center', fontsize=9)
    figure.tight_layout(rect=(0, .12, 1, 1))
    args.output.mkdir(parents=True)
    for extension in ('png', 'svg'):
        figure.savefig(args.output / f'outcomes.{extension}', dpi=160)
    plt.close(figure)

    figure, axes = plt.subplots(1, 2, figsize=(10.5, 5))
    for index, (mode, label, color) in enumerate(zip(('control', 'objective'), labels[1:], colors[1:])):
        values = []
        for range_index, distance in enumerate(snapshot['protocol']['ranges']):
            selected = [r['native_search'][1] for r in rows if r['mode'] == mode and r['range'] == distance]
            x = range_index + (index - .5) * .28
            group = next(g for g in measured['groups'] if (g['mode'], g['range']) == (mode, distance))
            axes[0].bar(x, group['median_transfer_reported_new_states'], width=.25,
                        color=color, alpha=.65, label=label if range_index == 0 else None)
            axes[0].scatter([x] * len(selected), [s['reported_new_states'] for s in selected], color=color, s=24, zorder=3)
            values.append(group['objective_invocations'])
        axes[1].plot([0, 1], values, 'o-', color=color, label=label)
    axes[0].set_yscale('log')
    axes[0].set_ylabel('Reported new states in failed transfer (log scale)')
    axes[0].set_title('Median bars; three individual seeds shown')
    axes[0].legend(frameon=False)
    axes[1].set_ylabel('Total state-cost invocations across all reached stages')
    axes[1].ticklabel_format(axis='y', style='sci', scilimits=(0, 0))
    axes[1].set_title('All failures retained; no task-success gain')
    axes[1].legend(frameon=False)
    for axis in axes:
        axis.set_xticks([0, 1], ['Automatic range', 'Range 0.4'])
        axis.grid(axis='y', alpha=.2)
    figure.text(.5, .025, 'Original OMPL counters are unavailable, not zero. Reported states are log counters, not independently audited graph vertices.', ha='center', fontsize=9)
    figure.tight_layout(rect=(0, .07, 1, 1))
    for extension in ('png', 'svg'):
        figure.savefig(args.output / f'search_work.{extension}', dpi=160)
    plt.close(figure)
    for svg in args.output.glob('*.svg'):
        svg.write_text('\n'.join(line.rstrip() for line in svg.read_text().splitlines()) + '\n')
    sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'], plotted_trials=len(rows),
                    dataset_valid=measured['dataset_valid'], evidence_faults=measured['evidence_faults'],
                    plotting_script_sha256=sha(Path(__file__)),
                    source_sha256={name: sha(args.study / name) for name in ('measurements.json', 'summary.json', 'study_manifest.json')},
                    figure_sha256={p.name: sha(p) for p in args.output.iterdir() if p.is_file()},
                    note='Native outcomes remain distinct from missing search statistics. No data gate is waived.')
    (args.output / 'plot_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    print(json.dumps({k: v for k, v in metadata.items() if not k.endswith('sha256')}))


if __name__ == '__main__':
    main()
