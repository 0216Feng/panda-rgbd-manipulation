#!/usr/bin/env python3
"""Render verified single-copy measurements, including failed-task calls."""

import argparse
import hashlib
import json
from pathlib import Path

from archive_conditioning_single_copy import verify


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('use a new figure directory; do not overwrite evidence')
    snapshot, rows, measured, _ = verify(args.study)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import PercentFormatter

    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10})
    labels, colors = ['Two state copies', 'Single state copy'], ['#2563eb', '#c43c39']
    figure, axis = plt.subplots(figsize=(8, 4.8))
    for mode, (label, color) in enumerate(zip(labels, colors)):
        for task_index, task in enumerate(snapshot['protocol']['tasks']):
            selected = [r for r in rows if r['single_copy'] is bool(mode) and r['task_id'] == task['id']]
            passed = sum(r['plan_passed'] for r in selected)
            rate = passed / len(selected)
            x = task_index + (mode - .5) * .34
            axis.bar(x, rate, width=.3, color=color, label=label if task_index == 0 else None)
            axis.text(x, rate + .025, f'{passed}/{len(selected)}', ha='center')
    axis.set_ylim(0, 1.15)
    axis.set_yticks([0, .25, .5, .75, 1])
    axis.yaxis.set_major_formatter(PercentFormatter(1))
    axis.set_ylabel('All three task stages passed / all attempts')
    axis.set_xticks([0, 1], ['Baseline free', 'Baseline barrier'])
    axis.legend(frameon=False, loc='upper right')
    axis.set_title('12 paired Release-build attempts: task outcomes')
    figure.text(.5, .035, 'Planning only. All barrier failures retained; no physical or obstacle-quality improvement.',
                ha='center', fontsize=9)
    figure.tight_layout(rect=(0, .07, 1, 1))
    args.output.mkdir(parents=True)
    for extension in ('png', 'svg'):
        figure.savefig(args.output / f'outcomes.{extension}', dpi=160)
    plt.close(figure)

    paired = measured['matched_call_durations']
    indexes = list(range(len(paired)))
    reduction = [100 * p['relative_reduction'] for p in paired]
    target = 100 * snapshot['protocol']['descriptive_diagnostic_target']['minimum_median_metric_duration_reduction']
    figure, axes = plt.subplots(2, 1, figsize=(11, 7.5), sharex=True, gridspec_kw={'height_ratios': [2, 1]})
    for key, label, color, marker in zip(('double_copy_mean_us', 'single_copy_mean_us'), labels, colors, ('o', 's')):
        axes[0].plot(indexes, [p[key] for p in paired], marker + '-', color=color, label=label)
    axes[0].set_ylabel('Mean elapsed time per metric invocation (us)')
    axes[0].legend(frameon=False)
    axes[0].grid(axis='y', alpha=.25)
    axes[1].bar(indexes, reduction, color=['#23855b' if v >= 0 else colors[1] for v in reduction])
    axes[1].axhline(0, color='#555555', linewidth=.8)
    axes[1].axhline(target, color='#23855b', linestyle='--', label=f'{target:g}% predeclared median target')
    axes[1].set_ylabel('Time reduction (%)')
    axes[1].set_ylim(min(-5, min(reduction) - 3), max(target + 5, max(reduction) + 3))
    axes[1].legend(frameon=False, fontsize=8)
    axes[1].set_xticks(indexes)
    axes[1].set_xticklabels([f"{'Free' if p['task_id'].endswith('free') else 'Barrier'}\n{p['seed']}/call{p['call']}"
                            for p in paired], fontsize=8)
    median = 100 * measured['median_metric_duration_reduction']
    figure.suptitle(f'{len(paired)} matched calls; median reduction {median:.2f}%')
    figure.text(.5, .02, 'Failed-task calls and parity overhead included. No comparison with historical compiler profiles.',
                ha='center', fontsize=9)
    figure.tight_layout(rect=(0, .045, 1, .95))
    for extension in ('png', 'svg'):
        figure.savefig(args.output / f'matched_timing.{extension}', dpi=160)
    plt.close(figure)
    for svg in args.output.glob('*.svg'):
        svg.write_text('\n'.join(line.rstrip() for line in svg.read_text().splitlines()) + '\n')
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'], plotted_trials=len(rows),
                    matched_call_pairs=len(paired), dataset_valid=measured['dataset_valid'],
                    plotting_script_sha256=sha(Path(__file__)),
                    source_sha256={name: sha(args.study / name) for name in ('measurements.json', 'summary.json', 'study_manifest.json')},
                    figure_sha256={p.name: sha(p) for p in args.output.iterdir() if p.is_file()},
                    note='Hashes bind normalized archived inputs. Every failed-task observation is included.')
    (args.output / 'plot_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    print(json.dumps({key: value for key, value in metadata.items() if not key.endswith('sha256')}))


if __name__ == '__main__':
    main()
