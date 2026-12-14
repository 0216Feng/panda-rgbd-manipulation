#!/usr/bin/env python3
"""Plot verified cache diagnosis without dropping failed-task callbacks."""

import argparse
import hashlib
import json
from pathlib import Path

from archive_conditioning_cache_ablation import verify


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
    groups = measured['groups']
    labels = ['Uncached (0)', 'Exact LRU (8192)']
    colors = ['#2563eb', '#c43c39']
    figure, axes = plt.subplots(1, 2, figsize=(10, 4.6))
    rates = [g['plans_passed'] / g['attempts'] for g in groups]
    axes[0].bar(labels, rates, color=colors, width=.55)
    axes[0].set_ylim(0, 1)
    axes[0].yaxis.set_major_formatter(PercentFormatter(1))
    axes[0].set_title('Task plans passing all three stages')
    axes[0].set_ylabel('Passed / all attempts')
    for i, group in enumerate(groups):
        axes[0].text(i, rates[i] + .035, f"{group['plans_passed']}/{group['attempts']}", ha='center')
    hits = [g['cache_hits'] / g['metric_invocations'] for g in groups]
    axes[1].bar(labels, hits, color=colors, width=.55)
    axes[1].set_ylim(0, 1)
    axes[1].yaxis.set_major_formatter(PercentFormatter(1))
    axes[1].set_title('Cache hits / all metric invocations')
    for i, rate in enumerate(hits):
        axes[1].text(i, rate + .035, f'{100 * rate:.2f}%', ha='center')
    figure.suptitle('12 paired attempts: no plan-success improvement')
    figure.text(.5, .025, 'Planning only; all failures retained; no physical or general performance claim.', ha='center', fontsize=9)
    figure.tight_layout(rect=(0, .06, 1, .94))
    args.output.mkdir(parents=True)
    for extension in ('png', 'svg'):
        figure.savefig(args.output / f'outcomes.{extension}', dpi=160)
    plt.close(figure)

    paired = measured['matched_call_durations']
    figure, axes = plt.subplots(2, 1, figsize=(11, 7.5), sharex=True, gridspec_kw={'height_ratios': [2, 1]})
    indexes = list(range(len(paired)))
    axes[0].plot(indexes, [p['uncached_mean_us'] for p in paired], 'o-', color=colors[0], label=labels[0])
    axes[0].plot(indexes, [p['cached_mean_us'] for p in paired], 's-', color=colors[1], label=labels[1])
    axes[0].set_ylabel('Mean elapsed time per metric invocation (us)')
    axes[0].legend(frameon=False)
    axes[0].grid(axis='y', alpha=.25)
    reduction = [100 * p['relative_reduction'] for p in paired]
    axes[1].bar(indexes, reduction, color=['#23855b' if value >= 0 else colors[1] for value in reduction])
    axes[1].axhline(0, color='#555555', linewidth=.8)
    axes[1].axhline(25, color='#23855b', linestyle='--', label='25% predeclared median target')
    axes[1].set_ylabel('Time reduction (%)')
    axes[1].set_ylim(min(-15, min(reduction) - 3), 32)
    axes[1].legend(frameon=False, fontsize=8)
    axes[1].set_xticks(indexes)
    axes[1].set_xticklabels([f"{'Free' if p['task_id'].endswith('free') else 'Barrier'}\n{p['seed']}/call{p['call']}" for p in paired], fontsize=8)
    median = 100 * measured['median_metric_duration_reduction']
    figure.suptitle(f'15/18 matched calls; median reduction {median:.2f}% (negative means slower)')
    figure.text(.5, .02, 'Failed-task calls included. Nested elapsed times are not additive; sampled states can differ.', ha='center', fontsize=9)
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
                    note='Hashes reference normalized archived inputs; all failed-task observations included.')
    (args.output / 'plot_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    print(json.dumps({key: value for key, value in metadata.items() if not key.endswith('sha256')}))


if __name__ == '__main__':
    main()
