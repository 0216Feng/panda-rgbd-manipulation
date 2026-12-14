#!/usr/bin/env python3
"""Declare, run or independently score two fresh and oppositely ordered deferral pairs."""

import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'src/panda_manipulation')]

from diagnostics import run_pad_sensor_wait_capture as capture
from panda_manipulation.resumable_experiment import atomic, digest, read

POLICY = 'prospective_negative_y_deferral_replication_v1'
START_NS = capture.DEFERRAL_METRIC['start_sim_ns']
END_NS = capture.REPLICATION_END_NS
INPUTS = {
    'reference': 'plan.json',
    'smoke': 'result.json',
    'observer': '',
    'treatment_smoke': 'result.json',
    'treatment_observer': '',
    'step': '',
    'controller_clock_profile': '',
}


def current_source():
    def git(*args):
        return subprocess.check_output(['git', *args], cwd=ROOT, text=True).strip()
    if git('status', '--porcelain'):
        raise ValueError('replication requires a clean frozen checkout')
    return git('rev-parse', 'HEAD')


def private(path):
    path = path.resolve()
    if path.parent != capture.PRIVATE:
        raise ValueError('use a direct private artifacts/runs child directory')
    return path


def blocks(out):
    return [dict(block=block, order=list(order), directory=str(out.with_name(out.name + '_' + block)))
            for block, order in capture.REPLICATION_ORDERS.items()]


def input_record(role, path):
    path = path.resolve(strict=True)
    if not path.is_relative_to(capture.PRIVATE):
        raise ValueError('replication inputs must be under private artifacts/runs')
    return dict(path=str(path), sha256=capture.file_hash(path / INPUTS[role]))


def make_plan(out, source, inputs):
    return dict(policy=POLICY, source_commit=source, inputs=inputs, blocks=blocks(out),
                start_sim_ns=START_NS, end_sim_ns=END_NS, baseline_minimum_events=5,
                minimum_baseline_events_per_block=1, maximum_treatment_fraction=0.5,
                require_each_block_nonincrease=True, require_four_complete_tasks=True, retries=0, formal_slots=0)


def read_declaration(out):
    value = read(out / 'plan.json')
    p = value['body']
    if (p != make_plan(out, p['source_commit'], p['inputs']) or set(p['inputs']) != set(INPUTS)
            or value != dict(body=p, plan_id=digest(p))):
        raise ValueError('replication declaration differs')
    return p


def score(rows):
    summary = dict(policy=POLICY, blocks=rows, formal_slots=0, promote_runtime=False)
    if (len(rows) != 2 or any(row['errors'] or not all(row['complete']) or not row['deferral_exercised']
                             for row in rows)):
        return dict(summary, conclusion='inconclusive_incomplete_or_unmatched_blocks')
    base, treatment = (sum(row['above_50ms'][i] for row in rows) for i in (0, 1))
    if base < 5 or any(row['above_50ms'][0] < 1 for row in rows):
        verdict = 'inconclusive_insufficient_prospective_baseline_gaps'
    elif 2*treatment > base or any(row[k][1] > row[k][0] for row in rows for k in ('above_40ms', 'above_50ms')):
        verdict = 'registered_replication_target_not_met'
    else:
        verdict = 'replicated_directional_target_met'
    return dict(summary, baseline_over_50ms=base, treatment_over_50ms=treatment, conclusion=verdict)


def validated_inputs(p):
    paths = {k: Path(v['path']) for k, v in p['inputs'].items()}
    if {k: input_record(k, v) for k, v in paths.items()} != p['inputs']:
        raise ValueError('replication input changed since enrollment')
    return paths


def read_block(slot, p, runtime, reference):
    plan, snapshot, report = capture.read_pair(Path(slot['directory']))
    expected = dict(observer_sha256=p['inputs']['observer']['sha256'],
                    treatment_observer_sha256=p['inputs']['treatment_observer']['sha256'],
                    smoke_sha256=p['inputs']['smoke']['sha256'],
                    treatment_smoke_sha256=p['inputs']['treatment_smoke']['sha256'],
                    step_sha256=p['inputs']['step']['sha256'])
    if (plan['runtime'] != runtime or plan['reference'] != reference
            or plan['policy'] != capture.DEFERRAL_PAIR_POLICY or plan.get('replication_block') != slot['block']
            or plan['order'] != slot['order'] or any(plan[k] != v for k, v in expected.items())):
        raise ValueError('block source, runtime, reference, order or registered observer evidence differs')
    return snapshot, report


def frozen_reference(p, paths):
    runtime, reference = capture.reference_refusal(paths['reference'])
    if Path(runtime[capture.bounded.RUNTIME_KEY]['profile_path']) != paths['controller_clock_profile']:
        raise ValueError('replication must retain the reference controller clock')
    return dict(runtime, source_commit=p['source_commit']), reference


def audit(p):
    rows = []
    snapshots = set()
    runtime, reference = frozen_reference(p, validated_inputs(p))
    for slot in p['blocks']:
        snapshot, report = read_block(slot, p, runtime, reference)
        if snapshot['snapshot_id'] in snapshots:
            raise ValueError('both blocks require independently acquired RGB-D snapshots')
        snapshots.add(snapshot['snapshot_id'])
        rows.append(dict(block=slot['block'], snapshot_id=snapshot['snapshot_id'],
                         complete=[case['physical_success'] for case in report['cases']],
                         errors=report['comparison_errors'],
                         deferral_exercised=report['periodic_deferral']['deferred_steps'] > 0))
        counts = report['matched']
        if counts:
            if any((r['begin_sim_ns'], r['end_sim_ns']) != (START_NS, END_NS) for r in counts):
                raise ValueError('replication must score the exact enrolled exposure')
            for ms in (40, 50):
                rows[-1][f'above_{ms}ms'] = [r[f'coincident_over_{ms}ms'] for r in counts]
    return score(rows)


def execute(out, plan):
    if current_source() != plan['source_commit']:
        raise ValueError('current revision differs from replication declaration')
    paths = validated_inputs(plan)
    runtime, reference = frozen_reference(plan, paths)
    with (out / 'writer.lock').open('a+') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if (out / 'result.json').exists():
            raise ValueError('replication already terminal; use --verify')
        for slot in plan['blocks']:
            path = Path(slot['directory'])
            if (path / 'deferral-pair.json').exists():
                read_block(slot, plan, runtime, reference)
                continue
            print('Replication block: ' + slot['block'], flush=True)
            args = argparse.Namespace(**paths, output_dir=path, deferral_pair=True, pacing_pair=False,
                                      shadow_pair=False, resume=path.exists())
            if capture.run(args, replication_block=slot['block']):
                raise ValueError('replication stopped at ' + slot['block'])
        report = audit(plan)
        atomic(out / 'result.json', report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True, type=Path)
    modes = parser.add_mutually_exclusive_group(required=True)
    for mode in ('declare', 'execute', 'verify'):
        modes.add_argument('--' + mode, action='store_true')
    for name in INPUTS:
        parser.add_argument('--' + name.replace('_', '-'), type=Path)
    args = parser.parse_args()
    out = private(args.output_dir)
    supplied = {name: getattr(args, name) for name in INPUTS}
    if args.declare:
        if not all(supplied.values()) or out.exists() or any(Path(s['directory']).exists() for s in blocks(out)):
            parser.error('declare requires all inputs and unused private paths')
        plan = make_plan(out, current_source(), {k: input_record(k, p) for k, p in supplied.items()})
        out.mkdir()
        result = dict(body=plan, plan_id=digest(plan))
        atomic(out / 'plan.json', result)
    else:
        if any(supplied.values()):
            parser.error('use the frozen declaration; no replacement inputs')
        plan = read_declaration(out)
        result = execute(out, plan) if args.execute else audit(plan)
        if args.verify and read(out / 'result.json') != result:
            raise ValueError('replication differs from independent replay')
    print(json.dumps(result, indent=2, allow_nan=False), flush=True)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, TypeError) as error:
        print('REFUSED:', error, file=sys.stderr)
        raise SystemExit(2)
