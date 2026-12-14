#!/usr/bin/env python3
"""Isolate RRTstar barrier failures in a frozen three-mode/two-range study."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import subprocess

from run_conditioned_ompl_smoke import cache_errors, report_errors, single_copy_errors
from run_conditioning_profile import callback_rows
from run_conditioning_single_copy import read_build_profile, build_profile_errors
from run_conditioning_ablation import (
    ROOT, SOURCES, SOURCE_FILES, METRICS, digest, git, trial_command, run_trial,
    load_capture, binding_errors, paired_fingerprint,
)


PROTOCOL = ROOT / 'docs/protocols/conditioning_barrier_range_v1.json'


def matrix(protocol):
    trials = []
    for seed_index, seed in enumerate(protocol['seeds']):
        ranges = protocol['ranges'] if seed_index % 2 == 0 else list(reversed(protocol['ranges']))
        for distance in ranges:
            offset = (seed_index + protocol['ranges'].index(distance)) % len(protocol['modes'])
            modes = protocol['modes'][offset:] + protocol['modes'][:offset]
            trials.extend(dict(task=protocol['task'], planner=protocol['planner'], mode=mode,
                               seed=seed, range=distance) for mode in modes)
    return trials


def native_search_stats(log):
    """Parse the shipped OMPL log counters without calling them graph vertices."""
    current_range, rows = None, []
    pattern = re.compile(r'panda_arm/panda_arm\[RRTstarkConfigDefault\]: Created (\d+) new states\. '
                         r'Checked (\d+) rewire options\. (\d+) goal states in tree\. Final solution cost (\S+)')
    for line in log.splitlines():
        automatic = re.search(r'Planner range detected to be ([0-9.eE+-]+)', line)
        explicit = re.search(r"The value of parameter 'range' is now: '([^']+)'", line)
        if automatic or explicit:
            current_range = float((automatic or explicit).group(1))
        matched = pattern.search(line)
        if matched:
            if current_range is None or not math.isfinite(current_range) or current_range <= 0:
                raise ValueError('missing effective native planner range')
            cost = float(matched.group(4))
            if math.isnan(cost) or cost < 0:
                raise ValueError('invalid native search cost')
            rows.append(dict(call=len(rows) + 1, reported_new_states=int(matched.group(1)),
                             reported_rewire_options=int(matched.group(2)),
                             reported_goal_states=int(matched.group(3)), native_range=current_range,
                             final_solution_cost_token=matched.group(4),
                             finite_final_solution_cost=cost if math.isfinite(cost) else None))
    return rows


def measurements(result, log, mode, distance):
    reports = result.get('reports', [])
    callbacks = []
    if mode == 'upstream':
        if reports:
            raise ValueError('upstream OMPL has unexpected custom reports')
    else:
        errors = report_errors(reports, enabled=mode == 'objective', hard=False, require_profile=True)
        for report in reports:
            errors += cache_errors(report, 0) + single_copy_errors(report, False)
            if report.get('planner_id') != 'RRTstarkConfigDefault':
                errors.append('typed planner differs from the range study')
        if errors:
            raise ValueError(str(errors))
        callbacks = callback_rows(reports, mode=mode)
    stats = native_search_stats(log)
    task = result.get('task_result', {})
    times, statuses = task.get('planner_interface_wall_time_s'), task.get('planner_interface_call_success')
    if (not stats or not isinstance(times, list) or len(stats) != len(times) or
            not isinstance(statuses, list) or len(statuses) != len(stats) or
            any(type(t) not in (int, float) or not math.isfinite(t) or t < 0 for t in times) or
            any(type(s) is not bool for s in statuses) or
            (mode != 'upstream' and (len(callbacks) != len(stats) or statuses != [r['success'] for r in reports]))):
        raise ValueError('native statistics do not cover pipeline calls')
    if distance > 0 and any(not math.isclose(s['native_range'], distance, abs_tol=1e-12) for s in stats):
        raise ValueError('native range differs from requested range')
    if any(success and (s['finite_final_solution_cost'] is None or s['reported_goal_states'] == 0)
           for s, success in zip(stats, statuses)):
        raise ValueError('successful call has no finite native exact-goal cost')
    if result.get('passed') is True and (len(stats) != 3 or not all(statuses)):
        raise ValueError('positive task lacks three successful stages')
    return stats, callbacks


def summarize(rows, protocol):
    expected = {(t['seed'], t['range'], t['mode']) for t in matrix(protocol)}
    actual = {(r['seed'], r['range'], r['mode']) for r in rows}
    complete = len(rows) == len(expected) and actual == expected
    valid = complete and not any(r['evidence_errors'] or r['worker_timeout'] or r['native_fault'] for r in rows)
    groups = []
    for distance in protocol['ranges']:
        for mode in protocol['modes']:
            selected = [r for r in rows if (r['range'], r['mode']) == (distance, mode)]
            transfers = [r['native_search'][1] for r in selected if len(r['native_search']) > 1]
            calls = [c for r in selected for c in r['callbacks']]
            groups.append(dict(range=distance, mode=mode, attempts=len(selected),
                               task_plans_passed=sum(r['plan_passed'] for r in selected),
                               quality_plans_passed=sum(r['quality_clearance_passed'] for r in selected),
                               failed_reasons=[r['reason'] for r in selected if not r['plan_passed']],
                               transfer_calls_observed=len(transfers),
                               median_transfer_reported_new_states=statistics.median(s['reported_new_states'] for s in transfers) if transfers else None,
                               metric_invocations=sum(c['metric_evaluations'] for c in calls) if mode != 'upstream' else None,
                               objective_invocations=sum(c['objective_evaluations'] for c in calls) if mode != 'upstream' else None,
                               metric_elapsed_s=sum(c['metric_elapsed_s'] for c in calls) if mode != 'upstream' else None))
    original, tuned = (next(g for g in groups if (g['range'], g['mode']) == (d, 'objective'))
                       for d in protocol['ranges'])
    target = protocol['descriptive_target']
    met = (valid and tuned['task_plans_passed'] >= target['minimum_tuned_objective_task_plans'] and
           tuned['quality_plans_passed'] >= target['minimum_tuned_objective_quality_plans'] and
           tuned['task_plans_passed'] - original['task_plans_passed'] >= target['minimum_objective_success_gain'])
    return dict(schema_version=1, complete=complete, dataset_valid=valid, completed_trials=len(rows),
                evidence_faults=sum(bool(r['evidence_errors']) for r in rows), groups=groups,
                descriptive_range_target_met=met, physical_execution_verified=False,
                stable_acceptance_completed=False, general_performance_improvement_demonstrated=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists() or not output.is_relative_to(ROOT / 'artifacts/runs') or git('status', '--porcelain'):
        parser.error('commit source/protocol and use a new ignored output')
    protocol = json.loads(PROTOCOL.read_text())
    trials = matrix(protocol)
    if (len(trials) != 18 or protocol['seeds'] != [42, 71, 103] or protocol['ranges'] != [0.0, 0.4] or
            protocol['modes'] != ['upstream', 'control', 'objective']):
        parser.error('V1 requires the complete eighteen-cell matrix')
    sources = sorted(set(SOURCES) | {p.as_posix() for p in SOURCE_FILES} | {
        'scripts/run_conditioning_barrier_range.py', 'scripts/run_conditioning_single_copy.py',
        'scripts/run_conditioning_ablation.py', 'scripts/run_conditioning_profile.py', PROTOCOL.relative_to(ROOT).as_posix()})
    commit = git('rev-parse', 'HEAD')
    checksums = {name: digest(ROOT / name) for name in sources}
    for name, expected in checksums.items():
        blob = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
        if hashlib.sha256(blob).hexdigest() != expected:
            parser.error(f'source differs from Git: {name}')
    snapshot = dict(source_commit=commit, source_sha256=checksums, protocol=protocol,
                    protocol_sha256=digest(PROTOCOL), matrix=trials, development_subset=False,
                    build_profile=read_build_profile())
    output.mkdir(parents=True)
    (output / 'study_manifest.json').write_text(json.dumps(snapshot, indent=2, allow_nan=False) + '\n')
    rows, runtime, fingerprints = [], None, {}
    for index, trial in enumerate(trials, 1):
        before = read_build_profile()
        if before != snapshot['build_profile']:
            raise ValueError('build changed before trial')
        effective = {**protocol, 'planner_range': trial['range']}
        directory = output / f'trial_{index:03d}'
        print(f'[{index}/18] seed={trial["seed"]}, range={trial["range"]}, mode={trial["mode"]}', flush=True)
        code, timeout = run_trial(trial_command(trial, directory, effective),
                                  output / f'worker_{index:03d}.log', protocol['worker_timeout_s'])
        result, errors = load_capture(directory / 'result.json')
        manifest, manifest_errors = load_capture(directory / 'manifest.json')
        errors += manifest_errors + binding_errors(trial, manifest, result, snapshot, effective)
        after = read_build_profile()
        errors += build_profile_errors(after, snapshot['build_profile'], manifest)
        for setting in ('conditioning_single_copy:=false', 'conditioning_cache_capacity:=0'):
            if manifest.get('command', []).count(setting) != 1:
                errors.append('effective optimization settings differ')
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if runtime is not None and runtime != inputs:
            errors.append('installed/model/dependencies changed')
        runtime = inputs
        if trial['seed'] in fingerprints and fingerprints[trial['seed']] != fingerprint:
            errors.append('paired scene/start/goals changed')
        fingerprints[trial['seed']] = fingerprint
        native_fault = any('native lifecycle error' in e for e in result.get('errors', []))
        if code not in (0, 1) or timeout or not result:
            errors.append(f'worker fault: exit={code}, timeout={timeout}')
        stats, callbacks = [], []
        try:
            stats, callbacks = measurements(result, (directory / 'launch.log').read_text(), trial['mode'], trial['range'])
        except (KeyError, ValueError, TypeError, OSError) as error:
            errors.append(str(error))
        task = result.get('task_result', {})
        passed = result.get('passed') is True and not errors and not native_fault
        clearance = task.get('minimum_clearance_m')
        quality = passed and type(clearance) in (int, float) and math.isfinite(clearance) and clearance >= protocol['minimum_quality_clearance_m']
        rows.append(dict(trial=index, seed=trial['seed'], range=trial['range'], mode=trial['mode'],
                         task_id=trial['task']['id'], capture_directory=directory.name,
                         worker_exit=code, worker_timeout=timeout, native_fault=native_fault,
                         build_profile_before=before, build_profile_after=after,
                         plan_passed=passed, quality_clearance_passed=quality, evidence_errors=errors,
                         contract_errors=result.get('errors', []), reason=task.get('reason', 'missing task result'),
                         native_search=stats, callbacks=callbacks,
                         trajectory_metrics={key: task.get(key) if passed else None for key in METRICS}))
        measured = summarize(rows, protocol)
        for name, value in (('measurements.json', rows), ('summary.json', measured)):
            (output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
        print(f'[{index}/18] {"PASS" if passed else "FAIL"}: {rows[-1]["reason"].strip()}', flush=True)
    print(json.dumps(measured, allow_nan=False))
    return 0 if measured['dataset_valid'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
