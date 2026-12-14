#!/usr/bin/env python3
"""Run a source-frozen, paired joint-space OMPL study, retaining every outcome."""

from __future__ import annotations

import argparse
import csv
from collections import Counter
from contextlib import contextmanager
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time
from uuid import uuid4

from panda_manipulation.conditioning_fixtures import joint_fixture, fixture_result_errors
from panda_manipulation.experiment_process import (
    PauseSignals, owned_processes, ownership_scope, run_collector, visibility_proof,
)
from panda_manipulation.resumable_experiment import atomic, inventory, read
from run_conditioned_ompl_smoke import SOURCES, stop_recorded_launch
from run_mtc_plan_smoke import RUNTIME_PACKAGES, SOURCE_FILES, runtime_package_versions


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROTOCOL = ROOT / 'docs/protocols/conditioning_ablation_v1.json'
GIT = ['git', '-c', f'safe.directory={ROOT}', '-c', 'core.autocrlf=false', '-c', 'core.safecrlf=false']
RESUME_POLICY = 'conditioning_ablation_resume_v1'
RESUME_SOURCES = {'src/panda_manipulation/panda_manipulation/experiment_process.py',
                  'src/panda_manipulation/panda_manipulation/resumable_experiment.py'}
METRICS = (
    'conditioning_min_sigma_m_per_rad', 'conditioning_max_condition',
    'conditioning_min_joint_margin', 'conditioning_joint_path_length_l2_rad',
    'conditioning_integrated_cost', 'conditioning_max_joint_step_rad',
    'integrated_squared_acceleration_rad2_s3', 'planned_execution_duration_s',
    'minimum_clearance_m',
)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git(*args):
    # A mounted workspace can take longer to refresh than individual Git objects.
    timeout = 120 if args[:1] == ('status',) else 20
    return subprocess.check_output([*GIT, *args], cwd=ROOT, text=True, timeout=timeout).strip()


def validate_protocol(protocol):
    """V1 has a fixed matrix and budgets; protocol changes require a new revision."""
    expected = json.loads(DEFAULT_PROTOCOL.read_text())
    if protocol != expected:
        raise ValueError('protocol differs from the source-bound v1 definition; create a dated revision')
    for task in protocol['tasks']:
        joint_fixture(task['joint_fixture'])
    for key in ('planning_budget_s', 'trial_timeout_s', 'worker_timeout_s',
                'minimum_quality_clearance_m'):
        if type(protocol[key]) not in (int, float) or not math.isfinite(protocol[key]) or protocol[key] <= 0:
            raise ValueError(f'{key} must be finite and positive')


def trial_matrix(protocol):
    """Rotate mode order in each matched block to balance cold/warm ordering."""
    rows = []
    for task_index, task in enumerate(protocol['tasks']):
        for seed_index, seed in enumerate(protocol['seeds']):
            for planner_index, planner in enumerate(protocol['planners']):
                modes = protocol['modes']
                offset = (task_index + seed_index + planner_index) % len(modes)
                for mode in modes[offset:] + modes[:offset]:
                    rows.append(dict(task=task, seed=seed, planner=planner, mode=mode))
    return rows


def trial_command(trial, directory, protocol):
    return [sys.executable, str(ROOT / 'scripts/run_conditioned_ompl_smoke.py'),
            '--output', str(directory), '--mode', trial['mode'],
            '--planner-id', trial['planner'], '--seed', str(trial['seed']),
            '--task-profile', protocol['task_profile'],
            '--joint-fixture', trial['task']['joint_fixture'],
            '--scene-profile', trial['task']['scene_profile'],
            '--planning-budget-s', str(protocol['planning_budget_s']),
            '--timeout-s', str(protocol['trial_timeout_s']),
            '--planner-objective', protocol['planner_objective'],
            '--planner-range', str(protocol['planner_range']),
            '--planner-goal-bias', str(protocol['planner_goal_bias']),
            '--planner-log-level', protocol['planner_log_level']]


def binding_errors(trial, manifest, result, snapshot, protocol, *, expected_sources=None):
    errors = []
    if manifest.get('source_commit') != snapshot['source_commit'] or manifest.get('dirty_source') is not False:
        errors.append('source commit/cleanliness changed')
    for name, checksum in manifest.get('source_sha256', {}).items():
        if snapshot['source_sha256'].get(name) != checksum:
            errors.append(f'source binding changed: {name}')
    if expected_sources is None:
        expected_sources = set(SOURCES) | {p.as_posix() for p in SOURCE_FILES}
    if set(manifest.get('source_sha256', {})) != expected_sources:
        errors.append('source binding inventory is incomplete or unexpected')
    fixture = joint_fixture(trial['task']['joint_fixture'])
    if manifest.get('joint_positions') != fixture or manifest.get('joint_fixture') != trial['task']['joint_fixture']:
        errors.append('manifest joint fixture mismatch')
    if (manifest.get('mode'), manifest.get('seed')) != (trial['mode'], trial['seed']):
        errors.append('manifest mode/seed mismatch')
    expected_settings = {
        'planner_id': trial['planner'], 'ompl_seed': str(trial['seed']),
        'joint_fixture': trial['task']['joint_fixture'], 'task_profile': 'multistage',
        'scene_profile': trial['task']['scene_profile'],
        'planner_objective': 'path_length', 'planner_range': str(protocol['planner_range']),
        'planner_goal_bias': '-1.0', 'planner_log_level': 'info',
        'planner_timeout_s': str(protocol['planning_budget_s']),
        'task_timeout_s': str(protocol['planning_budget_s'] * 3 + 5),
        'conditioned_ompl': str(trial['mode'] != 'upstream').lower(),
        'conditioning_objective': str(trial['mode'] == 'objective').lower(),
        'conditioning_hard_constraints': 'false', 'conditioning_min_joint_margin': '0.02',
    }
    command = manifest.get('command', [])
    if any(command.count(f'{name}:={value}') != 1 for name, value in expected_settings.items()):
        errors.append('effective command settings do not match the protocol')
    task = result.get('task_result', {})
    errors.extend(fixture_result_errors(task, fixture))
    model = result.get('model_inputs') or {}
    if not model.get('collision_urdf_sha256') or not model.get('collision_mesh_files'):
        errors.append('collision model evidence missing')
    installed = manifest.get('installed_sha256')
    dependencies = manifest.get('runtime_package_versions')
    expected_installed = {'mtc_plan_smoke', 'conditioned_ompl_planner', 'report_python_interface'}
    if (not isinstance(installed, dict) or set(installed) != expected_installed or
            not dependencies or any(not v for v in dependencies.values())):
        errors.append('installed/dependency evidence missing')
    if 'runtime' in snapshot and snapshot['runtime'] != {'installed': installed, 'dependencies': dependencies}:
        errors.append('capture differs from pre-dispatch installed/runtime binding')
    return errors


def paired_fingerprint(manifest, result):
    task = result.get('task_result', {})
    model = result.get('model_inputs') or {}
    return {
        'installed': manifest.get('installed_sha256'),
        'dependencies': manifest.get('runtime_package_versions'),
        'urdf': model.get('collision_urdf_sha256'), 'meshes': model.get('collision_mesh_files'),
        'start': task.get('start_positions'), 'goal': task.get('goal_positions'),
        'transfer': task.get('transfer_positions'), 'barrier': task.get('barrier_position'),
        'barrier_endpoint_clearance': task.get('barrier_endpoint_clearance_m'),
        'direct_collisions': task.get('direct_transition_collisions'),
        'waypoints': task.get('waypoint_end_effector_positions'), 'stages': task.get('stage_names'),
    }


def wilson95(successes, attempts):
    """Conditional binomial score interval; not a reliability guarantee."""
    if type(successes) is not int or type(attempts) is not int or not 0 <= successes <= attempts:
        raise ValueError('success/attempt counts must be ordered nonnegative integers')
    if not attempts:
        return None
    z = statistics.NormalDist().inv_cdf(0.975)
    proportion = successes / attempts
    scale = 1 + z * z / attempts
    center = (proportion + z * z / (2 * attempts)) / scale
    radius = z * math.sqrt(proportion * (1 - proportion) / attempts + z * z / (4 * attempts * attempts)) / scale
    return [max(0.0, center - radius), min(1.0, center + radius)]


def summarize(rows, protocol, *, complete):
    expected_keys = {(t['task']['id'], t['seed'], t['planner'], t['mode']) for t in trial_matrix(protocol)}
    actual_keys = {(r['task_id'], r['seed'], r['planner'], r['mode']) for r in rows}
    complete = bool(complete and len(rows) == len(expected_keys) and actual_keys == expected_keys)
    valid = complete and not any(r['evidence_errors'] or r['worker_timeout'] or r['native_fault'] for r in rows)
    groups = []
    for planner in protocol['planners']:
        for mode in protocol['modes']:
            for task in protocol['tasks']:
                selected = [r for r in rows if (r['planner'], r['mode'], r['task_id']) ==
                            (planner, mode, task['id'])]
                good = [r for r in selected if r['plan_passed']]
                groups.append(dict(planner=planner, mode=mode, task_id=task['id'],
                                   attempts=len(selected), successes=len(good),
                                   success_rate=len(good) / len(selected) if selected else None,
                                   success_rate_wilson95=wilson95(len(good), len(selected)),
                                   clearance_quality_applicable=task['scene_profile'] == 'barrier',
                                   clearance_quality_successes=sum(r['quality_clearance_passed'] is True for r in good),
                                   mean_pipeline_call_time_all_attempts_s=statistics.mean(
                                       r['planner_interface_total_s'] for r in selected
                                       if r.get('planner_interface_total_s') is not None)
                                       if any(r.get('planner_interface_total_s') is not None for r in selected) else None,
                                   failure_reasons=dict(Counter(r.get('reason', 'missing reason')
                                                               for r in selected if not r['plan_passed'])),
                                   metric_means_success_only={
                                       key: statistics.mean(r[key] for r in good if r[key] is not None)
                                       if any(r[key] is not None for r in good) else None for key in METRICS},
                                   metric_sample_stddev_success_only={
                                       key: statistics.stdev(r[key] for r in good if r[key] is not None)
                                       if sum(r[key] is not None for r in good) >= 2 else None for key in METRICS},
                                   metric_counts_success_only={key: sum(r[key] is not None for r in good)
                                                               for key in METRICS}))
    pairs = []
    comparisons = []
    for reference in ('upstream', 'control'):
        for row in rows:
            if row['mode'] != 'objective':
                continue
            other = next((r for r in rows if (r['task_id'], r['seed'], r['planner'], r['mode']) ==
                          (row['task_id'], row['seed'], row['planner'], reference)), None)
            if row['plan_passed'] and other and other['plan_passed']:
                base = other['conditioning_integrated_cost']
                if base is not None and base > 0:
                    pairs.append(dict(reference=reference, task_id=row['task_id'], seed=row['seed'],
                                      planner=row['planner'], relative_cost_reduction=
                                      (base - row['conditioning_integrated_cost']) / base))
        selected = [p for p in pairs if p['reference'] == reference]
        obj = [r for r in rows if r['mode'] == 'objective']
        ref = [r for r in rows if r['mode'] == reference]
        loss = (sum(r['plan_passed'] for r in ref) / len(ref) -
                sum(r['plan_passed'] for r in obj) / len(obj)) if ref and obj else None
        median = statistics.median(p['relative_cost_reduction'] for p in selected) if selected else None
        targets = protocol['descriptive_targets']
        enough = (len(selected) >= targets['minimum_successful_pairs_per_reference'] and
                  len({p['task_id'] for p in selected}) >= targets['minimum_paired_task_families'] and
                  len({p['planner'] for p in selected}) >= targets['minimum_paired_planners'])
        comparisons.append(dict(reference=reference, successful_pairs=len(selected),
                                median_relative_cost_reduction=median, success_rate_loss=loss,
                                descriptive_target_met=bool(valid and enough and median is not None and
                                    median >= targets['minimum_median_diagnostic_cost_reduction'] and
                                    loss <= targets['maximum_success_rate_loss'])))
    return dict(schema_version=1, protocol_id=protocol['protocol_id'], complete=complete,
                dataset_valid=valid,
                expected_trials=len(trial_matrix(protocol)), completed_trials=len(rows),
                audited_plan_successes=sum(r['plan_passed'] for r in rows),
                evidence_faults=sum(bool(r['evidence_errors']) for r in rows),
                worker_timeouts=sum(r['worker_timeout'] for r in rows),
                native_faults=sum(r['native_fault'] for r in rows),
                physical_execution_verified=False, stable_acceptance_completed=False,
                general_performance_improvement_demonstrated=False,
                groups=groups, matched_success_pairs=pairs, comparisons=comparisons)


def write_reports(output, rows, protocol, *, complete):
    summary = summarize(rows, protocol, complete=complete)
    atomic(output / 'summary.json', summary, replace=True)
    if rows:
        with (output / 'measurements.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            for row in rows:
                writer.writerow({key: json.dumps(v, ensure_ascii=True) if isinstance(v, list) else v
                                 for key, v in row.items()})
    return summary


def stop_worker(worker, directory):
    if worker.poll() is None:
        worker.send_signal(signal.SIGINT)
        try:
            worker.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(worker.pid, signal.SIGKILL)
            worker.wait(timeout=5)
    stop_recorded_launch(directory)


def run_trial(command, output, worker_timeout):
    directory = Path(command[command.index('--output') + 1])
    with output.open('w') as stream:
        worker = subprocess.Popen(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        try:
            worker.wait(timeout=worker_timeout)
            return worker.returncode, False
        except subprocess.TimeoutExpired:
            stop_worker(worker, directory)
            return worker.returncode, True
        finally:
            if worker.poll() is None:
                stop_worker(worker, directory)


def load_capture(path):
    try:
        data = json.loads(path.read_text())
        if not isinstance(data, dict):
            raise ValueError('capture is not a JSON object')
        return data, []
    except (OSError, ValueError) as error:
        return {}, [f'{path.name}: {error}']


def pipeline_time(task):
    values = task.get('planner_interface_wall_time_s')
    if not isinstance(values, list) or not values or any(
        type(v) not in (float, int) or not math.isfinite(v) or v < 0 for v in values
    ):
        return None
    return sum(values)


def installed_runtime():
    from ament_index_python.packages import get_package_prefix
    from panda_manipulation_cpp.msg import ConditionedPlanReport

    prefix = Path(get_package_prefix('panda_manipulation_cpp'))
    if prefix.resolve() != (ROOT / 'install/panda_manipulation_cpp').resolve():
        raise ValueError('sourced C++ package does not belong to this workspace')
    paths = {
        'mtc_plan_smoke': prefix / 'lib/panda_manipulation_cpp/mtc_plan_smoke',
        'conditioned_ompl_planner': prefix / 'lib/libconditioned_ompl_planner.so',
        'report_python_interface': Path(inspect.getfile(ConditionedPlanReport)),
    }
    return dict(installed={key: digest(path) for key, path in paths.items()},
                dependencies=runtime_package_versions((*RUNTIME_PACKAGES, 'moveit_planners_ompl', 'ompl')))


@contextmanager
def study_lease(output):
    import fcntl

    with (output / 'writer.lock').open('a+') as stream:
        fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            yield
        finally:
            fcntl.flock(stream.fileno(), fcntl.LOCK_UN)


def slot_paths(output, index):
    return (output / f'trial_{index:03d}', output / f'worker_{index:03d}.log',
            output / 'slots' / f'{index:03d}.started.json', output / 'slots' / f'{index:03d}.terminal.json')


def slot_artifacts(directory, log):
    if log.is_symlink():
        raise ValueError('study worker log is a symlink')
    return dict(capture=inventory(directory) if directory.exists() else None,
                worker_log_sha256=digest(log) if log.exists() else None)


def slot_start(snapshot, index):
    return dict(index=index, worker_tag=snapshot['run_id'],
                trial=snapshot['matrix'][index - 1])


def verify_terminal(value, start, artifacts):
    if (value['start'] != start or value['artifacts'] != artifacts or type(value['worker_exit']) is not int
            or type(value['worker_timeout']) is not bool or type(value['interrupted']) is not bool
            or type(value['forced_cleanup']) is not bool):
        raise ValueError('study terminal receipt or captured files differ')
    elapsed = value['trial_wall_time_s']
    if value['interrupted']:
        if elapsed is not None or value['worker_exit'] != -1 or value['worker_timeout'] or value['forced_cleanup']:
            raise ValueError('interrupted study receipt fabricates a worker result')
    elif type(elapsed) not in (int, float) or not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError('study terminal receipt lacks finite wall timing')


def existing_slots(output, snapshot):
    """Revalidate the entire existing prefix before recording or dispatching anything new."""
    slots = []
    pending = None
    for index in range(1, snapshot['selected_trials'] + 1):
        directory, log, start_path, terminal_path = slot_paths(output, index)
        expected = slot_start(snapshot, index)
        if not start_path.exists():
            if terminal_path.exists() or directory.exists() or log.exists():
                raise ValueError(f'study slot {index} has evidence without a start record')
            if pending is None:
                pending = index
            continue
        if pending is not None or read(start_path) != expected:
            raise ValueError(f'study slot {index} is out of order or has a different start record')
        if terminal_path.exists():
            value = read(terminal_path)
            verify_terminal(value, expected, slot_artifacts(directory, log))
            slots.append(value)
        else:
            pending = index
    return slots, pending


def run_owned_trial(command, directory, log, tag, timeout):
    began = time.monotonic()
    timed_out = False

    def cancellation():
        nonlocal timed_out
        if time.monotonic() - began >= timeout:
            timed_out = True
            return dict(mode='cancel', reason='study worker deadline reached')
        return None

    result = run_collector(command, ROOT, directory, log, tag, cancellation, cancel_grace_s=20.)
    return dict(worker_exit=result['return_code'], worker_timeout=timed_out,
                forced_cleanup=result['cleanup']['forced'], interrupted=False,
                trial_wall_time_s=time.monotonic() - began)


def study_rows(output, snapshot, receipts):
    """Rebuild reporting rows from immutable receipts and original capture files."""
    protocol = snapshot['protocol']
    rows, fingerprints, global_inputs = [], {}, None
    for index, receipt in enumerate(receipts, 1):
        trial = snapshot['matrix'][index - 1]
        directory, _, _, _ = slot_paths(output, index)
        code, timed_out = receipt['worker_exit'], receipt['worker_timeout']
        result, result_load_errors = load_capture(directory / 'result.json')
        manifest, manifest_load_errors = load_capture(directory / 'manifest.json')
        errors = result_load_errors + manifest_load_errors + binding_errors(trial, manifest, result, snapshot, protocol)
        fingerprint = paired_fingerprint(manifest, result)
        runtime_inputs = {name: fingerprint[name] for name in ('installed', 'dependencies', 'urdf', 'meshes')}
        if global_inputs is None and not errors:
            global_inputs = runtime_inputs
        elif global_inputs is not None and global_inputs != runtime_inputs:
            errors.append('installed/dependency/collision model changed across the study')
        key = (trial['task']['id'], trial['seed'], trial['planner'])
        if key in fingerprints and fingerprints[key] != fingerprint:
            errors.append('paired installed/model/scene/task inputs changed')
        fingerprints.setdefault(key, fingerprint)
        task = result.get('task_result', {})
        native_fault = any('native lifecycle error' in e for e in result.get('errors', []))
        if code not in (0, 1) or timed_out or not result:
            errors.append(f'worker fault: exit={code}, timeout={timed_out}, result_present={bool(result)}')
        if receipt['interrupted']:
            errors.append('started slot has no terminal worker receipt; retained without rerun')
        if receipt['forced_cleanup']:
            errors.append('study worker required forced descendant cleanup')
        good = result.get('passed') is True and not errors and not native_fault
        clearance = task.get('minimum_clearance_m')
        quality = (good and type(clearance) in (float, int) and math.isfinite(clearance) and
                   clearance >= protocol['minimum_quality_clearance_m']) if trial['task']['scene_profile'] == 'barrier' else None
        rows.append(dict(trial=index, capture_directory=directory.name, worker_log=f'worker_{index:03d}.log',
                         task_id=trial['task']['id'], seed=trial['seed'], planner=trial['planner'], mode=trial['mode'],
                         plan_passed=good, quality_clearance_passed=quality, task_state=task.get('final_state'),
                         native_fault=native_fault, worker_timeout=timed_out, worker_exit=code,
                         trial_wall_time_s=receipt['trial_wall_time_s'], planner_interface_total_s=pipeline_time(task),
                         evidence_errors=errors, contract_errors=result.get('errors', []),
                         reason=task.get('reason', 'missing task result'),
                         **{name: task.get(name) if good else None for name in METRICS}))
    return rows


def execute_study(output, snapshot, batch_size):
    visibility = visibility_proof(snapshot['visibility'])
    with study_lease(output), ownership_scope(visibility), PauseSignals() as signals:
        if owned_processes(snapshot['run_id']):
            raise ValueError('study still owns live processes; refusing resume')
        receipts, pending = existing_slots(output, snapshot)
        if pending is not None:
            directory, log, start_path, terminal_path = slot_paths(output, pending)
            start = slot_start(snapshot, pending)
            if start_path.exists():
                receipt = dict(start=start, worker_exit=-1, worker_timeout=False, interrupted=True,
                               forced_cleanup=False, trial_wall_time_s=None, artifacts=slot_artifacts(directory, log))
                atomic(terminal_path, receipt)
                receipts.append(receipt)
        rows = study_rows(output, snapshot, receipts)
        total = snapshot['selected_trials']
        upper = min(total, len(receipts) + batch_size) if batch_size is not None else total
        for index in range(len(receipts) + 1, upper + 1):
            if signals.mode:
                break
            trial = snapshot['matrix'][index - 1]
            directory, log, start_path, terminal_path = slot_paths(output, index)
            start = slot_start(snapshot, index)
            print(f'[{index}/{total}] {trial["task"]["id"]}, seed={trial["seed"]}, '
                  f'{trial["planner"]}, {trial["mode"]}', flush=True)
            atomic(start_path, start)
            outcome = run_owned_trial(trial_command(trial, directory, snapshot['protocol']), directory, log,
                                      start['worker_tag'], snapshot['protocol']['worker_timeout_s'])
            receipt = dict(start=start, artifacts=slot_artifacts(directory, log), **outcome)
            verify_terminal(receipt, start, receipt['artifacts'])
            atomic(terminal_path, receipt)
            receipts.append(receipt)
            rows = study_rows(output, snapshot, receipts)
            write_reports(output, rows, snapshot['protocol'], complete=False)
            print(f'[{index}/{total}] {"PASS" if rows[-1]["plan_passed"] else "FAIL"}: {rows[-1]["reason"].strip()}', flush=True)
        summary = write_reports(output, rows, snapshot['protocol'],
                                complete=len(receipts) == total and not snapshot['development_subset'])
        atomic(output / 'progress.json', dict(recorded=len(receipts), planned=total, unrun=total - len(receipts),
               status='TERMINAL' if len(receipts) == total else 'BOUNDARY',
               interrupted=sum(row['interrupted'] for row in receipts),
               stable_acceptance_completed=False), replace=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--protocol', type=Path, default=DEFAULT_PROTOCOL)
    parser.add_argument('--limit', type=int, help='Development subset only; never a complete formal matrix')
    parser.add_argument('--resume', action='store_true', help='Continue the same immutable study')
    parser.add_argument('--batch-size', type=int, help='Run at most this many new slots in this invocation')
    args = parser.parse_args()
    if sys.platform != 'linux':
        parser.error('Run inside Ubuntu/WSL with the ROS workspace sourced')
    protocol = json.loads(args.protocol.read_text())
    validate_protocol(protocol)
    matrix = trial_matrix(protocol)
    if args.limit is not None and (args.resume or not 0 < args.limit < len(matrix)):
        parser.error('limit must be a positive strict subset, only when creating a study')
    if args.batch_size is not None and args.batch_size < 1:
        parser.error('batch-size must be positive')
    if git('status', '--porcelain'):
        parser.error('freeze and commit source/protocol before starting or resuming this study')
    relative_protocol = args.protocol.resolve().relative_to(ROOT).as_posix()
    sources = sorted(set(SOURCES) | {p.as_posix() for p in SOURCE_FILES} | RESUME_SOURCES |
                     {relative_protocol, 'scripts/run_conditioning_ablation.py'})
    checksums = {name: digest(ROOT / name) for name in sources}
    commit = git('rev-parse', 'HEAD')
    for name, expected in checksums.items():
        blob = subprocess.check_output([*GIT, 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
        if hashlib.sha256(blob).hexdigest() != expected:
            parser.error(f'file does not match committed source: {name}')
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / 'artifacts/runs') or output == ROOT / 'artifacts/runs':
        parser.error('study output must stay inside artifacts/runs')
    snapshot_path = output / 'study_manifest.json'
    try:
        old = read(snapshot_path) if args.resume else None
        if old is not None and old.get('resume_policy') != RESUME_POLICY:
            raise ValueError('legacy study cannot be resumed; leave its results unchanged')
        selected = old['selected_trials'] if old is not None else (args.limit or len(matrix))
        run_id = old['run_id'] if old is not None else uuid4().hex
        if (type(selected) is not int or not 1 <= selected <= len(matrix)
                or not isinstance(run_id, str) or len(run_id) != 32
                or any(c not in '0123456789abcdef' for c in run_id)):
            raise ValueError('study plan has invalid slot count or run identity')
        snapshot = dict(source_commit=commit, source_sha256=checksums,
                        protocol_sha256=digest(args.protocol), protocol=protocol,
                        development_subset=selected != len(matrix), matrix=matrix, selected_trials=selected,
                        resume_policy=RESUME_POLICY, runtime=installed_runtime(), run_id=run_id,
                        output_directory=output.relative_to(ROOT).as_posix(),
                        visibility=old['visibility'] if old is not None else visibility_proof())
        if old is not None:
            if old != snapshot:
                raise ValueError('study source, runtime, protocol or destination differs from its frozen plan')
        else:
            output.mkdir(parents=True, exist_ok=False)
            atomic(snapshot_path, snapshot)
        summary = execute_study(output, snapshot, args.batch_size)
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as error:
        parser.error(str(error))
    print(json.dumps({k: v for k, v in summary.items() if k not in ('groups', 'matched_success_pairs')}, allow_nan=False))
    return 0 if not summary['evidence_faults'] and not summary['native_faults'] and not summary['worker_timeouts'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
