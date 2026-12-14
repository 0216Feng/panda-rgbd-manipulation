"""Frozen fixed-cohort orchestration; no simulator or controller implementation."""
from copy import deepcopy
from hashlib import sha256
import csv
import io
import json
from math import isfinite, sqrt
import re
from statistics import fmean
from .regression_cohorts import SPEC, fixed_summary, matrix, protocol_manifest

POLICY = 'frozen_fixed_regression_runner_v1'
COMMON = [
    '--require-clean-shutdown', '--owned-execute-trajectory', '--observe-home-feedback',
    '--observe-physical-trace', '--observe-transfer-rotation',
    '--gripper-execution-policy', 'shared_hand_execution_v1',
    '--payload-contact-policy', 'shared_payload_contacts_v1',
    '--task-geometry-policy', 'shared_nominal_geometry_v1',
    '--start-scene-admission-policy', 'shared_start_scene_admission_v1',
    '--grasp-selection-policy', 'upright_cost_bias_v1',
    '--arm-timing-policy', 'shared_arm_timing_v1',
    '--computation-budget-policy', 'shared_task_computation_budget_v1',
    '--numeric-limits-policy', 'shared_planning_numeric_limits_v1',
    '--timeout-s', '240', '--command-clearance-policy', 'phase_world_clearance_v1',
]
NATIVE = [
    '--native-services', '--verify-execution-scene', '--grasp-candidate-policy', 'shared_palm_v1',
    '--gripper-command-policy', 'shared_hand_goals_v1',
    '--native-lift-probe-policy', 'native_measured_lift_probe_v1',
    '--native-recovery-policy', 'native_failed_lift_recovery_v1',
    '--native-payload-calibration-policy', 'native_measured_attachment_suffix_v1',
]
PYTHON = [
    '--payload-recovery-policy', 'shared_failed_lift_recovery_v1',
    '--arm-action-deadline-policy', 'owned_arm_action_deadlines_v1',
]


def plan(source_commit, snapshot, world_sha256):
    if not re.fullmatch(r'[0-9a-f]{40}', source_commit):
        raise ValueError('exact committed source required')
    if (snapshot['snapshot_id'] != SPEC['fixed_snapshot_id']
            or snapshot['body']['world_sha256'] != SPEC['fixed_world_sha256']
            or world_sha256 != SPEC['fixed_world_sha256']):
        raise ValueError('fixed input/world differs from frozen protocol')
    body = dict(policy=POLICY, protocol=protocol_manifest(), source_commit=source_commit,
                snapshot_id=snapshot['snapshot_id'], world_sha256=world_sha256,
                cases=matrix('fixed'), debugger_enabled=False, replacements_allowed=False,
                execution_qualification_required=True, stable_acceptance_completed=False)
    return dict(plan_id=sha256(json.dumps(body, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest(),
                body=body)


def command(case, output, snapshot_file, executable):
    if case not in matrix('fixed'):
        raise ValueError('undeclared fixed-cohort case')
    native = case['backend'] == 'native'
    script = 'scripts/run_mtc_gazebo_smoke.py' if native else 'scripts/run_shared_hand_python_smoke.py'
    return [str(executable), script, '--output-dir', str(output),
            '--controlled-target-snapshot-file', str(snapshot_file)] + COMMON + (NATIVE if native else PYTHON)


def initial_journal(frozen_plan):
    if frozen_plan != plan(frozen_plan['body']['source_commit'],
                          dict(snapshot_id=frozen_plan['body']['snapshot_id'],
                               body=dict(world_sha256=frozen_plan['body']['world_sha256'])),
                          frozen_plan['body']['world_sha256']):
        raise ValueError('plan changed after freezing')
    return [dict(case, status='UNRUN', verdict=None) for case in frozen_plan['body']['cases']]


def summary(journal):
    if [dict((k, row[k]) for k in matrix('fixed')[0]) for row in journal] != matrix('fixed'):
        raise ValueError('journal order or cases differ from frozen plan')
    if any(row['status'] not in ('UNRUN', 'RUNNING', 'RECORDED')
           or (row['status'] == 'RECORDED') != isinstance(row['verdict'], dict) for row in journal):
        raise ValueError('invalid journal state or verdict')
    rows = [dict(case_id=row['case_id'], **{key: row['verdict'][key]
            for key in ('passed', 'controller_failure', 'integrity_verified')})
            for row in journal if row['status'] == 'RECORDED']
    metrics = {}
    for backend in ('native', 'python'):
        metrics[backend] = {}
        for key in ('lift_delta_m', 'place_error_m', 'final_tilt_deg', 'elapsed_s'):
            values = []
            for row in journal:
                if row['backend'] != backend or row['status'] != 'RECORDED':continue
                value = (row['verdict'].get('elapsed_s') if key == 'elapsed_s'
                         else row['verdict'].get('metrics', {}).get(key))
                if type(value) in (int, float) and isfinite(value):values.append(value)
            metrics[backend][key] = dict(valid_n=len(values), mean=fmean(values) if values else None,
                                        minimum=min(values) if values else None, maximum=max(values) if values else None)
    return dict(policy=POLICY, planned=20, attempted=sum(row['status'] != 'UNRUN' for row in journal),
                recorded=len(rows), running=sum(row['status'] == 'RUNNING' for row in journal),
                unrun=sum(row['status'] == 'UNRUN' for row in journal), backends=fixed_summary(rows),
                task_terminals_verified=sum(row['verdict'].get('task_terminal_verified', False)
                    for row in journal if row['status'] == 'RECORDED'),
                metrics_all_finite_attempts=metrics, stable_acceptance_completed=False)


def execute(frozen_plan, journal, *, identity, frozen_identity, invoke, grade, persist):
    """Dependency injection tests dispatch/failure ordering without moving a robot."""
    if journal != initial_journal(frozen_plan):
        raise ValueError('existing attempts cannot be resumed or replaced')
    return execute_fixed_cases(frozen_plan['body']['cases'],journal,identity=identity,frozen_identity=frozen_identity,
                               invoke=invoke,grade=grade,persist=persist)


def execute_fixed_cases(cases, journal, *, identity, frozen_identity, invoke, grade, persist):
    """Shared loop only after a version-specific plan/input validator admits it."""
    expected=[dict(case,status='UNRUN',verdict=None) for case in cases]
    encode=lambda value:json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)
    if encode(cases)!=encode(matrix('fixed')) or encode(journal)!=encode(expected):
        raise ValueError('fixed schedule changed or existing attempts supplied')
    halt = None
    for index, row in enumerate(journal):
        try:
            if identity() != frozen_identity:
                raise ValueError('source/runtime identity changed before dispatch')
        except Exception as error:
            halt = 'identity inspection: ' + type(error).__name__ + ': ' + str(error)
            break
        row['status'] = 'RUNNING'
        persist(journal, None)
        try:
            return_code = invoke(cases[index])
            verdict = grade(cases[index], return_code)
        except Exception as error:
            verdict = dict(passed=False, controller_failure=False, integrity_verified=False,
                           task_terminal_verified=False, errors=['attempt exception: ' + type(error).__name__ + ': ' + str(error)])
        try:
            unchanged = identity() == frozen_identity
        except Exception:
            unchanged = False
        verdict = deepcopy(verdict)
        if not isinstance(verdict, dict) or any(type(verdict.get(key)) is not bool for key in ('passed', 'controller_failure', 'integrity_verified')):
            verdict = dict(passed=False, controller_failure=False, integrity_verified=False,
                           task_terminal_verified=False, errors=['invalid attempt verdict types'])
        if not unchanged:
            verdict.update(passed=False, integrity_verified=False)
            verdict.setdefault('errors', []).append('source/runtime identity changed after dispatch')
        if verdict['controller_failure'] or not verdict['integrity_verified']:verdict['passed'] = False
        row.update(status='RECORDED', verdict=verdict)
        if not verdict['integrity_verified']:
            halt = 'attempt integrity unconfirmed: ' + row['case_id']
        persist(journal, halt)
        if halt:
            break
    persist(journal, halt)
    return summary(journal), halt


def reports(journal):
    report = summary(journal)
    output = io.StringIO()
    fields = ['case_id', 'backend', 'repetition', 'status', 'passed', 'controller_failure',
              'integrity_verified', 'task_state', 'physics_state', 'elapsed_s',
              'lift_delta_m', 'place_error_m', 'final_tilt_deg', 'errors']
    writer = csv.DictWriter(output, fieldnames=fields, lineterminator='\n')
    writer.writeheader()
    for row in journal:
        verdict = row['verdict'] or {}
        values = dict((key, row[key]) for key in ('case_id', 'backend', 'repetition', 'status'))
        values.update({key: verdict.get(key) for key in fields[4:10]})
        values.update({key: verdict.get('metrics', {}).get(key) for key in fields[10:13]})
        values['errors'] = json.dumps(verdict.get('errors', []), allow_nan=False)
        writer.writerow(values)
    lines = ['# Frozen Fixed Regression', '',
             'No replacements. Completed means a recorded attempt, not a successful task.',
             'Unrun cases stay in the planned denominator; this is not full stable acceptance.', '',
             '| Backend | Planned | Recorded | Unrun | Successes | Gate | Wilson 95% (Recorded) |',
             '| --- | ---: | ---: | ---: | ---: | --- | --- |']
    for backend, row in report['backends'].items():
        interval = row['wilson_95_completed']
        ci = 'N/A' if interval is None else f"{interval[0]:.4f}..{interval[1]:.4f}"
        lines.append(f"| {backend} | 10 | {row['completed']} | {row['unrun']} | {row['successes']} | {row['gate']} | {ci} |")
    lines += ['', 'Metrics in summary.json include every finite attempt, including failures, with valid n.',
              'Policy/geometry differences still prohibit ranking frameworks from this cohort.']
    return output.getvalue(), '\n'.join(lines) + '\n'


def physical_errors(physical, elapsed):
    errors = []
    limits = [('lift_delta_m', SPEC['minimum_lift_m'], float('inf')),
              ('place_error_m', 0., SPEC['maximum_place_error_m']),
              ('final_tilt_deg', 0., SPEC['maximum_final_tilt_deg'])]
    for key, lower, upper in limits:
        value = physical.get(key)
        if type(value) not in (int, float) or not isfinite(value) or not lower <= value <= upper:
            errors.append('physical measurement failed: ' + key)
    if type(elapsed) not in (int, float) or not isfinite(elapsed) or not 0 < elapsed <= SPEC['outer_trial_timeout_s']:
        errors.append('actual outer trial deadline failed')
    if physical.get('final_state') != 'SUCCESS' or physical.get('pipeline_state') != 'SUCCESS':
        errors.append('independent physical terminal failed')
    return errors


def physical_arithmetic_errors(physical, native, expected_final_world=(.45, -.08, .76)):
    try:
        initial = physical['initial_pose'] if native else [physical['initial_' + axis] for axis in 'xyz']
        final = physical['final_pose'] if native else [physical['final_' + axis] for axis in 'xyz']
        if (len(initial) != 3 or len(final) != 3
                or any(type(value) not in (int, float) or not isfinite(value) for value in initial + final)):
            raise ValueError('raw physical positions malformed')
        if any(type(physical[key]) not in (int, float) or not isfinite(physical[key])
               for key in ('max_z', 'lift_delta_m', 'place_error_m')):
            raise ValueError('raw maximum height or terminal metrics unavailable/nonfinite')
        lift = physical['max_z'] - initial[2]
        if (len(expected_final_world)!=3 or any(type(v) not in (int,float) or not isfinite(v) for v in expected_final_world)):
            raise ValueError('expected physical endpoint malformed')
        place = sqrt(sum((actual - expected) ** 2 for actual, expected in zip(final, expected_final_world)))
        if abs(lift - physical['lift_delta_m']) > 1e-8 or abs(place - physical['place_error_m']) > 1e-8:
            raise ValueError('fixed-world physical arithmetic differs')
        return []
    except (KeyError, ValueError, TypeError, OverflowError) as error:
        return ['physical replay: ' + str(error)]


def _log_strings(value):
    if isinstance(value,str):
        yield value
    elif isinstance(value,dict):
        for key,item in value.items():
            yield from _log_strings(key)
            yield from _log_strings(item)
    elif isinstance(value,list):
        for item in value:yield from _log_strings(item)


def _controller_log_failure(log_text):
    pattern=re.compile(r'Aborted due to|State tolerances failed|Controller .*failed|Failed to execute trajectory',re.I)
    for line in log_text.splitlines():
        start=line.find('{')
        if start<0:
            if pattern.search(line):return True
            continue
        try:
            value=json.loads(line[start:])
        except (ValueError,RecursionError):
            if pattern.search(line):return True
        else:
            if pattern.search(line[:start]) or any(pattern.search(text) for text in _log_strings(value)):return True
    return False


def controller_failure(task, log_text):
    if not isinstance(task, dict):return True
    events = task.get('arm_action_deadline_events', [])
    if not isinstance(events, list) or any(not isinstance(event, dict) for event in events):return True
    native_events = task.get('execution_events', [])
    if not isinstance(native_events, list) or any(not isinstance(event, dict) for event in native_events):return True
    for event in native_events:
        if event.get('event') in ('arm_controller_result', 'hand_controller_result'):
            expected_code = 1 if event['event'] == 'arm_controller_result' else 0
            if event.get('action_status') != 4 or event.get('error_code') != expected_code:return True
    text = json.dumps(task, allow_nan=False)
    return bool(re.search(r'execution_status=6|moveit_error_code=-4|follow_joint_trajectory_error=-[1-5]|gripper_status=6', text)
                or _controller_log_failure(log_text)
                or task.get('controller_stop_unconfirmed') is True
                or any(event.get('outcome') != 'SUCCESS' for event in events))
