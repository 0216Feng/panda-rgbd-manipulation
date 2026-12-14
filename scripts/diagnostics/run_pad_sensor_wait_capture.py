#!/usr/bin/env python3
"""Measure one guarded Python task or a registered two-slot timing intervention."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import sys
from typing import NamedTuple
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'src/panda_manipulation')]

from diagnostics.gazebo_sensor_wait_report import compare, compare_shadow_pair, read_waits
from diagnostics.audit_contact_publication_gap import replay as replay_gap
from diagnostics.gazebo_step_witness.report import align, load as read_steps
from diagnostics.run_negative_contact_clock_witness import capture_task, file_hash
from diagnostics.run_pad_contact_clock_witness import (
    CPU_CASES, reference_refusal, replay_case, replay_witness_source, sealed_supervision, source_argv, task_argv,
)
from diagnostics.run_render_adapter_probe import RENDER_VARS
from diagnostics.run_release_waveform_study import collect_once, replay
from diagnostics.smoke_gazebo_sensor_wait import WITNESS, deferral_stats
from run_pad_qualification import registry, runner, runtime_identity
from panda_manipulation import bounded_obstacle_qualification as bounded, regression_scene, sensor_runtime
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import TAG, PauseSignals, ownership_scope, visibility_proof
from panda_manipulation.resumable_experiment import atomic, digest, read
from panda_manipulation.rgbd_bridge_partition import ORDERED_RGBD_EXIT, exit_runtime
from panda_manipulation.start_scene_admission import paired_admission_errors

POLICY = 'central_pad_full_load_sensor_wait_v1'
PAIR_POLICY = 'central_pad_shadow_pair_v1'
SLOT_POLICY = 'central_pad_shadow_slot_v1'
PACING_PAIR_POLICY = 'positive_y_pad_pacing_pair_v1'
PACING_SLOT_POLICY = 'positive_y_pad_pacing_slot_v1'
DEFERRAL_PAIR_POLICY = 'negative_y_pad_render_deferral_pair_v1'
CENTRAL_DEFERRAL_PAIR_POLICY = 'central_pad_render_deferral_pair_v1'
DEFERRAL_PAIR_POLICIES = (DEFERRAL_PAIR_POLICY, CENTRAL_DEFERRAL_PAIR_POLICY)
DEFERRAL_SLOT_POLICY = 'negative_y_pad_render_deferral_slot_v1'
HOME_CHECK_POLICY = 'negative_y_pad_deferred_home_check_v1'
SHADOW_CASES = sensor_runtime.SHADOW_CASES
SHADOW_METRIC = dict(start_sim_ns=10_000_000_000, minimum_matched_sim_ns=30_000_000_000,
                     diagnostic_gap_ns=40_000_000, registered_gap_ns=50_000_000,
                     baseline_minimum_events=50, maximum_treatment_fraction=0.5,
                     require_over_50ms_nonincrease=True, require_both_complete=True)
SCENE = 'obstacle.center_tall_barrier.01'
PRIVATE = ROOT / 'artifacts/runs'
PACING_METRIC = dict(SHADOW_METRIC, measured_nominal_rtf_min=0.60,
                     measured_treatment_rtf_min=0.50, measured_treatment_rtf_max=0.56)
DEFERRAL_METRIC = dict(start_sim_ns=10_000_000_000, minimum_matched_sim_ns=30_000_000_000,
                       diagnostic_gap_ns=40_000_000, registered_gap_ns=50_000_000,
                       baseline_minimum_events=5, maximum_treatment_fraction=0.5,
                       require_over_40ms_nonincrease=True, require_both_complete=True)
REPLICATION_END_NS = 85_000_000_000
REPLICATION_ORDERS = {'ab': sensor_runtime.DEFERRAL_CASES, 'ba': sensor_runtime.DEFERRAL_CASES[::-1]}


class PairMode(NamedTuple):
    slot_policy: str
    scene: str
    cases: tuple
    binding_key: str
    metric: dict
    report: str


PAIR_MODES = {
    PAIR_POLICY: PairMode(SLOT_POLICY, SCENE, SHADOW_CASES, 'shadow_case', SHADOW_METRIC, 'shadow-pair.json'),
    PACING_PAIR_POLICY: PairMode(PACING_SLOT_POLICY, sensor_runtime.PACING_SCENE, sensor_runtime.PACING_CASES,
                                 'pacing_case', PACING_METRIC, 'pacing-pair.json'),
    DEFERRAL_PAIR_POLICY: PairMode(DEFERRAL_SLOT_POLICY, sensor_runtime.DEFERRAL_SCENE, sensor_runtime.DEFERRAL_CASES,
                                  'deferral_case', DEFERRAL_METRIC, 'deferral-pair.json'),
    CENTRAL_DEFERRAL_PAIR_POLICY: PairMode(DEFERRAL_SLOT_POLICY, SCENE, sensor_runtime.DEFERRAL_CASES,
                                          'deferral_case', DEFERRAL_METRIC, 'deferral-pair.json'),
}
SLOT_POLICIES = {m.slot_policy for m in PAIR_MODES.values()}


def source_grade(out, plan, receipt):
    acquisition = read(out / 'acquisition_plan.json')
    if digest(acquisition) != plan['acquisition_sha256']:
        raise ValueError('controlled acquisition plan changed')
    unit, = [r for r in acquisition['body']['sources'] if r['scene_id'] == plan['scene']]
    runtime = plan['runtime']
    grade = runner.old.grade_source_capture(out / 'source', unit, runtime['source_commit'], runtime,
        acquisition_plan=acquisition, return_code=receipt['return_code'], acquisition_protocol=registry)
    if not grade['passed']:
        raise ValueError('fresh canonical RGB-D acquisition did not verify: ' + str(grade.get('integrity_errors', [])))
    return grade


def require_pacing_refusal(reference):
    a = reference['analysis']
    if (reference['scene_id'] != sensor_runtime.PACING_SCENE
            or a['stage'] != 'cartesian_place_descent_stage_2_of_6'
            or a['controller_commanded'] is not False or a['bracket_contacts_bilateral'] is not True
            or a['publication_gap_already_over_limit'] is not True or a['formal_slots'] != 0):
        raise ValueError('pacing requires the sealed positive-Y descent publication gap')


def require_deferral_refusal(reference, runtime):
    a = reference['analysis']
    if (reference['scene_id'] != sensor_runtime.DEFERRAL_SCENE
            or a['stage'] != 'cartesian_place_descent_stage_1_of_6'
            or a['controller_commanded'] is not False or a['bracket_contacts_bilateral'] is not True
            or a['publication_gap_already_over_limit'] is not True or a['formal_slots'] != 0
            or regression_scene.pacing_profile(runtime) != regression_scene.PACED_055):
        raise ValueError('deferral requires the sealed paced negative-Y descent publication gap')


def require_central_deferral_refusal(reference, runtime):
    a=reference['analysis']
    role=exit_runtime(runtime)
    if (reference['scene_id']!=SCENE or a['stage']!='cartesian_pre_place_transfer_stage_2_of_4'
            or a['controller_commanded'] is not False or a['bracket_contacts_bilateral'] is not True
            or a['publication_gap_already_over_limit'] is not True or a['formal_slots']!=0
            or reference['first_observed_gap']!='world_step_gap_observed'
            or not role or role['policy']!=ORDERED_RGBD_EXIT
            or regression_scene.pacing_profile(runtime)!=regression_scene.PACED_055):
        raise ValueError('central deferral requires the sealed paced central world-step refusal')


def central_deferral_reference(path):
    plan=read(path/'plan.json');brief=read(path/'independent-replay.json')
    if (path.parent!=PRIVATE or plan['policy']!='central_same_sdk_contact_clock_v1'
            or plan['scene']!=SCENE or plan['formal_slots']!=0 or plan['retries']!=0
            or brief['policy']!=plan['policy'] or brief['formal_slots']!=0
            or brief['integrity'] or brief['strict_shutdown'] is not True or brief['physical'] is not False):
        raise ValueError('not the independently sealed central witness')
    runtime=plan['runtime']
    checked,_,_=replay_case(path/'probe','probe',runtime,replay_witness_source(path,plan),monotonic_diagnostic=True)
    if any(checked[k]!=brief[k] for k in ('comparison','trace_sha256','conclusion')):
        raise ValueError('central native witness replay differs')
    raw=path/'probe/python/result.json'
    ref=dict(scene_id=SCENE,result_sha256=file_hash(raw),directory=str(path),analysis=replay_gap(read(raw)),
             first_observed_gap=checked['conclusion'],witness_sha256=file_hash(path/'independent-replay.json'))
    require_central_deferral_refusal(ref,runtime)
    return runtime,ref


def require_pair(out, plan):
    mode = PAIR_MODES[plan['policy']]
    block = plan.get('replication_block')
    order = mode.cases if block is None else REPLICATION_ORDERS.get(block)
    if 'executor_witness' in plan and (plan['executor_witness'] is not True or plan.get('home_check') is not True):
        raise ValueError('executor witness is restricted to the single Home diagnostic')
    if 'defer_close_hold_gc' in plan and (plan['defer_close_hold_gc'] is not True
                                        or plan.get('executor_witness') is not True):
        raise ValueError('closed-hold GC deferral requires the single Home executor witness')
    if plan.get('home_check') is True:
        if plan['policy'] != DEFERRAL_PAIR_POLICY or block is not None:
            raise ValueError('Home check must be a single treatment slot')
        order = (mode.cases[1],)
    if (out.parent != PRIVATE or plan['scene'] != mode.scene
            or (block is not None and plan['policy'] != DEFERRAL_PAIR_POLICY)
            or order is None or plan['retries'] != 0 or plan['formal_slots'] != 0 or plan['order'] != list(order)
            or plan['metric'] != mode.metric
            or plan['tasks'] != {name: task_argv(mode.scene, out / name / 'python', out / 'source/snapshot.json',
                                                plan['runtime']) for name in order}):
        raise ValueError('not the frozen comparison')
    if plan['policy'] == PACING_PAIR_POLICY:
        require_pacing_refusal(plan['reference'])
        if plan['reference_sha256'] != plan['reference']['result_sha256']:
            raise ValueError('pacing reference hash differs')
    if plan['policy'] in DEFERRAL_PAIR_POLICIES:
        validator=require_central_deferral_refusal if plan['policy']==CENTRAL_DEFERRAL_PAIR_POLICY else require_deferral_refusal
        validator(plan['reference'], plan['runtime'])
        if (plan['reference_sha256'] != plan['reference']['result_sha256']
                or plan['observer_sha256'] == plan['treatment_observer_sha256']
                or plan['smoke_sha256'] == plan['treatment_smoke_sha256']
                or plan['acquire'] != source_argv(out, mode.scene, plan['runtime'])):
            raise ValueError('deferral reference, observer pair or acquisition differs')
    return digest(plan)


def slot_plan(out, pair, name):
    tag = require_pair(out, pair)
    mode = PAIR_MODES[pair['policy']]
    if name not in pair['order']:
        raise ValueError('slot was not authorized by the frozen plan')
    observer_sha = pair['treatment_observer_sha256'] if pair['policy'] in DEFERRAL_PAIR_POLICIES and name == mode.cases[1] else pair['observer_sha256']
    slot = dict(policy=mode.slot_policy, parent_plan=tag, scene=mode.scene, runtime=pair['runtime'],
                task=pair['tasks'][name], observer_sha256=observer_sha,
                step_sha256=pair['step_sha256'], retries=0, formal_slots=0, **{mode.binding_key: name})
    if pair.get('home_check') is True:
        slot['home_check'] = True
    if pair.get('executor_witness') is True:
        slot['executor_witness'] = True
    if pair.get('defer_close_hold_gc') is True:
        slot['defer_close_hold_gc'] = True
    return slot


def require_plan(out, plan):
    if plan['policy'] in SLOT_POLICIES:
        if out.parent.parent != PRIVATE:
            raise ValueError('slot is not in the private pair directory')
        pair = read(out.parent / 'plan.json')
        if out.name not in PAIR_MODES[pair['policy']].cases or plan != slot_plan(out.parent, pair, out.name):
            raise ValueError('slot differs from the frozen pair')
        return digest(plan)
    if (out.parent != PRIVATE or plan['policy'] != POLICY or plan['scene'] != SCENE
            or plan['retries'] != 0 or plan['formal_slots'] != 0
            or plan['task'] != task_argv(SCENE, out / 'python', out / 'source/snapshot.json', plan['runtime'])):
        raise ValueError('not the single guarded instrumented central task')
    return digest(plan)


def owned_task(path):
    out = path.parent
    plan = read(path)
    if path != out / 'plan.json' or os.environ.get(TAG) != require_plan(out, plan):
        raise ValueError('instrumented task must have the matching experiment supervisor')
    source_root = out.parent if plan['policy'] in SLOT_POLICIES else out
    if not read(source_root / 'source-readback.json')['passed']:
        raise ValueError('canonical input is not sealed')
    library_root = out if plan['policy'] == DEFERRAL_SLOT_POLICY else source_root
    if file_hash(library_root / 'sensor' / sensor_runtime.SENSOR_NAME) != plan['observer_sha256']:
        raise ValueError('private observer changed')
    import run_shared_hand_python_smoke
    sys.argv = plan['task'][1:]
    return run_shared_hand_python_smoke.main(sensor_wait_sha=plan['observer_sha256'], shadow_case=plan.get('shadow_case'),
                                           pacing_case=plan.get('pacing_case'), deferral_case=plan.get('deferral_case'),
                                           central_deferral=plan['policy']==DEFERRAL_SLOT_POLICY and plan['scene']==SCENE,
                                           executor_witness=plan.get('executor_witness',False),
                                           defer_close_hold_gc=plan.get('defer_close_hold_gc',False))


def smoke_proof(smoke, observer, *, treatment=False):
    plan, result = (read(smoke / name) for name in ('plan.json', 'result.json'))
    observer_sha = file_hash(observer)
    policy, verdict = ('periodic_render_deferral_smoke_v1', 'periodic_deferral_abi_and_alignment_verified') if treatment else (
        'sensor_wait_observer_smoke_v1', 'observer_abi_and_alignment_verified')
    if (plan['policy'] != policy or plan['sensor_sha256'] != observer_sha
            or result['mapped_sensor'] != str(observer) or result['verdict'] != verdict
            or not result['clean_exit'] or result['formal_slots'] != 0 or result['controller_commands'] != 0
            or file_hash(smoke / 'native.csv') != result['native_sha256']
            or file_hash(smoke / 'wait.csv') != result['wait_sha256']):
        raise ValueError('observer must be the exact library that passed the sealed two-camera smoke')
    if treatment:
        observed = deferral_stats((smoke / 'sdk.log').read_text(), expected=True)
        if observed != result['periodic_deferral'] or not observed['deferred_steps']:
            raise ValueError('treatment smoke lacks actual deferral evidence')
    return plan, observer_sha


def summarize(out, plan, snapshot, stage, lanes):
    case = read(out / 'python/result.json')
    directory = out / 'python'
    config = read(directory / 'experiment_config.json')
    binding = sensor_runtime.verify_wait_launch(directory / 'world.sdf',
        json.dumps(config['native_sensor_wait_binding']), require_plan(out, plan), starting=False)
    canonical = plan['runtime']['selected_sensor_runtime']
    selected = dict(canonical['selected_sensor'], library_path=binding['observer'], sha256=binding['observer_sha256'])
    expected = dict(canonical, selected_sensor=selected)
    observed = case['selected_sensor_runtime']
    identity = observed['observed_sdk']['identity']
    registration = read(out / 'sdk-registration.json')['sdk']
    if (binding != case['native_sensor_wait_binding'] or binding['observer_sha256'] != plan['observer_sha256']
            or any(binding.get(key) != plan.get(key) for key in ('shadow_case', 'pacing_case', 'deferral_case'))
            or binding['original'] != canonical['selected_sensor']['library_path']
            or binding['canonical_sha256'] != snapshot['body']['world_sha256']
            or config['canonical_sensor_runtime'] != canonical or config['selected_sensor_runtime_before'] != expected
            or observed['frozen_runtime'] != expected or observed['observed_sdk']['selected_sensor'] != selected
            or observed['verified'] is not True or observed['files_unchanged'] is not True
            or any(identity[k] != registration[k] for k in ('pid', 'start_ticks'))
            or stage['task']['integrity_errors'] or case['strict_shutdown_verified'] is not True):
        raise ValueError('owned diagnostic SDK or physical evidence does not bind to the capture')
    transcript = (directory / 'trial_001.log').read_text()
    if plan['policy']==DEFERRAL_SLOT_POLICY and plan['scene']==SCENE:
        from python_execution_lifecycle import verify_frozen_bridge_exit
        verify_frozen_bridge_exit(plan['runtime'],config,read(directory/'cleanup.json'),
                                  read(directory/'shutdown_health.json'),transcript)
    if any(transcript.count(text) != 1 for text in ('PANDA_SENSOR_WAIT_WITNESS finalized=1', 'PANDA_STEP_WITNESS finalized=1')):
        raise ValueError('both SDK traces must close successfully once')
    physical = case['physical_row']
    if (not plan.get('home_check') or stage['task']['physical_success']) and (
            physical['perception_validation_state'] != 'SUCCESS' or physical['perception_samples'] <= 0):
        raise ValueError('successful live RGB-D perception was not observed')
    trace = Path(binding['trace'])
    raw = read_waits(trace, identity['pid'])
    refusal = next((e['late_held_dispatch']['contact_refusal']
                    for e in case['pipeline_result']['arm_timing_events']
                    if (e.get('late_held_dispatch') or {}).get('contact_refusal')), None)
    aligned = align(lanes, replay_gap(case), monotonic_diagnostic=True) if refusal and refusal['kind']=='monotonic_receipt' else None
    if aligned != stage['comparison']:
        raise ValueError('archived held refusal clock evidence differs')
    report = dict(policy=plan['policy'], observer_binding=binding, task=stage['task'],
        sdk=dict(pid=identity['pid'], start_ticks=identity['start_ticks']),
        live_perception_samples=physical.get('perception_samples', 0), wait_sha256=file_hash(trace),
        native_trace_sha256=stage['trace_sha256'],
        wait_occupancy=None if plan.get('home_check') else compare(lanes, raw),
        matched_held_refusal=aligned, formal_slots=0)
    if plan['policy'] == DEFERRAL_SLOT_POLICY:
        report['periodic_deferral'] = deferral_stats(transcript, expected=plan['deferral_case'] == sensor_runtime.DEFERRAL_CASES[1])
    return report


def capture_slot(out, plan, snapshot, step, stop):
    child = [sys.executable, str(Path(__file__).resolve()), '--owned-task', str(out / 'plan.json')]
    stage, start, lanes = capture_task(out, child, snapshot, plan['runtime'], step, plan['step_sha256'],
        require_plan(out, plan), stop, bounded.EIGHT, pad_qualification=True, monotonic_trace=True)
    report = summarize(out, plan, snapshot, stage, lanes)
    atomic(out / 'wait-result.json', report)
    return report, start, lanes


def shadow_verdict(counts, complete, errors):
    baseline, treatment = counts
    if errors or not all(complete):
        return 'inconclusive_shadow_cases_not_comparable_or_complete'
    if baseline['coincident_over_40ms'] < SHADOW_METRIC['baseline_minimum_events']:
        return 'inconclusive_shadow_baseline_below_50_events'
    if (2*treatment['coincident_over_40ms'] <= baseline['coincident_over_40ms']
            and treatment['coincident_over_50ms'] <= baseline['coincident_over_50ms']):
        return 'shadow_off_met_directional_diagnostic_target'
    return 'preregistered_shadow_improvement_not_observed'


def pacing_verdict(counts, complete, errors):
    baseline, treatment = counts
    if errors or not all(complete):
        return 'inconclusive_pacing_cases_not_comparable_or_complete'
    if (baseline['measured_rtf'] < PACING_METRIC['measured_nominal_rtf_min']
            or not PACING_METRIC['measured_treatment_rtf_min'] <= treatment['measured_rtf']
            <= PACING_METRIC['measured_treatment_rtf_max']):
        return 'inconclusive_registered_pacing_not_observed'
    if baseline['coincident_over_40ms'] < PACING_METRIC['baseline_minimum_events']:
        return 'inconclusive_pacing_baseline_below_50_events'
    if (2*treatment['coincident_over_40ms'] <= baseline['coincident_over_40ms']
            and treatment['coincident_over_50ms'] <= baseline['coincident_over_50ms']):
        return 'pacing_055_met_directional_diagnostic_target'
    return 'preregistered_pacing_improvement_not_observed'


def deferral_verdict(counts, complete, errors, treatment):
    baseline, deferred = counts
    if errors or not all(complete):
        return 'inconclusive_deferral_cases_not_comparable_or_complete'
    if not treatment['deferred_steps']:
        return 'inconclusive_deferral_not_exercised'
    if baseline['coincident_over_50ms'] < DEFERRAL_METRIC['baseline_minimum_events']:
        return 'inconclusive_deferral_baseline_below_5_events'
    if (2 * deferred['coincident_over_50ms'] <= baseline['coincident_over_50ms']
            and deferred['coincident_over_40ms'] <= baseline['coincident_over_40ms']):
        return 'bounded_render_deferral_met_directional_target'
    return 'preregistered_deferral_improvement_not_observed'


def summarize_pair(out, plan, cases):
    policy = plan['policy']
    mode = PAIR_MODES[policy]
    reports, starts, streams = zip(*cases, strict=True)
    errors = paired_admission_errors(*starts)
    branches = [read(out / name / 'python/result.json')['pipeline_result'].get('selected_grasp_candidate_id')
                for name in mode.cases]
    if not branches[0] or branches[0] != branches[1]:
        errors.append('selected grasp branch differs')
    raw = [(lanes, read_waits(Path(r['observer_binding']['trace']), r['sdk']['pid']))
           for r, lanes in zip(reports, streams, strict=True)]
    complete = [r['task']['physical_success'] for r in reports]
    try:
        block = plan.get('replication_block')
        start_ns = mode.metric['start_sim_ns']
        if block is None:
            window = dict(earliest_ns=start_ns, exposure_ns=mode.metric['minimum_matched_sim_ns'])
        else:
            window = dict(earliest_ns=start_ns, latest_ns=REPLICATION_END_NS, exposure_ns=REPLICATION_END_NS-start_ns)
            first, second = (streams[mode.cases.index(name)]['world_step'] for name in REPLICATION_ORDERS[block])
            if max(x[1] for x in first.values()) >= min(x[1] for x in second.values()):
                errors.append('actual SDK traces do not prove the registered serial order')
        counts = compare_shadow_pair(raw, **window)
        if policy==PACING_PAIR_POLICY or policy in DEFERRAL_PAIR_POLICIES:
            for count, lanes in zip(counts, streams, strict=True):
                w = lanes['world_step']
                lo, hi = count['begin_sim_ns'], count['end_sim_ns']
                count['measured_rtf'] = (hi-lo)/(w[hi][1]-w[lo][1])
            if policy == PACING_PAIR_POLICY:
                conclusion = pacing_verdict(counts, complete, errors)
            else:
                conclusion = deferral_verdict(counts, complete, errors, reports[1]['periodic_deferral'])
        else:
            conclusion = shadow_verdict(counts, complete, errors)
    except ValueError as error:
        counts = None
        errors.append(str(error))
        conclusion = 'inconclusive_unmatched_simulation_exposure'
    result = dict(policy=policy, conclusion=conclusion, matched=counts, comparison_errors=errors,
                cases=[dict(name=name, physical_success=r['task']['physical_success'], metrics=r['task']['metrics'],
                            wait_sha256=r['wait_sha256'], native_trace_sha256=r['native_trace_sha256'],
                            grasp_branch=branch, live_perception_samples=r['live_perception_samples'],
                            refusal=r['matched_held_refusal'])
                       for name, r, branch in zip(mode.cases, reports, branches, strict=True)],
                formal_slots=0)
    if policy in DEFERRAL_PAIR_POLICIES:
        result['periodic_deferral'] = reports[1]['periodic_deferral']
    if block is not None:
        result['replication_block'] = block
    return result


def provision_observer(path, source, expected):
    path.parent.mkdir(exist_ok=True)
    if not path.exists():
        with path.open('xb') as copy:
            copy.write(source.read_bytes())
    if path.resolve(strict=True) != path or file_hash(path) != expected:
        raise ValueError('private observer fingerprint differs')


def summarize_home_check(out, capture_report):
    from panda_manipulation.hand_effort_observation import SPEC as OBSERVATION, delivery_span
    from panda_manipulation.hand_effort_readback import close_gc_report, replay_controller
    from panda_manipulation.hand_effort_runtime import CLOSE_GC_POLICY, executor_gap_report
    from panda_manipulation.payload_contact_session import HOME_ACK_POLICY, home_ack_errors
    task = read(out / sensor_runtime.DEFERRAL_CASES[1] / 'python/result.json')['pipeline_result']
    if task.get('home_scene_ack_policy') != HOME_ACK_POLICY or home_ack_errors(task):
        raise ValueError('new Home scene acknowledgment did not replay')
    acks = [e['home_scene_ack'] for e in task['payload_contact_events'] if 'home_scene_ack' in e]
    lag = [row['plan_requested_monotonic_s']-row['observed_monotonic_s'] for row in acks
           if 'plan_requested_monotonic_s' in row]
    passed = capture_report['task']['physical_success']
    if passed and (not lag or not capture_report['periodic_deferral']['deferred_steps']):
        raise ValueError('successful Home check lacks exercised scheduling and ready scene evidence')
    report = dict(policy=HOME_CHECK_POLICY, physical_success=passed, reason=task['failure_reason'],
                  plan_after_ack_s=lag, computation_s=(task.get('computation_budget') or {}).get('consumed_s'),
                  metrics=capture_report['task']['metrics'], measured_home_required=True, formal_slots=0)
    holds = []
    for event in (task.get('hand_effort_runtime') or {}).get('events', []):
        if event['kind'] != 'terminal_hold' or not any('delivery' in row for row in event['records']):
            continue
        records = event['records']
        for record in records:
            replay_controller(record)
        largest = max((delivery_span(a, b) for a, b in zip(records, records[1:])),
                      key=lambda item: item['observation_gap_s'], default=None)
        holds.append(dict(target_m=event['target_m'], samples=len(records), verified=event['verified'],
                          metadata_samples=sum('delivery' in row for row in records), largest_gap=largest))
    if holds:
        report.update(hand_hold_gap_limit_s=OBSERVATION['maximum_sample_gap_s'], hand_delivery=holds)
    plan = read(out / 'plan.json')
    expected_trace = plan.get('executor_witness') is True
    if ('hand_executor_timing' in task) != expected_trace:
        raise ValueError('actual hand executor witness differs from the Home plan')
    hand_runtime = task.get('hand_effort_runtime') or {}
    if expected_trace:
        events = hand_runtime.get('events', [])
        report['hand_executor'] = executor_gap_report(task['hand_executor_timing'],
            [event for event in events if event['kind'] == 'terminal_hold'])
    expected_gc = plan.get('defer_close_hold_gc') is True
    gc_report = close_gc_report(hand_runtime)
    if (gc_report['policy'] == CLOSE_GC_POLICY) != expected_gc:
        raise ValueError('actual closed-hold GC mode differs from the Home plan')
    if expected_gc:
        if passed and not (gc_report['windows'] and all(row['verified'] for row in gc_report['windows'])):
            raise ValueError('successful Home check lacks an exercised closed-hold GC scope')
        report['closed_hold_gc'] = gc_report
    return report


def run(args, *, replication_block=None):
    out = args.output_dir.resolve()
    ref, smoke, observer, step = (p.resolve(strict=True) for p in (args.reference, args.smoke, args.observer, args.step))
    home_check = getattr(args, 'home_check', False)
    policy = (CENTRAL_DEFERRAL_PAIR_POLICY if getattr(args,'central_deferral_pair',False)
              else DEFERRAL_PAIR_POLICY if args.deferral_pair or home_check else PACING_PAIR_POLICY if args.pacing_pair
              else PAIR_POLICY if args.shadow_pair else POLICY)
    mode = PAIR_MODES.get(policy)
    scene = mode.scene if mode else SCENE
    if (out.parent != PRIVATE or out.exists() is not args.resume or (args.resume and mode is None)
            or not all(p.is_relative_to(PRIVATE) for p in (ref, smoke, observer, step))
            or observer.name != WITNESS or step.name != 'libpanda_step_witness.so' or TAG in os.environ
            or any(v in os.environ for v in (*RENDER_VARS, sensor_runtime.WAIT_ENV))):
        raise ValueError('require a new private directory, private artifacts and a clean experiment environment')
    prior_smoke, digest_observer = smoke_proof(smoke, observer)
    step_sha = file_hash(step)
    reference = None
    if policy==CENTRAL_DEFERRAL_PAIR_POLICY:
        old_runtime,reference=central_deferral_reference(ref)
        reference_sha=reference['result_sha256']
    elif policy in (PACING_PAIR_POLICY, DEFERRAL_PAIR_POLICY):
        old_runtime, reference = reference_refusal(ref)
        if policy == PACING_PAIR_POLICY:
            require_pacing_refusal(reference)
        else:
            require_deferral_refusal(reference, old_runtime)
        reference_sha = reference['result_sha256']
    else:
        previous = read(ref / 'plan.json')
        paired = read(ref / 'paired-diagnostic.json')
        if (previous['policy'] != 'paired_pad_full_load_sdk_affinity_v1'
                or previous['reference']['scene_id'] != SCENE or previous['order'] != list(CPU_CASES)
                or paired['formal_slots'] != 0 or paired['comparison_errors'] or previous['plugin_sha256'] != step_sha):
            raise ValueError('require the sealed central timing pair')
        old_runtime = previous['runtime']
        reference_sha = file_hash(ref / 'paired-diagnostic.json')
    pacing = regression_scene.pacing_profile(old_runtime) if policy in DEFERRAL_PAIR_POLICIES else None
    exit_opts=dict(bridge_exit=ORDERED_RGBD_EXIT) if policy==CENTRAL_DEFERRAL_PAIR_POLICY else {}
    runtime = runtime_identity(args.controller_clock_profile, pacing=pacing, **exit_opts)
    if (runtime['dirty'] or runtime != dict(old_runtime, source_commit=runtime['source_commit'])
            or prior_smoke['step_plugin_sha256'] != step_sha
            or prior_smoke['sdk'] != runtime['selected_sensor_runtime']):
        raise ValueError('require the same installed pad workcell, SDK and controller runtime as the reference')
    if policy in DEFERRAL_PAIR_POLICIES:
        treatment_observer = args.treatment_observer.resolve(strict=True)
        treatment_smoke = args.treatment_smoke.resolve(strict=True)
        if (not all(p.is_relative_to(PRIVATE) for p in (treatment_observer, treatment_smoke))
                or treatment_observer.name != WITNESS):
            raise ValueError('require an isolated authenticated treatment library and smoke')
        alternate, alternate_sha = smoke_proof(treatment_smoke, treatment_observer, treatment=True)
        if (alternate['sdk'] != prior_smoke['sdk'] or alternate['step_plugin_sha256'] != step_sha
                or alternate['source_world_sha256'] != prior_smoke['source_world_sha256']):
            raise ValueError('deferral libraries must pass the same two-camera smoke world and SDK')
    acquisition = (read(out / 'acquisition_plan.json') if args.resume else
                   registry.plan(runtime['source_commit'], 'obstacle', 'qualification', uuid.uuid4().hex))
    snapshot_path = out / 'source/snapshot.json'
    acquire = source_argv(out, scene, runtime)
    plan = dict(policy=policy, scene=scene, runtime=runtime,
                acquisition_sha256=digest(acquisition), acquire=acquire,
                observer_sha256=digest_observer, reference_sha256=reference_sha,
                smoke_sha256=file_hash(smoke / 'result.json'), step_sha256=step_sha, retries=0, formal_slots=0)
    if reference is not None:
        plan['reference'] = reference
    if policy in DEFERRAL_PAIR_POLICIES:
        plan.update(treatment_observer_sha256=alternate_sha, treatment_smoke_sha256=file_hash(treatment_smoke / 'result.json'))
    if mode:
        order = mode.cases[1:] if home_check else mode.cases
        plan.update(order=list(order), metric=mode.metric, tasks={
            name: task_argv(scene, out / name / 'python', snapshot_path, runtime) for name in order})
        if home_check:
            plan['home_check'] = True
        if getattr(args, 'executor_witness', False):
            plan['executor_witness'] = True
        if getattr(args, 'defer_close_hold_gc', False):
            plan['defer_close_hold_gc'] = True
        if replication_block is not None:
            plan.update(replication_block=replication_block, order=list(REPLICATION_ORDERS[replication_block]))
        tag = require_pair(out, plan)
    else:
        plan['task'] = task_argv(SCENE, out / 'python', snapshot_path, runtime)
        tag = require_plan(out, plan)
    with (PRIVATE / 'normal_release_family.lock').open('a+') as lock, ownership_scope(visibility_proof()), PauseSignals() as signals:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        sensor = out / 'sensor' / sensor_runtime.SENSOR_NAME
        if args.resume:
            if (read(out / 'plan.json') != plan or
                    (policy not in DEFERRAL_PAIR_POLICIES and file_hash(sensor) != digest_observer)):
                raise ValueError('resume requires the same sealed source and installed runtime')
            if (out / ('home-check.json' if home_check else mode.report)).exists():
                raise ValueError('pair is already terminal; use --verify')
        else:
            out.mkdir(parents=True, exist_ok=False)
            if policy not in DEFERRAL_PAIR_POLICIES:
                provision_observer(sensor, observer, digest_observer)
            atomic(out / 'plan.json', plan)
            atomic(out / 'acquisition_plan.json', acquisition)

        def stop():
            if signals.mode:
                return dict(mode='cancel', reason=signals.reason)

        receipt = collect_once(out, 'source', acquire, tag, stop)
        grade = source_grade(out, plan, receipt)
        checkpoint = out / 'source-readback.json'
        if checkpoint.exists():
            if grade != read(checkpoint):
                raise ValueError('source replay differs from the sealed acquisition')
        else:
            atomic(checkpoint, grade)
        snapshot = load_snapshot(snapshot_path)
        if mode is None:
            return show(capture_slot(out, plan, snapshot, step, stop)[0])
        cases = {}
        for name in plan['order']:
            if stop():
                raise ValueError('study interrupted before ' + name)
            print('Comparison slot: ' + name, flush=True)
            target = out / name
            registered = slot_plan(out, plan, name)
            sealed = target / 'plan.json'
            nested = target / 'sensor' / sensor_runtime.SENSOR_NAME
            initial_entries = [{sealed}]
            if policy in DEFERRAL_PAIR_POLICIES and nested.parent.is_dir():
                if not (set(nested.parent.iterdir()) <= {nested}):
                    raise ValueError('unexpected private observer directory contents')
                initial_entries.append({sealed, nested.parent})
            if target.exists():
                if not args.resume or read(sealed) != registered:
                    raise ValueError('existing slot differs from the frozen pair')
                if (target / 'wait-result.json').exists():
                    cases[name] = verify_slot(target, registered, snapshot)
                    continue
                if set(target.iterdir()) not in initial_entries:
                    raise ValueError('refusing to replace a started slot: ' + name)
            else:
                target.mkdir()
                atomic(sealed, registered)
            if policy in DEFERRAL_PAIR_POLICIES:
                provision_observer(nested, treatment_observer if name == mode.cases[1] else observer,
                                   registered['observer_sha256'])
            cases[name] = capture_slot(target, registered, snapshot, step, stop)
        if home_check:
            report = summarize_home_check(out, cases[order[0]][0])
        else:
            report = summarize_pair(out, plan, [cases[name] for name in mode.cases])
        atomic(out / ('home-check.json' if home_check else mode.report), report)
        return show_pair(report)


def verify_slot(out, plan, snapshot):
    require_plan(out, plan)
    case = read(out / 'diagnostic.json')
    row, start = replay(out / 'python', 'python', bounded.QUINTIC_RELEASE, plan['runtime'], snapshot,
                    sealed_supervision(out, 'python'), worker_profile=bounded.EIGHT,
                    fixed_pad_diagnostic=True, pad_qualification=True)
    trace = out / 'sdk-steps.csv'
    pid = read(out / 'sdk-registration.json')['sdk']['pid']
    lanes, summary = read_steps(trace, pid, monotonic_diagnostic=True)
    if case['task'] != row or case['trace_sha256'] != file_hash(trace) or case['raw_trace'] != summary:
        raise ValueError('archived task or native trace differs from independent replay')
    report = summarize(out, plan, snapshot, case, lanes)
    if read(out / 'wait-result.json') != report:
        raise ValueError('archived timing summary differs')
    return report, start, lanes


def read_pair(out):
    plan = read(out / 'plan.json')
    mode = PAIR_MODES[plan['policy']]
    if plan.get('home_check'):
        raise ValueError('a single Home check cannot be counted in a paired comparison')
    require_pair(out, plan)
    if plan['policy']==CENTRAL_DEFERRAL_PAIR_POLICY:
        old,reference=central_deferral_reference(Path(plan['reference']['directory']).resolve(strict=True))
        if reference!=plan['reference'] or plan['runtime']!=dict(old,source_commit=plan['runtime']['source_commit']):
            raise ValueError('sealed reference or runtime differs')
    if source_grade(out, plan, sealed_supervision(out, 'source')) != read(out / 'source-readback.json'):
        raise ValueError('archived source readback differs')
    snapshot = load_snapshot(out / 'source/snapshot.json')
    report = summarize_pair(out, plan, [verify_slot(out / name, read(out / name / 'plan.json'), snapshot)
                                        for name in mode.cases])
    if report != read(out / mode.report):
        raise ValueError('archived comparison differs')
    return plan, snapshot, report


def verify(out):
    plan = read(out / 'plan.json')
    mode = PAIR_MODES.get(plan['policy'])
    if plan.get('home_check'):
        require_pair(out, plan)
        if source_grade(out, plan, sealed_supervision(out, 'source')) != read(out / 'source-readback.json'):
            raise ValueError('archived Home source readback differs')
        slot = out / sensor_runtime.DEFERRAL_CASES[1]
        checked = verify_slot(slot, read(slot / 'plan.json'), load_snapshot(out / 'source/snapshot.json'))[0]
        report = summarize_home_check(out, checked)
        if report != read(out / 'home-check.json'):
            raise ValueError('archived Home check differs from independent replay')
        return show_pair(report)
    if mode is not None:
        return show_pair(read_pair(out)[2])
    require_plan(out, plan)
    if source_grade(out, plan, sealed_supervision(out, 'source')) != read(out / 'source-readback.json'):
        raise ValueError('archived source readback differs')
    snapshot = load_snapshot(out / 'source/snapshot.json')
    return show(verify_slot(out, plan, snapshot)[0])


def show_pair(report):
    print(json.dumps(report, indent=2), flush=True)
    return 0


def show(report):
    exposure = report['wait_occupancy']
    print(json.dumps(dict(physical_success=report['task']['physical_success'], reason=report['task']['reason'],
        metrics=report['task']['metrics'], intervals=exposure['matched_intervals'],
        coincident_over_50ms=exposure['coincident_over_50ms'],
        condition_dominated_intervals=exposure['condition_dominated_intervals'],
        conclusion=exposure['conclusion'], matched_held_refusal=report['matched_held_refusal'],
        formal_slots=0), indent=2), flush=True)
    return 0


def main():
    if len(sys.argv) == 3 and sys.argv[1] == '--owned-task':
        return owned_task(Path(sys.argv[2]).resolve(strict=True))
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--verify', type=Path)
    pairs = p.add_mutually_exclusive_group()
    pairs.add_argument('--shadow-pair', action='store_true', help='execute one registered on/off comparison')
    pairs.add_argument('--pacing-pair', action='store_true',
                       help='compare positive-Y physics pace 1.0 versus 0.55 without changing camera or control settings')
    pairs.add_argument('--deferral-pair', action='store_true',
                       help='compare one unchanged paced negative-Y run with bounded periodic render deferral')
    pairs.add_argument('--central-deferral-pair', action='store_true',
                       help='one central comparison anchored to the sealed native world-step refusal')
    pairs.add_argument('--home-check', action='store_true',
                       help='one treated negative-Y diagnostic for the guarded Home scene acknowledgment')
    p.add_argument('--resume', action='store_true', help='reuse only replayed slots; never replace a started slot')
    p.add_argument('--executor-witness', action='store_true',
                   help='record the actual single-thread executor during the one guarded Home check')
    p.add_argument('--defer-close-hold-gc', action='store_true',
                   help='defer automatic cyclic GC just during the guarded closed-hand hold')
    paths = ('reference', 'smoke', 'observer', 'step', 'controller-clock-profile', 'output-dir')
    for key in paths:
        p.add_argument('--' + key, type=Path)
    p.add_argument('--treatment-observer', type=Path)
    p.add_argument('--treatment-smoke', type=Path)
    a = p.parse_args()
    options = [getattr(a, key.replace('-', '_')) for key in paths]
    alternate = a.treatment_observer, a.treatment_smoke
    if a.verify is not None:
        if (any(options) or any(alternate) or a.shadow_pair or a.pacing_pair or a.deferral_pair or a.central_deferral_pair
                or a.home_check or a.resume or a.executor_witness or a.defer_close_hold_gc):
            p.error('--verify only takes a sealed diagnostic directory')
        return verify(a.verify.resolve(strict=True))
    if not all(options):
        p.error('capture requires all artifact paths, the controller clock and a new output')
    if a.executor_witness and not a.home_check:
        p.error('--executor-witness requires --home-check')
    if a.defer_close_hold_gc and not a.executor_witness:
        p.error('--defer-close-hold-gc requires --executor-witness')
    alternate_mode = a.deferral_pair or a.central_deferral_pair or a.home_check
    if (alternate_mode and not all(alternate)) or (not alternate_mode and any(alternate)):
        p.error('the deferral pair requires both treatment artifacts; other modes accept neither')
    return run(a)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, TypeError) as error:
        print('REFUSED:', error, file=sys.stderr)
        raise SystemExit(2)
