"""Audit two frozen estimator-bound diagnostic slots with no replacements."""
import argparse
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

from acquisition_pair_comparison import disposition
from audit_handover_close import audit as audit_close
from audit_acquisition_pair_comparison import audit as audit_acquisition, audit_deferred
from audit_acquisition_motion_guard import audit as audit_active
from audit_lift_motion_trace import audit as audit_lift
from audit_live_home import audit as audit_home
from audit_overhead_reference import digest, read
from audit_paired_feedback_watch import audit as audit_pairs
from audit_transfer_attitude import audit as audit_transfer
from execute_loaded_reorientation import MAX_FEEDBACK_GAP_S
from panda_manipulation.resumable_experiment import atomic


SLOTS = (1,2)


def descent_stop(run):
    terminal = run/'gazebo_descent_terminal.json'
    if not terminal.exists():
        return None
    state = read(terminal)
    if not state['reason']:
        return None
    trace_file = run/'gazebo_descent_trace.json'
    trace = read(trace_file)
    if trace['reason']!=state['reason'] or not state['descent_commanded'] or state['release_commanded']:
        raise ValueError('descent stop and trace or command scope differ')
    return dict(reason=state['reason'],cancel_acknowledged=state['cancel_acknowledged'],
        controller_status=state['status'],moveit_error=state['moveit_error'],
        samples=len(trace['rows']),last_sample_sim_ns=trace['rows'][-1]['elapsed_ns'] if trace['rows'] else None,
        terminal_sha256=digest(terminal),trace_sha256=digest(trace_file))


def feedback_diagnostics(run,plan):
    world = plan['world_sha256']
    details = {}
    for phase in ('reorientation','descent'):
        file = run/f'gazebo_{phase}_trace.json'
        if file.exists():
            trace = read(file)
            if 'feedback_watch' in trace:
                guarded = 'active_acquisition_guard' in trace
                if guarded!=bool(plan.get('use_acquisition_guard')):
                    raise ValueError('motion audit authority differs from launch configuration')
                details[phase] = audit_pairs(trace['feedback_watch'],
                    trace['legacy_pairs'] if guarded else trace['rows'],
                    trace['reason'],MAX_FEEDBACK_GAP_S,authoritative=not guarded)
                details[phase]['trace_sha256'] = digest(file)
                if guarded:
                    goal = read(run/f'gazebo_{phase}_goal.json')
                    active = audit_active(trace,goal['dispatch_ns'],world,MAX_FEEDBACK_GAP_S,
                                          require_history=plan.get('stamped_joint_history',False))
                    dispatch = read(run/f'gazebo_{phase}_dispatch_admission.json')['samples'][-1]
                    if (not dispatch['admitted'] or dispatch['acquisition']['rejection'] is not None
                            or dispatch['clock_ns']!=goal['dispatch_ns']
                            or active['injection'] and not (phase=='descent' and plan.get('inject_stale_guard_descent'))):
                        raise ValueError('active stamped dispatch or injection differs')
                    details[phase]['active_acquisition_guard'] = active
                if 'acquisition_comparison' in trace:
                    details[phase]['acquisition_comparison'] = audit_acquisition(
                        trace['acquisition_comparison'],trace['feedback_watch'],world)
                if 'delayed_acquisition_comparison' in trace:
                    details[phase]['delayed_acquisition_comparison'] = audit_deferred(
                        trace['delayed_acquisition_comparison'],trace['feedback_watch'],world)
    return details


def exact_home_readbacks(run,home):
    validation = run/'gazebo_home_validation.json'
    if not validation.exists():
        return []
    data = read(validation)
    if (home.get('final') is None or home['final']['validation_sha256']!=digest(validation)
            or not all('joint_readback' in row for row in data['rows'])):
        return []
    # The Home audit has independently replayed these raw snapshots.
    return [dict(observed_ns=row['observed_ns'],
        joint_stamp_ns=row['joint_readback']['raw']['sec']*1_000_000_000+row['joint_readback']['raw']['nanosec']
            if row['joint_readback']['raw'] else None,
        age_s=row['joints']['header_age_s'] if row['joints'] else None,
        refusal=row['joint_refusal']) for row in data['rows']]


def stamped_start_readbacks(run,plan):
    result = {}
    if not plan.get('use_acquisition_guard'):
        return result
    for phase in ('reorientation','descent'):
        file = run/f'gazebo_{phase}_dispatch_admission.json'
        if not file.exists():
            continue
        report = read(file)
        counts,skews,history,matches = Counter(),[],[],[]
        for row in report['samples']:
            stamp = row['acquisition']
            reject = disposition(stamp,stamp['previous_source_ns'])
            if stamp['joint_stamp_ns'] is not None:
                history.append({k:stamp[k] for k in ('joint_stamp_ns','joint_receipt_s')})
            if reject=='source_skew':
                paired = [past for past in history
                    if disposition(dict(stamp,**past),stamp['previous_source_ns']) is None]
                if paired:
                    best = min(paired,key=lambda past:abs(past['joint_stamp_ns']-stamp['source_ns']))
                    matches.append(dict(ros_ns=stamp['ros_ns'],source_ns=stamp['source_ns'],
                        latest_joint_stamp_ns=stamp['joint_stamp_ns'],joint_stamp_ns=best['joint_stamp_ns'],
                        new_skew_ns=abs(stamp['source_ns']-best['joint_stamp_ns'])))
            if stamp['source_ns'] is not None and stamp['joint_stamp_ns'] is not None:
                skews.append(abs(stamp['source_ns']-stamp['joint_stamp_ns']))
            expected = (reject is None and row['joint_drift_rad']<=.001 and row['relative_move_m']<=.002
                and row['relative_rotation_rad']<=.0174533 and 0.<=row['pose_age_s']<=.15
                and row['bilateral_stamps']>=3 and stamp.get('relative_move_m',float('inf'))<=.002
                and stamp.get('relative_rotation_rad',float('inf'))<=.0174533)
            if plan.get('stamped_joint_history'):
                expected = expected and (stamp.get('history_drift_rad_or_m',float('inf'))<=.001
                    and stamp.get('history_stopped') is True and 'joint_witness' in stamp)
            if (stamp['rejection']!=reject or stamp['ros_ns']!=row['clock_ns']
                    or row['admitted']!=expected):
                raise ValueError('stamped dispatch readback differs')
            counts[reject or 'paired'] += 1
        if report['admitted']!=report['samples'][-1]['admitted']:
            raise ValueError('stamped dispatch summary differs')
        result[phase] = dict(admitted=report['admitted'],stamped_counts=dict(counts),
            measured_source_skews_ns=skews,history_timing_counterfactual=matches,
            counterfactual_has_joint_positions=False,receipt_sha256=digest(file))
    return result


def audit(args):
    rows = []
    bindings = set()
    for slot in SLOTS:
        run = args.root/f'{args.batch}_{slot}'
        if not (run/'result.json').exists():
            rows.append(dict(slot=slot,status='missing_terminal_evidence',passed=False))
            continue
        plan,result = (read(run/f'{key}.json') for key in ('plan','result'))
        if (plan['source_commit']!=args.source_commit or not plan.get('estimator_bound_full_diagnostic')
                or not plan.get('execute_loaded_home') or result['qualification']):
            raise ValueError('slot differs from the frozen source or diagnostic')
        bindings.add(tuple(plan[key] for key in ('world_sha256','survey_sha256','live_world_y_plan_sha256')))
        if not result['strict_shutdown']:
            rows.append(dict(slot=slot,status='shutdown_not_verified',passed=False,errors=result['errors'],
                             result_sha256=digest(run/'result.json')))
            continue
        local = SimpleNamespace(**vars(args),run=run)
        closure = audit_close(run,args.source,with_full_chain=True) if (run/'live_reference_lease.json').exists() else None
        if (run/'gazebo_close_goal.json').exists() and closure is None:
            raise ValueError('closure has no estimator-bound proof')
        dispatch = run/'gazebo_close_dispatch.json'
        if dispatch.exists():
            cut = read(dispatch)['ros_ns']
            frames = read(run/'endpoint_silhouette_witness.json')['rows']
            depth = read(run/'endpoint_fused_depth.json')['pairs']
            if any(row['stamp_ns']>cut for row in frames) or any(max(row['stamps_ns'])>cut for row in depth):
                raise ValueError('post-close samples entered pre-close sensor evidence')
        home = audit_home(local)
        lift = audit_lift(run) if (run/'gazebo_lift_result.json').exists() else None
        transfer = audit_transfer(run) if (run/'gazebo_transfer_attitude_trace.json').exists() else None
        passed = home['status']=='home_verified'
        if passed and (not closure or not closure['measured_bilateral_contact'] or not lift
                or not lift['lift']['verified'] or lift['attitude']['status']!='sampled_attitude_verified'
                or not transfer or transfer['transfer']['status']!='physical_loaded_transfer'):
            raise ValueError('Home arrived without a verified estimator-bound physical prefix')
        rows.append(dict(slot=slot,status=home['status'],passed=passed,
            candidate_acquired=bool(closure and closure['handover']['summary']['acquired']),
            measured_bilateral_contact=bool(closure and closure['measured_bilateral_contact']),
            closure_status=closure['geometry']['status'] if closure and closure['geometry'] else None,
            closure_receipt_sha256=closure['closure_receipt_sha256'] if closure else None,
            lift_status=lift.get('attitude',{}).get('status') if lift else None,
            transfer_status=transfer['status'] if transfer else None,
            transfer_stop=transfer['cancellation'] if transfer else None,
            transfer_peak_rotation_rad=transfer.get('max_observed_rotation_rad') if transfer else None,
            descent_stop=descent_stop(run),
            paired_feedback=feedback_diagnostics(run,plan),
            injection_planned=bool(plan.get('inject_stale_guard_descent')),
            stamped_start=stamped_start_readbacks(run,plan),
            exact_home_readbacks=exact_home_readbacks(run,home),
            home=home,result_sha256=digest(run/'result.json')))
    if len(bindings)>1:
        raise ValueError('fixed cohort world, survey or plan hash changed')
    return dict(policy='fixed_estimator_bound_full_diagnostic_v1',source_commit=args.source_commit,
        slots=len(SLOTS),physical_home_passes=sum(row['passed'] for row in rows),
        trials=rows,qualification=False,default_pipeline=False,native_backend_equivalence=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('root','source','timed','timed-audit','fk-build','parameters','release-audit','archive','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--batch',required=True)
    parser.add_argument('--source-commit',required=True)
    args = parser.parse_args()
    result = audit(args)
    atomic(args.output,result)
    print([(r['slot'],r['status']) for r in result['trials']])
