"""Replay fixed timing perturbations from archived Gazebo observations; no motion."""
import argparse
from copy import deepcopy
from pathlib import Path

from acquisition_pair_comparison import disposition
from audit_overhead_reference import digest, read
from home_joint_readback import evaluate
from paired_feedback_watch import rejection
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import JointReadbackError, joint_record
from types import SimpleNamespace


def delay_cases(receipt,source):
    r,a = deepcopy(receipt),deepcopy(source)
    # Keep the real joint timing. Define a distinct aligned baseline for fault injection.
    r.update(pose_receipt_s=r['joint_receipt_s'],previous_used_pose_receipt_s=0.)
    a['previous_source_ns'] = 0
    cases = []
    for name in ('aligned','receipt_80ms_skew','stamped_160ms_old','stamped_60ms_skew',
                 'duplicate_acquisition','stale_joint'):
        legacy,stamped = deepcopy(r),deepcopy(a)
        if name=='receipt_80ms_skew':
            legacy['pose_receipt_s'] -= .08
        elif name=='stamped_160ms_old':
            stamped['source_ns'] = stamped['ros_ns']-160_000_000
            stamped['source_ros_receipt_ns'] = stamped['source_ns']+1_000_000
            stamped['source_wall_receipt_s'] = stamped['wall_s']-.16
        elif name=='stamped_60ms_skew':
            stamped['source_ns'] = stamped['joint_stamp_ns']-60_000_000
        elif name=='duplicate_acquisition':
            stamped['previous_source_ns'] = stamped['source_ns']
        elif name=='stale_joint':
            legacy['joint_stamp_ns'] = stamped['joint_stamp_ns'] = legacy['ros_ns']-120_000_001
        cases.append(dict(case=name,receipt_result=rejection(legacy) or 'paired',
            acquisition_result=disposition(stamped,stamped['previous_source_ns']) or 'paired',
            receipt=legacy,acquisition=stamped))
    return cases


def home_cases(positions,velocities,names,start_ns):
    now = next(ns for ns in range(start_ns,start_ns+10000) if ns/1e9<ns*1e-9)
    sec,nsec = divmod(now,1_000_000_000)
    snapshot = dict(now_ns=now,wall_s=10.,received_s=9.99,
        raw=dict(sec=sec,nanosec=nsec,names=names,positions=positions,velocities=velocities))
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec,nanosec=nsec)),
                              name=names,position=positions,velocity=velocities)
    try:
        joint_record(message,now/1e9,.01)
    except JointReadbackError as error:
        legacy = error.reason
    else:
        legacy = None
    cases = []
    for name in ('same_tick','one_ns_future','one_ns_stale','stale_receipt','moving_joint','outside_home'):
        raw = deepcopy(snapshot)
        if name=='one_ns_future':
            raw['now_ns'] -= 1
        elif name=='one_ns_stale':
            raw['now_ns'] += 500_000_001
        elif name=='stale_receipt':
            raw['received_s'] = 9.49
        elif name=='moving_joint':
            raw['raw']['velocities'][0] = .021
        elif name=='outside_home':
            raw['raw']['positions'][-1] = .0398
        result,refusal = evaluate(raw)
        cases.append(dict(case=name,passed=result is not None,refusal=refusal,readback=raw))
    return dict(legacy_equal_tick_refusal=legacy,legacy_equal_tick_age_s=now/1e9-now*1e-9,cases=cases)


def audit(cohort,trace,home):
    frozen = read(cohort)
    old,new = frozen['trials']
    if (frozen['qualification'] or old['paired_feedback']['descent']['trace_sha256']!=digest(trace)
            or new['home']['final']['validation_sha256']!=digest(home)
            or new['home']['status']!='home_verified'):
        raise ValueError('recorded simulation inputs not bound to the previous audit')
    contrast = read(trace)['acquisition_comparison']['receipt_skew_contrast']
    sample = read(home)['rows'][-1]['joints']
    delays = delay_cases(contrast['receipt'],contrast['acquisition'])
    readbacks = home_cases(sample['positions'],sample['velocities'],sample['names'],sample['stamp_ns'])
    if ([(row['receipt_result'],row['acquisition_result']) for row in delays]!=[
            ('paired','paired'),('receipt_skew','paired'),('paired','acquisition_age'),
            ('paired','source_skew'),('paired','no_new_acquisition'),('joint_stamp_age','joint_age')]
            or readbacks['legacy_equal_tick_refusal']!='future_joint_stamp'
            or [row['refusal']['reason'] if row['refusal'] else None for row in readbacks['cases']]!=[
                None,'future_joint_stamp','stale_joint_stamp','invalid_receipt_age','moving_joint','outside_home']):
        raise ValueError('fixed timing perturbation verdict differs')
    return dict(policy='archived_readback_clock_cases_v1',cohort_sha256=digest(cohort),
        descent_trace_sha256=digest(trace),home_source_sha256=digest(home),home=readbacks,
        delay_cases=delays,live_transport_fault_injected=False,commands=False,
        control_authority_changed=False,historical_home_refusal_explained=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('cohort','trace','home','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.cohort,args.trace,args.home)
    atomic(args.output,result)
    print([(row['case'],row['receipt_result'],row['acquisition_result']) for row in result['delay_cases']])
