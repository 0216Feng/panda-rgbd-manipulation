"""Independently grade a guarded Gazebo return against the nine-joint Home state."""
import argparse
from math import isfinite
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

from audit_live_retreat import audit as audit_retreat
from audit_overhead_reference import digest, read
from check_measured_release import read_open
from execute_loaded_release import observed_support, placement
from execute_loaded_reorientation import deviation
from execute_loaded_retreat import evidence_reason
from home_joint_readback import evaluate
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS
from panda_manipulation.start_scene_admission import HOME, NAMES, POSITION_LIMITS


def home_errors(sample):
    if sample is None or sample['names']!=NAMES or not all(
            len(sample[k])==len(NAMES) and all(isfinite(v) for v in sample[k])
            for k in ('positions','velocities')):
        return None
    if (any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(sample['velocities']))
            or not 0.<=sample['header_age_s']<=.5 or not 0.<=sample['receipt_age_s']<=.5
            or sample['positions_rewritten'] or sample['timestamps_rewritten']):
        return None
    return [abs(x-y) for x,y in zip(sample['positions'],HOME,strict=True)]


def audit(args):
    run = args.run
    after_retreat = audit_retreat(args)
    plan,result = (read(run/f'{n}.json') for n in ('plan','result'))
    if not plan.get('execute_loaded_home') or not result['strict_shutdown'] or result['qualification']:
        raise ValueError('expected isolated Home diagnostic and strict exit')
    refusal = run/'live_closure_refusal.json'
    refusal = read(refusal)['reason'] if refusal.exists() else None
    receipt = run/'gazebo_home_goal.json'
    if not receipt.exists():
        admission = {stage:read(run/f'gazebo_{stage}_dispatch_admission.json')
            for stage in ('retreat','home') if (run/f'gazebo_{stage}_dispatch_admission.json').exists()}
        return dict(status='home_not_dispatched',retreat=after_retreat,last_refusal=refusal,
                    dispatch_admission=admission,errors=result['errors'],qualification=False)
    if (after_retreat['status']!='retreat_verified' or not after_retreat['home_preview']['admitted']
            or after_retreat['home_preview']['home_joint_tolerance_rad']!=.0005):
        raise ValueError('Home arm dispatch bypassed its same-run strict check')
    goal,trace,terminal = (read(run/f'gazebo_home_{k}.json') for k in ('goal','trace','terminal'))
    home_preview = run/'live_home_preview'
    spline = home_preview/'0-spline.cdr'
    joint = deserialize_message(spline.read_bytes(),JointTrajectory)
    settled = read(run/'gazebo_release_result.json')['rows'][-1]['object']['pose']
    table,fingers = observed_support(goal['dispatch_contacts'])
    admitted = read(run/'gazebo_home_dispatch_admission.json')
    entry = admitted['samples'][-1]
    log = (run/'launch.log').read_text()
    arm_goals = log.count('[panda_arm_controller]: Received new action goal')
    hand_goals = log.count('[panda_hand_controller]: Received new action goal')
    if (arm_goals!=8 or hand_goals not in (2,3)
            or not goal['simulation_only'] or goal['source_sha256']!=digest(spline)
            or not admitted['admitted'] or not entry['admitted'] or entry['clock_ns']!=goal['dispatch_ns']
            or entry['table_stamps']!=table or entry['finger_contacts']!=fingers
            or not 0.<=entry['pose_age_s']<=.15
            or goal['preview_sha256']!=digest(home_preview/'result.json')
            or goal['object_reference']!=settled
            or table<3 or evidence_reason(settled,goal['dispatch_observation']['pose'],fingers)
            or goal['goal']['controller_names']!=['panda_arm_controller']
            or goal['goal']['trajectory']['joint_trajectory']!=message_to_ordereddict(joint)
            or max(abs(goal['dispatch_joints'][j]-x) for j,x in zip(ARM,joint.points[0].positions,strict=True))>.001
            or terminal['reason']!=trace['reason'] or not terminal['home_commanded']):
        raise ValueError('Home arm goal or dispatch readback differs')
    last,last_ns = goal['dispatch_observation']['received_monotonic_s'],0
    for i,row in enumerate(trace['rows']):
        reason = evidence_reason(settled,row['pose'],row['fingers'])
        if (row['receipt']<=last or row['elapsed_ns']<last_ns
                or deviation(settled,row['pose'])!=(row['translation_m'],row['rotation_rad'])
                or reason and (i!=len(trace['rows'])-1 or reason!=trace['reason'])):
            raise ValueError('Home motion observation does not replay')
        last,last_ns = row['receipt'],row['elapsed_ns']
    arm_file = run/'gazebo_home_result.json'
    arm = read(arm_file) if arm_file.exists() else None
    if arm:
        table,fingers = observed_support(arm['contacts'])
        goal_error = max(abs(arm['joints'][j]-q) for j,q in zip(ARM,joint.points[-1].positions,strict=True))
        canonical_error = max(abs(arm['joints'][j]-q) for j,q in zip(ARM,HOME[:7],strict=True))
        geometry = placement(arm['object']['pose'])
        verified = (goal_error<=.001 and canonical_error<=.0005 and table>=3
                    and not evidence_reason(settled,arm['object']['pose'],fingers) and geometry['settled_geometry_passed'])
        if (terminal['status']!=4 or terminal['error']!=1 or terminal['reason'] or not trace['rows']
                or not arm['home_commanded'] or arm['qualification'] or arm['verified']!=verified
                or arm['endpoint_error_rad']!=goal_error or arm['placement']!=geometry):
            raise ValueError('Home arm endpoint differs')
    hand_file = run/'gazebo_home_hand_goal.json'
    validation = run/'gazebo_home_validation.json'
    final = None
    max_errors = None
    if hand_file.exists():
        hand = read(hand_file)
        admission = read(run/'gazebo_home_hand_dispatch_admission.json')
        last_hand = admission['samples'][-1]
        directory = run/'live_home_hand_check'
        preflight = read(directory/'result.json')
        log = directory/'open.log'
        ids = [str(i) for i in range(11)]
        states = read_open(log.read_text(),ids)
        waveform = hand['goal']['trajectory']
        if (not arm or not arm['verified'] or not hand['simulation_only']
                or hand['object_reference']!=settled or hand['home_arm_result_sha256']!=digest(arm_file)
                or not admission['admitted'] or not last_hand['admitted']
                or last_hand['clock_ns']!=hand['dispatch_ns'] or last_hand['table_stamps']<3
                or last_hand['finger_contacts'] or not 0.<=last_hand['pose_age_s']<=.15
                or last_hand['joint_drift']>.0005
                or hand['preflight_sha256']!=digest(directory/'result.json') or not preflight['passed']
                or preflight['log_sha256']!=digest(log) or states!=preflight['samples']
                or any(r['strict_collision'] or r['unexpected_collision'] for r in states.values())
                or any(preflight['request_hashes'][i]!=digest(directory/f'{i}.cdr') for i in ids)
                or preflight['scene_sha256']!=digest(directory/'scene-1.cdr')
                or waveform['joint_names']!=JOINTS or len(waveform['points'])!=2
                or waveform['points'][-1]['positions']!=HOME[-2:]):
            raise ValueError('Home hand restoration lacks strict preflight or stopped arm')
        if validation.exists():
            data = read(validation)
            if len(data['rows'])!=3 or hand_goals!=3 or data['qualification']:
                raise ValueError('Home hand result or sample inventory differs')
            errors = []
            for row in data['rows']:
                if 'joint_readback' in row and (
                        row['joint_readback']['now_ns']!=row['observed_ns']
                        or evaluate(row['joint_readback'])!=(row['joints'],row['joint_refusal'])):
                    raise ValueError('Home raw joint readback does not replay its verdict')
                table,fingers = observed_support(row['contacts'])
                if ((table,fingers)!=(row['table_stamps'],row['finger_contacts'])
                        or any(not hand['dispatch_ns']<x['stamp_ns']<=row['observed_ns']
                               or row['observed_ns']-x['stamp_ns']>200_000_000 for x in row['contacts'])):
                    raise ValueError('Home endpoint contact evidence differs')
                errors.append(home_errors(row['joints']))
            verified = (data['status']==4 and data['controller_error']==0 and all(
                err is not None and all(x<=cap for x,cap in zip(err,POSITION_LIMITS,strict=True))
                and row['table_stamps']>=3 and not evidence_reason(settled,row['object']['pose'],row['finger_contacts'])
                and placement(row['object']['pose'])['settled_geometry_passed']
                for row,err in zip(data['rows'],errors,strict=True)))
            if data['verified']!=verified:
                raise ValueError('canonical Home verdict differs')
            final = dict(verified=verified,placement=placement(data['rows'][-1]['object']['pose']),
                         table_stamps=[r['table_stamps'] for r in data['rows']],
                         **({'joint_refusals':[r['joint_refusal'] for r in data['rows']]}
                            if all('joint_refusal' in r for r in data['rows']) else {}),
                         validation_sha256=digest(validation))
            if all(err is not None for err in errors):
                max_errors = [max(values) for values in zip(*errors,strict=True)]
    elif hand_goals!=2 or validation.exists():
        raise ValueError('unrecorded Home hand result')
    return dict(status='home_verified' if final and final['verified'] else 'home_not_verified',
        retreat_status=after_retreat['status'],arm_verified=bool(arm and arm['verified']),arm_goals=arm_goals,
        hand_goals=hand_goals,arm_samples=len(trace['rows']),terminal=terminal,final=final,
        peak_object_move_m=max((r['translation_m'] for r in trace['rows']),default=None),
        maximum_home_joint_errors_rad_or_m=max_errors,home_preview=after_retreat['home_preview'],
        trace_sha256=digest(run/'gazebo_home_trace.json'),last_refusal=refusal,errors=result['errors'],
        qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('run','timed','timed-audit','fk-build','parameters','release-audit','archive','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args)
    atomic(args.output,report)
    print(report['status'])
