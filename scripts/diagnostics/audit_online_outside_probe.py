"""Read-only audit of the first registered Python outside-probe attempt and its failed predecessor."""
import argparse
from hashlib import sha256
import json
from math import acos, degrees, dist, sqrt
from pathlib import Path
from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE, complete_suffix, python_readback_errors
from panda_manipulation.controlled_target_snapshot import load_snapshot,validate_live_guard


def angle(a,b):
    q=sum(x*y for x,y in zip(a,b,strict=True))/sqrt(sum(x*x for x in a)*sum(y*y for y in b))
    return degrees(2*acos(min(1.,abs(q))))


def audit(root,ranked):
    task_path=root/'python/result.json'
    result=json.loads(task_path.read_text());t=result['pipeline_result']
    snap=load_snapshot(root/'source/snapshot.json')
    if (result['final_state']!='FAILED' or not result['strict_shutdown_verified'] or
            t['controlled_target_snapshot']!=snap or not t['outside_branch_proposals']):
        raise ValueError('not a cleanly stopped outside development failure on the captured input')
    validate_live_guard(t['controlled_live_guard'],snap)
    rows=t['grasp_candidate_prevalidation_results'];full=[r['candidate_id'] for r in rows
        if complete_suffix(r,t['private_prediction_events'])]
    report=dict(source_commit=snap['body']['source_commit'],snapshot_id=snap['snapshot_id'],
        raw_task_sha256=sha256(task_path.read_bytes()).hexdigest(),final_state=result['final_state'],
        full_predicted_suffixes=full,generated=t['outside_branch_receipt']['candidate_ids'],
        failure=t['failure_reason'],arm_commands=len(t['arm_action_deadline_events']),
        hand_commands=len(t['gripper_command_history']),clean_exit=result['strict_shutdown_verified'])
    if not ranked:
        if report['arm_commands'] or report['hand_commands'] or '0/20-degree' not in report['failure']:
            raise ValueError('predecessor failed at a different boundary')
        return report
    errors=python_readback_errors(t,OUTSIDE_SCORE)
    if errors:raise ValueError(str(errors))
    stages={r['step']:r for r in t['steps']}
    events={e['stage']:e for e in t['arm_action_deadline_events']}
    if (not all(stages[k]['success'] for k in ('gripper_closed','tactile_grasp_check','physical_grasp_check')) or
            '30 degree admission envelope' not in report['failure'] or 'cartesian_grasp_probe' not in events):
        raise ValueError('expected completed physical probe and rejected rotation')
    trace_file=root/'python/validator_physical_pose_trace.json';trace=json.loads(trace_file.read_text())
    if trace['capacity_drops'] or trace['invalid_samples']:raise ValueError('incomplete validator trace')
    samples=trace['samples']; reference=samples[0]['quaternion']; z0=samples[0]['position'][2]
    def at(t):
        row=min(samples,key=lambda s:abs(s['receipt_steady_ns']*1e-9-t))
        if abs(row['receipt_steady_ns']*1e-9-t)>.15:raise ValueError('no nearby physical sample')
        return dict(delta_z_m=row['position'][2]-z0,rotation_deg=angle(row['quaternion'],reference))
    probe=events['cartesian_grasp_probe']
    from panda_manipulation_cpp.endpoint_fk import EndpointFk
    from panda_manipulation.ik_consistency import ARM,FINGERS
    from replay_certified_carry_pair import model_parameters
    fk=EndpointFk(model_parameters(t['start_scene_admission'],dict(finger_contact_profile='stock'))['robot_description'])
    hold=t['payload_settling_events'][-1]
    if not hold['accepted'] or hold['action_commanded']:raise ValueError('not a measured passive hold')
    hands=[];objects=[];gaps=[]
    for row in hold['observations']:
        fb=row['feedback']; js=dict(zip(fb['joint_names'],fb['positions'],strict=True))
        hands.append(fk.pose([js[n] for n in ARM]))
        gaps.append(sum(js[n] for n in FINGERS))
        objects.append([row['sample']['pose']['orientation'][k] for k in 'xyzw'])
    if len(hands)<2:raise ValueError('insufficient hold samples')
    report.update(selected=t['grasp_selection_audit']['selected_candidate_id'],physical_probe=stages['physical_grasp_check']['reason'],
        passive_hold=dict(samples=len(hands),duration_s=hold['completed_monotonic_s']-hold['started_monotonic_s'],
            settling_resets=hold['reset_count'],object_rotation_since_hold_start_deg=angle(objects[0],objects[-1]),
            max_palm_rotation_since_hold_start_deg=max(angle(hands[0][3:],p[3:]) for p in hands),
            max_palm_translation_since_hold_start_m=max(dist(hands[0][:3],p[:3]) for p in hands),
            min_opening_m=min(gaps),max_opening_m=max(gaps)),
        physical_trace_sha256=sha256(trace_file.read_bytes()).hexdigest(),
        nearest_receipt_samples=dict(approach_end=at(events['cartesian_approach']['terminal_monotonic_s']),
            probe_start=at(probe['sent_monotonic_s']),probe_end=at(probe['terminal_monotonic_s']),
            settling_end=at(t['payload_settling_events'][-1]['completed_monotonic_s'])))
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('original',type=Path);p.add_argument('ranked',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args()
    data=dict(original=audit(args.original,False),ranked=audit(args.ranked,True),qualification=False,physical_successes=0)
    with args.output.open('x') as stream:json.dump(data,stream,indent=2,allow_nan=False);stream.write('\n')
    print(json.dumps(data['ranked']['nearest_receipt_samples']))
