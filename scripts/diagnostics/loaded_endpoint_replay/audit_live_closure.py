"""Recompute the observation-only online contact decision."""
import argparse
from pathlib import Path
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message

from audit_closure_sweep import grade
from audit_overhead_reference import digest, read
from check_measured_contact import measured_arm
from live_closure_check import movement_refusal, target_verdict, verdict
from simulator_target_shift import shifted_as_requested
from execute_live_transit import scene_authority
from panda_manipulation.resumable_experiment import atomic


def audit(run,*,verified_approach=None):
    approach = read(run/'online_audit.json') if verified_approach is None else verified_approach
    plan = read(run/'plan.json')
    if (not plan.get('observe_live_closure') or approach['closure_authorized']
            or approach['physical_grasp'] or not approach['online_summary']['acquired']):
        raise ValueError('not an independently verified open-only closure check')
    path = run/'live_closure_result.json'
    if not path.exists():
        refusal = read(run/'live_closure_refusal.json')
        if refusal['closure_authorized']:
            raise ValueError('failed contact check cannot authorize closure')
        return dict(status='check_refused',reason=refusal['reason'].split(':',1)[0],
                    refusal_sha256=digest(run/'live_closure_refusal.json'),
                    closure_authorized=False,qualification=False)
    result = read(path)
    events = read(run/'live_reference_lease.json')['events']
    event = next(e for e in events if e['state']=='CANDIDATE')
    raw = run/'live_closure'
    if plan.get('prepared_closure_checker') and 'CHECKER_READY' not in (raw/'sweep.log').read_text().splitlines():
        raise ValueError('missing prepared checker readiness')
    first_scene,last_scene = (deserialize_message((raw/name).read_bytes(),PlanningScene)
                             for name in ('scene-1.cdr','scene-after.cdr'))
    same_scene = scene_authority(first_scene)==scene_authority(last_scene)
    if (result['candidate_ros_ns']!=event['ros_ns'] or result['expires_ns']!=event['expires_ns']
            or result['finished_ros_ns']<event['ros_ns'] or result['wall_since_candidate_ns']<0
            or digest(raw/'sweep.log')!=result['log_sha256']
            or digest(raw/'0.cdr')!=result['request_sha256']
            or digest(raw/'scene-1.cdr')!=result['scene_sha256']
            or digest(raw/'scene-after.cdr')!=result['scene_after_sha256'] or same_scene!=result['same_scene']
            or result['geometry']!=grade((raw/'sweep.log').read_text())
            or any(result[k] for k in ('closure_authorized','physical_grasp','qualification'))):
        raise ValueError('closure geometry or candidate time binding differs')
    state = read(run/'result.json')['execution']['approach']['final']['positions']
    first = measured_arm(read(run/'candidate_joint_feedback.json')['feedback'],event,state)
    same = False
    try:
        second = measured_arm(result['final_joint_feedback'],dict(ros_ns=result['finished_ros_ns']),state)
        same = all(abs(a-b)<=.0001 for a,b in zip(first,second,strict=True))
    except (ValueError,TypeError):
        pass
    if same!=result['same_joints']:
        raise ValueError('stationary readback verdict differs')
    expected = verdict(result['finished_ros_ns'],result['expires_ns'],result['wall_since_candidate_ns'],
                       result['same_scene'],result['geometry']['passed'])
    timing_refusal = expected if expected=='reference_expired' else None
    if 'timing_refusal' in result and result['timing_refusal']!=timing_refusal:
        raise ValueError('timing refusal disagrees with the recorded lease')
    if expected=='geometry_verified' and not same:
        expected = 'stationary_readback_refused'
    target = result.get('target_readback')
    first_refusal = None
    if target is not None:
        before,after = target['before'],target['after']
        measured = target_verdict(before,after)
        if (measured!=(target['translation_m'],target['rotation_rad'],target['stable'])
                or before['received_monotonic_s']>=after['received_monotonic_s']
                or before!=read(run/'result.json')['execution']['approach']['gazebo_after']
                or target['injected_shift']!=plan.get('closure_interlock_shift',False)):
            raise ValueError('physical target readback differs')
        if target['injected_shift']:
            shift = read(run/'target_shift_readback.json')
            if (not shift['acknowledged'] or shift['used_for_control'] or len(shift['samples'])!=3
                    or shift['samples'][-1]!=after
                    or not all(shifted_as_requested(before['pose'],sample['pose']) for sample in shift['samples'])):
                raise ValueError('missing actual target displacement evidence')
            path = run/'first_movement_refusal.json'
            if path.exists():
                first_refusal = read(path)
                sample = first_refusal['sample']
                checked = movement_refusal(before,sample,now_ns=first_refusal['ros_ns'],
                    wall_since_candidate_ns=first_refusal['wall_since_candidate_ns'],
                    received_at_s=sample['received_monotonic_s']+first_refusal['receipt_age_s'],
                    expires_ns=event['expires_ns'])
                latched = [e for e in events if e['event']=='physical_target_moved']
                if (any(checked[k]!=v for k,v in first_refusal.items() if k!='receipt_age_s')
                        or not event['ros_ns']<=first_refusal['ros_ns']<=result['finished_ros_ns']
                        or not before['received_monotonic_s']<sample['received_monotonic_s']<=(
                            shift['samples'][0]['received_monotonic_s'])
                        or not shifted_as_requested(before['pose'],sample['pose'])
                        or not first_refusal['wall_since_candidate_ns']<=result['wall_since_candidate_ns']
                        or bool(latched)!=first_refusal['inside_candidate_lifetime']
                        or (latched and (len(latched)!=1 or latched[0]['state']!='REVOKED'
                            or latched[0]['ros_ns']!=first_refusal['ros_ns']))):
                    raise ValueError('first movement refusal does not bind the measured candidate')
        if not target['stable']:
            expected = 'physical_target_moved'
        elif expected=='geometry_verified' and not 0<=target.get('receipt_age_s',float('inf'))<=.25:
            expected = 'physical_readback_stale'
    elif plan.get('closure_interlock_shift',False):
        raise ValueError('missing physical target shift readback')
    if expected!=result['status']:
        raise ValueError('online closure verdict differs')
    return dict(result,timing_refusal=timing_refusal,independent_replay=True,
                **({'first_movement_refusal':first_refusal} if first_refusal else {}),
                **({'approach_audit_sha256':digest(run/'online_audit.json')} if verified_approach is None else {}),
                **({'shift_readback_sha256':digest(run/'target_shift_readback.json')}
                   if target and target['injected_shift'] else {}))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    print({key:report.get(key) for key in ('status','reason','wall_since_candidate_ns','check_wall_ns')})
