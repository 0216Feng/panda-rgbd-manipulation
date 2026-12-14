"""Independently regrade the bounded Gazebo lift and coupled object motion."""
import argparse
from pathlib import Path

from audit_gazebo_closure import audit as audit_close, has_descent, has_home, has_reorientation, has_retreat
from audit_overhead_reference import digest, read
from gazebo_closure_probe import FINGERS, contact_fingers
from gazebo_probe_lift import measure_lift
from panda_manipulation.resumable_experiment import atomic


def audit(run):
    summary = audit_close(run)
    plan = read(run/'plan.json')
    if not plan.get('gazebo_lift_probe'):
        raise ValueError('lift not explicitly enabled')
    source = run/'gazebo_lift_result.json'
    if not source.exists():
        refusal = run/'live_closure_refusal.json'
        return dict(status='lift_not_verified',closure=summary,goal_written=(run/'gazebo_lift_goal.json').exists(),
                    reason=read(refusal)['reason'] if refusal.exists() else 'no lift result',qualification=False)
    if not summary['contact_verified']:
        raise ValueError('lift was not preceded by verified bilateral contact')
    result = read(source)
    request = read(run/'gazebo_lift_prediction_request.json')
    reply = read(run/'gazebo_lift_prediction_reply.json')
    goal = read(run/'gazebo_lift_goal.json')
    result_plan = read(run/'live_corrected_scene.json')
    if (not reply['valid'] or reply['fraction']!=1. or goal['trajectory']!=reply['trajectory']
            or goal['controller_names']!=['panda_arm_controller'] or request['phase']!='ATTACHED_LIFT'
            or request['source_phase']!='READY_WORLD' or request['max_step']!=.001
            or result_plan['scene']['robot_state']['attached_collision_objects']
            or reply['source_scope']['robot_state']['attached_collision_objects']
            or request['start_state']['attached_collision_objects']
            or len(reply['predicted_scope']['robot_state']['attached_collision_objects'])!=1
            or not result['no_global_attachment'] or result['qualification']):
        raise ValueError('lift trajectory or private ownership differs')
    lift_target = [request['waypoints'][0]['position'][k] for k in 'xyz']
    start = result['hand_before_m']
    if any(abs(a-b)>1e-9 for a,b in zip(lift_target,[start[0],start[1],start[2]+.03],strict=True)):
        raise ValueError('lift was not the declared 30 mm vertical probe')
    hand = [b-a for a,b in zip(result['hand_before_m'],result['hand_after_m'],strict=True)]
    before,after = (result[key] for key in ('object_before','object_after'))
    obj = [after['pose']['position'][k]-before['pose']['position'][k] for k in 'xyz']
    stamps = {row['stamp_ns'] for row in result['contacts'] if contact_fingers(row['contacts'])==FINGERS}
    allowed_goals = (3,4) if plan.get('gazebo_transfer_probe') else (3,)
    if has_reorientation(run,plan):
        allowed_goals += (5,)
    if has_descent(run,plan):
        allowed_goals += (6,)
    if has_retreat(run,plan):
        allowed_goals += (7,)
    if has_home(run,plan):
        allowed_goals += (8,)
    if (hand!=result['hand_delta_m'] or obj!=result['object_delta_m']
            or before['received_monotonic_s']>=after['received_monotonic_s']
            or len(stamps)!=result['bilateral_samples']
            or any(not result['dispatch_ns']<s<=result['observed_ns'] or result['observed_ns']-s>200_000_000
                   for s in stamps)
            or (run/'launch.log').read_text().count('[panda_arm_controller]: Received new action goal')
               not in allowed_goals):
        raise ValueError('lift feedback or timing evidence differs')
    success = (result['controller_status']==4 and result['moveit_error']==1
               and measure_lift(hand,obj,len(stamps)))
    if result['verified']!=success:
        raise ValueError('lift verdict does not replay')
    if ('attitude' in result and (run/'gazebo_transfer_goal.json').exists()
            and result['attitude']['status']!='sampled_attitude_verified'):
        raise ValueError('transfer followed a failed lift attitude gate')
    return dict(status='physical_probe_lift' if success else 'lift_not_verified',verified=success,
                hand_delta_m=hand,object_delta_m=obj,bilateral_samples=len(stamps),closure=summary,
                result_sha256=digest(source),prediction_sha256=digest(run/'gazebo_lift_prediction_reply.json'),
                no_global_attachment=True,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run)
    atomic(args.output,result)
    print({k:v for k,v in result.items() if k!='closure'})
