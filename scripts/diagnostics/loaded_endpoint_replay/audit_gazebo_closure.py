"""Audit the isolated one-shot close without upgrading it to a lift."""
import argparse
from math import isfinite
from pathlib import Path

from audit_overhead_reference import digest, read
from gazebo_closure_probe import FINGERS, contact_fingers
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS


def has_reorientation(run,plan):
    return (plan.get('execute_loaded_reorientation') is True
            and (run/'gazebo_reorientation_goal.json').is_file())


def has_descent(run,plan):
    return (has_reorientation(run,plan) and plan.get('execute_loaded_descent') is True
            and (run/'gazebo_descent_goal.json').is_file())


def has_release(run,plan):
    return (has_descent(run,plan) and plan.get('execute_loaded_release') is True
            and (run/'gazebo_release_goal.json').is_file())


def has_retreat(run,plan):
    return (has_release(run,plan) and plan.get('execute_loaded_retreat') is True
            and (run/'gazebo_retreat_goal.json').is_file())


def has_home(run,plan):
    return (has_retreat(run,plan) and plan.get('execute_loaded_home') is True
            and (run/'gazebo_home_goal.json').is_file())


def has_home_hand(run,plan):
    return has_home(run,plan) and (run/'gazebo_home_hand_goal.json').is_file()


def allowed_hand_goals(run,plan):
    return (1,)+(2,)*has_release(run,plan)+(3,)*has_home_hand(run,plan)


def audit(run):
    plan,result = (read(run/f'{name}.json') for name in ('plan','result'))
    if (not plan.get('gazebo_close_probe') or not result['strict_shutdown'] or result['qualification']):
        raise ValueError('expected clean simulator-only closure diagnostic')
    log = (run/'launch.log').read_text()
    hand_goals = log.count('[panda_hand_controller]: Received new action goal')
    arm_goals = log.count('[panda_arm_controller]: Received new action goal')
    if not result.get('execution',{}).get('approach',{}).get('reached') and not hand_goals:
        return dict(status='open_approach_not_completed',errors=result['errors'],arm_goals=arm_goals,
                    hand_goals=0,contact_verified=False,lift_verified=False,qualification=False)
    lift_sent = (run/'gazebo_lift_goal.json').exists()
    transfer_sent = (run/'gazebo_transfer_goal.json').exists()
    if (arm_goals not in (2,3,4,5,6,7,8) or (arm_goals>=3 and not (plan.get('gazebo_lift_probe') and lift_sent))
            or (arm_goals>=4 and not (plan.get('gazebo_transfer_probe') and transfer_sent))
            or (arm_goals>=5 and not has_reorientation(run,plan))
            or (arm_goals>=6 and not has_descent(run,plan))
            or (arm_goals>=7 and not has_retreat(run,plan))
            or (arm_goals==8 and not has_home(run,plan))
            or hand_goals>max(allowed_hand_goals(run,plan))):
        raise ValueError('closure diagnostic issued unexpected motion goals')
    dispatch = run/'gazebo_close_dispatch.json'
    summary = dict(hand_goals=hand_goals,contact_verified=False,lift_verified=False,qualification=False)
    if not dispatch.exists():
        if hand_goals:
            raise ValueError('missing hand dispatch receipt')
        refusal = run/'live_closure_refusal.json'
        observed = run/'live_closure_result.json'
        summary['status'] = (read(refusal)['reason'].split(':',1)[0] if refusal.exists()
                             else read(observed)['status'] if observed.exists() else 'no_usable_candidate')
        return summary
    check = read(run/'live_closure_result.json')
    sent = read(dispatch)
    goal = read(run/'gazebo_close_goal.json')['trajectory']
    if (sent['simulation_only'] is not True or check['status']!='geometry_verified'
            or not check['target_readback']['stable'] or not check['same_joints'] or not check['same_scene']
            or not check['finished_ros_ns']<=sent['ros_ns']<check['expires_ns']==sent['expires_ns']
            or not check['wall_since_candidate_ns']<=sent['wall_since_candidate_ns']<500_000_000
            or goal['joint_names']!=JOINTS or len(goal['points'])!=2 or goal['points'][-1]['positions']!=[.024,.024]):
        raise ValueError('close did not satisfy the fresh scene and waveform contract')
    physical = run/'gazebo_close_result.json'
    if not physical.exists():
        summary['status'] = 'command_without_verified_result'
        return summary
    data = read(physical)
    if hand_goals not in allowed_hand_goals(run,plan) or (
            data['physical_grasp'] or data['lift_commanded'] or data['qualification']):
        raise ValueError('contact evidence crossed the lift boundary')
    stamps = [row['stamp_ns'] for row in data['contacts'] if contact_fingers(row['contacts'])==FINGERS]
    if any(not sent['ros_ns']<t<=data['observed_ros_ns'] or data['observed_ros_ns']-t>200_000_000
           for t in stamps):
        raise ValueError('contact is stale or predates the dispatched goal')
    fingers = data['finger_positions_m']
    count = len(set(stamps))
    verified = (data['action_status']==4 and data['action_error']==0 and count>=3 and data['fresh_joint_feedback']
                and len(fingers)==2 and all(x is not None and isfinite(x) and abs(x-.024)<=.004 for x in fingers))
    if count!=data['bilateral_samples'] or verified!=data['contact_verified']:
        raise ValueError('bilateral contact does not replay')
    summary.update(status='bilateral_contact' if verified else 'contact_not_verified',
                   contact_verified=verified,bilateral_samples=count,finger_positions_m=fingers,
                   dispatch_wall_since_candidate_ns=sent['wall_since_candidate_ns'],
                   evidence_sha256={name:digest(run/name) for name in ('plan.json','result.json',
                      'gazebo_close_goal.json','gazebo_close_dispatch.json','gazebo_close_result.json',
                      'live_closure_result.json','launch.log')})
    if 'contact_counters' in data:
        summary.update(contact_counters=data['contact_counters'],
                       first_contact_header=data['first_contact_header'])
    return summary


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    print({key:report.get(key) for key in ('status','hand_goals','contact_verified','bilateral_samples','finger_positions_m')})
