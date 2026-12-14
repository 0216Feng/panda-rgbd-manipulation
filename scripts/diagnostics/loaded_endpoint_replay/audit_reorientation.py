"""Recompute sampled relative slip and bind a single simulation-only goal."""
import argparse
from pathlib import Path
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory
import yaml

from audit_fresh_suffix import audit as audit_suffix
from audit_acquisition_motion_guard import aligned
from audit_gazebo_closure import allowed_hand_goals, has_descent, has_home, has_release, has_retreat
from audit_overhead_reference import digest, read
from execute_loaded_reorientation import MAX_SLIP_M, MAX_SLIP_RAD, deviation, hand_pose, relative
from panda_manipulation.resumable_experiment import atomic


def audit(args):
    run = args.run
    base = run/'live_suffix_check'
    plan,result = (read(run/f'{f}.json') for f in ('plan','result'))
    if not plan.get('execute_loaded_reorientation') or not result['strict_shutdown'] or result['qualification']:
        raise ValueError('expected isolated reorientation experiment and clean shutdown')
    log = (run/'launch.log').read_text()
    hand_goals = log.count('[panda_hand_controller]: Received new action goal')
    arm_goals = log.count('[panda_arm_controller]: Received new action goal')
    route = run/'gazebo_reorientation_goal.json'
    descended = has_descent(run,plan)
    release = has_release(run,plan)
    retreat = has_retreat(run,plan)
    if (hand_goals>max(allowed_hand_goals(run,plan)) or (run/'gazebo_release_goal.json').exists()!=release
            or (run/'gazebo_descent_goal.json').exists()!=descended):
        raise ValueError('unexpected hand or suffix command')
    if not route.exists():
        if arm_goals>4:
            raise ValueError('unrecorded reorientation goal')
        return dict(status='reorientation_not_dispatched',errors=result['errors'],arm_goals=arm_goals,
                    hand_goals=hand_goals,descent_commanded=False,release_commanded=False,qualification=False)
    checked = audit_suffix(base,run,args.timed,args.timed_audit)
    goal,trace,terminal = (read(run/f'gazebo_reorientation_{name}.json') for name in ('goal','trace','terminal'))
    file = base/'0-spline.cdr'
    path = deserialize_message(file.read_bytes(),JointTrajectory)
    cap = read(run/'loaded_suffix_capture.json')
    reference = relative(cap['hand_pose'],cap['object_after']['pose'])
    if (not all(row['passed'] for row in checked['results'].values())
            or not checked['results']['descent']['placement_projection_admitted']
            or goal['reference']!=reference or not goal['simulation_only']
            or goal['source_spline_sha256']!=digest(file)
            or arm_goals not in (5,)+(6,)*descended+(7,)*retreat+(8,)*has_home(run,plan)
            or hand_goals not in allowed_hand_goals(run,plan)
            or goal['goal']['trajectory']['joint_trajectory']!=message_to_ordereddict(path)
            or goal['goal']['controller_names']!=['panda_arm_controller']
            or terminal['reason']!=trace['reason']
            or terminal['descent_commanded'] or terminal['release_commanded']):
        raise ValueError('sent action or preflight binding differs')
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    if digest(Path(endpoint_fk.__file__))!=goal['fk_binary_sha256']:
        raise ValueError('FK binary differs from execution')
    dispatch_arm = goal['dispatch_arm_rad']
    dispatch_relative = relative(hand_pose(fk,dispatch_arm),goal['dispatch_pose']['pose'])
    displacement,angle = deviation(reference,dispatch_relative)
    if (displacement>.002 or angle>.0174533 or goal['dispatch_bilateral_stamps']<3
            or max(abs(a-b) for a,b in zip(dispatch_arm,path.points[0].positions,strict=True))>.001):
        raise ValueError('dispatch did not preserve the checked high-state start')
    last_ros,last_pose = -1,0.
    violations = []
    for i,row in enumerate(trace['rows']):
        if not (last_ros<=row['elapsed_ns'] and 0<=row['elapsed_ns'] and last_pose<row['received_monotonic_s']
                and aligned(row,goal['dispatch_ns'],guarded=bool(plan.get('use_acquisition_guard')))):
            raise ValueError('paired feedback chronology differs')
        predicted = hand_pose(fk,row['joints_rad'])
        offset,angle = deviation(reference,relative(predicted,row['object_pose']))
        if predicted!=row['hand_pose'] or (offset,angle)!=(row['translation_m'],row['angle_rad']):
            raise ValueError('relative object pose does not replay')
        if offset>MAX_SLIP_M or angle>MAX_SLIP_RAD:
            violations.append(i)
        last_ros,last_pose = row['elapsed_ns'],row['received_monotonic_s']
    if (violations!=([len(trace['rows'])-1] if trace['reason']=='relative_payload_slip' else [])):
        raise ValueError('relative slip was not acted on at its first sampled violation')
    endpoint = run/'gazebo_reorientation_result.json'
    final = read(endpoint) if endpoint.exists() else None
    if final:
        hand = hand_pose(fk,final['joints_rad'])
        slip = deviation(reference,relative(hand,final['object']['pose']))
        error = max(abs(a-b) for a,b in zip(final['joints_rad'],path.points[-1].positions,strict=True))
        verified = (error<=.001 and slip[0]<=MAX_SLIP_M and slip[1]<=MAX_SLIP_RAD
                    and final['terminal_bilateral_stamps']>=3)
        if (terminal['status']!=4 or terminal['moveit_error']!=1 or terminal['reason'] or not trace['rows']
                or final['hand_pose']!=hand or final['descent_commanded'] or final['release_commanded']
                or slip!=(final['terminal_slip_m'],final['terminal_slip_rad'])
                or error!=final['endpoint_error_rad'] or final['verified']!=verified):
            raise ValueError('terminal retention does not replay')
    status = ('reorientation_verified' if final and final['verified'] else
              'reorientation_stop_verified' if terminal['cancel_acknowledged'] and terminal['status']==5
                     and terminal['moveit_error']==-7 else 'reorientation_not_verified')
    return dict(status=status,arm_goals=arm_goals,hand_goals=hand_goals,terminal=terminal,final=final,
        samples=len(trace['rows']),last_sample=trace['rows'][-1] if trace['rows'] else None,
        trace_sha256=digest(run/'gazebo_reorientation_trace.json'),
        goal_sha256=digest(route),errors=result['errors'],descent_commanded=descended,
        release_commanded=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('run','timed','timed-audit','fk-build','parameters','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args)
    atomic(args.output,report)
    print(report['status'])
