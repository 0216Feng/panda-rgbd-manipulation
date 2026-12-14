"""Bind the physical descent trace to the stopped reorientation and private check."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory
import yaml

from audit_overhead_reference import digest, read
from audit_lift_motion_trace import audit as audit_lift
from audit_acquisition_motion_guard import aligned
from audit_reorientation import audit as audit_reorientation
from audit_gazebo_closure import allowed_hand_goals, has_home, has_retreat
from check_bounded_connection import parse
from check_fresh_suffix import rebase_start
from check_standoff import arm
from execute_loaded_descent import projection
from execute_loaded_reorientation import MAX_SLIP_M, MAX_SLIP_RAD, deviation, hand_pose, relative
from gazebo_loaded_transfer import set_payload_center
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import BASE_Z_M
from run import serialize


def audit(args):
    run = args.run
    upstream = audit_reorientation(args)
    preflight = run/'live_descent_check'
    check_path = preflight/'result.json'
    check = read(check_path) if check_path.exists() else None
    dispatch = run/'gazebo_descent_goal.json'
    if not dispatch.exists():
        lift = audit_lift(run) if (run/'gazebo_lift_result.json').exists() else None
        return dict(status='descent_not_dispatched',reorientation_status=upstream['status'],
            lift_attitude=lift.get('attitude') if lift else None,
            lift_first_violation=lift.get('first_violation_context') if lift else None,
            lift_trace_sha256=lift.get('trace_sha256') if lift else None,
            preflight=check,errors=read(run/'result.json')['errors'],qualification=False,release_verified=False)
    plan = read(run/'plan.json')
    if (upstream['status']!='reorientation_verified'
            or upstream['arm_goals'] not in (6,)+(7,)*has_retreat(run,plan)+(8,)*has_home(run,plan)
            or upstream['hand_goals'] not in allowed_hand_goals(run,plan)):
        raise ValueError('descent followed an unverified reorientation or unexpected command')
    goal,trace,terminal = (read(run/f'gazebo_descent_{name}.json') for name in ('goal','trace','terminal'))
    spline = preflight/'0-spline.cdr'
    request = deserialize_message((preflight/'0.cdr').read_bytes(),Query.Request)
    joint_path = deserialize_message(spline.read_bytes(),JointTrajectory)
    suffix = run/'live_suffix_check'
    if (not check['admitted'] or not check['projection']['within_envelope']
            or check['commands'] or check['qualification']
            or check['retention_sha256']!=digest(run/'gazebo_reorientation_result.json')
            or check['source_request_sha256']!=digest(suffix/'13.cdr')
            or check['source_spline_sha256']!=digest(suffix/'13-spline.cdr')
            or check['log_sha256']!=digest(preflight/'descent.log')
            or check['scene_sha256']!=digest(preflight/'scene-1.cdr')
            or check['dynamics_and_collision']['spline_sha256']!=digest(spline)
            or goal['source_spline_sha256']!=digest(spline) or not goal['simulation_only']
            or goal['goal']['controller_names']!=['panda_arm_controller']
            or goal['goal']['trajectory']['joint_trajectory']!=message_to_ordereddict(joint_path)
            or goal['reference']!=relative(check['hand_pose'],check['object']['pose'])
            or terminal['reason']!=trace['reason']
            or not terminal['descent_commanded'] or terminal['release_commanded']):
        raise ValueError('descent preflight or dispatched path differs')
    source = message_to_ordereddict(deserialize_message((suffix/'13-spline.cdr').read_bytes(),JointTrajectory))
    archived_request = deserialize_message((suffix/'13.cdr').read_bytes(),Query.Request)
    physical = deepcopy(check['object']['pose'])
    physical['position']['z'] -= BASE_Z_M
    set_payload_center(archived_request.payload,check['hand_pose'],physical)
    archived_request.start_state = request.start_state
    projected = compose_pose(_pose(message_to_ordereddict(request.waypoints[0])),
                             _pose(message_to_ordereddict(request.payload.pose)),'world').as_dict()
    projected['position']['z'] += BASE_Z_M
    if request!=archived_request or projection(projected)!=check['projection']:
        raise ValueError('fresh payload transform or endpoint projection differs')
    correction = rebase_start(source,arm(request).tolist(),1.)
    expected,_ = serialize(JointTrajectory,source)
    if expected!=joint_path or correction!=check['joint_correction_rad']:
        raise ValueError('descent did not use the bounded start correction')
    row = dict(submitted_points=len(joint_path.points))
    log = (preflight/'descent.log').read_text()
    parse(log,{'0':row})
    witness, = [line.split() for line in log.splitlines() if line.startswith('DESCENT_FK ')]
    m,rad = (float(x) for x in witness[2:])
    if (not row['passed'] or any(check['dynamics_and_collision'][k]!=v for k,v in row.items())
            or not 0.<=m==check['dynamics_and_collision']['maximum_line_error_m']<=.001
            or not 0.<=rad==check['dynamics_and_collision']['maximum_attitude_error_rad']<=.01):
        raise ValueError('descent collision or path verdict does not replay')
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    if digest(Path(endpoint_fk.__file__))!=goal['fk_binary_sha256']:
        raise ValueError('descent kinematics binary differs')
    ref = goal['reference']
    shift,turn = deviation(ref,relative(hand_pose(fk,goal['dispatch_arm_rad']),goal['dispatch_pose']['pose']))
    if (shift>.002 or turn>.0174533 or goal['dispatch_bilateral_stamps']<3
            or max(abs(a-b) for a,b in zip(goal['dispatch_arm_rad'],joint_path.points[0].positions,strict=True))>.001):
        raise ValueError('descent dispatch readback differs from preflight')
    last_ros,last_pose = -1,0.
    exceeded = []
    for i,sample in enumerate(trace['rows']):
        pose = hand_pose(fk,sample['joints_rad'])
        distance,angle = deviation(ref,relative(pose,sample['object_pose']))
        if (not last_ros<=sample['elapsed_ns'] or not last_pose<sample['received_monotonic_s']
                or not aligned(sample,goal['dispatch_ns'],guarded=bool(plan.get('use_acquisition_guard')))
                or pose!=sample['hand_pose'] or (distance,angle)!=(sample['translation_m'],sample['angle_rad'])):
            raise ValueError('descent paired feedback does not replay')
        last_ros,last_pose = sample['elapsed_ns'],sample['received_monotonic_s']
        if distance>MAX_SLIP_M or angle>MAX_SLIP_RAD:
            exceeded.append(i)
    if exceeded!=([len(trace['rows'])-1] if trace['reason']=='relative_payload_slip' else []):
        raise ValueError('descent slip violation was not acted on immediately')
    validation = run/'gazebo_descent_validation.json'
    final = None
    if validation.exists():
        final = read(validation)
        path = run/'gazebo_descent_result.json'
        result = read(path)
        pose = hand_pose(fk,result['joints_rad'])
        slip = deviation(ref,relative(pose,result['object']['pose']))
        error = max(abs(a-b) for a,b in zip(result['joints_rad'],joint_path.points[-1].positions,strict=True))
        retained = error<=.001 and slip[0]<=MAX_SLIP_M and slip[1]<=MAX_SLIP_RAD and result['terminal_bilateral_stamps']>=3
        measured = projection(result['object']['pose'])
        dz = check['object']['pose']['position']['z']-result['object']['pose']['position']['z']
        if (terminal['status']!=4 or terminal['moveit_error']!=1 or terminal['reason']
                or result['hand_pose']!=pose or error!=result['endpoint_error_rad']
                or slip!=(result['terminal_slip_m'],result['terminal_slip_rad']) or result['verified']!=retained
                or final['result_sha256']!=digest(path) or final['released'] or result['release_commanded']
                or measured!=final['measured_projection'] or dz!=final['observed_drop_m']
                or final['verified']!=(retained and measured['within_envelope'] and .117<=dz<=.123)):
            raise ValueError('observed descent or retention cannot replay')
    return dict(status='descent_verified' if final and final['verified'] else 'descent_not_verified',
        reorientation_status=upstream['status'],arm_goals=upstream['arm_goals'],hand_goals=upstream['hand_goals'],
        samples=len(trace['rows']),peak_slip_m=max((r['translation_m'] for r in trace['rows']),default=None),
        peak_slip_rad=max((r['angle_rad'] for r in trace['rows']),default=None),
        preflight=check,terminal=terminal,validation=final,trace_sha256=digest(run/'gazebo_descent_trace.json'),
        release_verified=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('run','timed','timed-audit','fk-build','parameters','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args)
    atomic(args.output,report)
    print(report['status'])
