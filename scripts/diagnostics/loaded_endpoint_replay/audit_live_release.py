"""Regrade physical opening, supported settling, and strict retreat preview."""
import argparse
from math import dist
from pathlib import Path

from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

from audit_live_descent import audit as audit_descent
from audit_gazebo_closure import has_home, has_home_hand, has_retreat
from audit_overhead_reference import digest, read
from audit_transfer_attitude import audit as audit_transfer
from check_bounded_connection import parse
from check_fresh_suffix import positions, rebase_start
from check_measured_release import OPEN, STEPS, object_models, read_open
from execute_loaded_reorientation import deviation
from execute_loaded_release import observed_support, placement, world_request
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from run import serialize


def audit(args):
    run = args.run
    upstream = audit_descent(args)
    plan,result = (read(run/f'{f}.json') for f in ('plan','result'))
    if not plan.get('execute_loaded_release') or not result['strict_shutdown'] or result['qualification']:
        raise ValueError('expected isolated opted-in release run')
    route = run/'gazebo_release_goal.json'
    if not route.exists():
        transfer = audit_transfer(run) if (run/'gazebo_transfer_attitude_trace.json').exists() else {}
        details = run/'live_release_check/dispatch_admission.json'
        refusal = run/'live_closure_refusal.json'
        return dict(status='release_not_dispatched',descent_status=upstream['status'],
            transfer_status=transfer.get('status'),transfer_stop=transfer.get('terminal'),
            transfer_peak_rotation_rad=transfer.get('max_observed_rotation_rad'),
            release_dispatch_admission=read(details) if details.exists() else None,
            last_refusal=read(refusal)['reason'] if refusal.exists() else None,
            errors=result['errors'],retreat_commanded=False,qualification=False)
    if (upstream['status']!='descent_verified'
            or upstream['arm_goals'] not in (6,)+(7,)*has_retreat(run,plan)+(8,)*has_home(run,plan)):
        raise ValueError('release did not follow verified same-run descent')
    goal = read(route)
    directory = run/'live_release_check'
    checked = read(directory/'result.json')
    admission_file = directory/'dispatch_admission.json'
    admission = read(admission_file)
    final_admission = admission['samples'][-1]
    opening = goal['goal']['trajectory']
    if (not checked['admitted'] or checked['commands'] or not goal['simulation_only']
            or goal['preflight_sha256']!=digest(directory/'result.json')
            or goal['dispatch_admission_sha256']!=digest(admission_file)
            or not admission['admitted'] or not final_admission['admitted']
            or final_admission['ros_ns']!=goal['dispatch_ns']
            or not 0.<=final_admission['pose_age_s']<=.15
            or final_admission['bilateral_stamps']<3 or not final_admission['server_ready']
            or goal['archive_sha256']!=digest(args.release_audit)
            or checked['log_sha256']!=digest(directory/'opening.log')
            or checked['scene_sha256']!=digest(directory/'scene-1.cdr')
            or opening['joint_names']!=JOINTS or len(opening['points'])!=2
            or opening['points'][0]['positions']!=[goal['dispatch_joints'][j] for j in JOINTS]
            or opening['points'][1]['positions']!=[OPEN,OPEN]
            or [p['time_from_start'] for p in opening['points']]!=[
                dict(sec=0,nanosec=100_000_000),dict(sec=2,nanosec=100_000_000)]):
        raise ValueError('opening goal differs from fresh check')
    shift,angle = deviation(goal['checked_object']['pose'],goal['object_before']['pose'])
    if (shift>.0005 or angle>.008727 or max(abs(goal['checked_joints'][j]-goal['dispatch_joints'][j])
            for j in (*ARM,*JOINTS))>.0005 or goal['checked_object']['received_monotonic_s']>=
            goal['object_before']['received_monotonic_s']):
        raise ValueError('release feedback changed after its check')
    order = [str(i*100+j) for i in range(3) for j in range(STEPS+1)]
    rows = read_open((directory/'opening.log').read_text(),order)
    template = deserialize_message((run/'live_descent_check/0.cdr').read_bytes(),Query.Request)
    start = template.start_state
    js = start.joint_state
    js.position = [goal['checked_joints'][j] for j in js.name]
    for i,model in enumerate(object_models(goal['checked_object']['pose']).values()):
        first = deserialize_message((directory/f'{i*100}.cdr').read_bytes(),Query.Request)
        expected = world_request(template,start,
            message_to_ordereddict(first.waypoints[0]),model)
        for step in range(STEPS+1):
            index = str(i*100+step)
            for finger in JOINTS:
                x = goal['checked_joints'][finger]
                expected.start_state.joint_state.position[js.name.index(finger)] = x+(OPEN-x)*step/STEPS
            file = directory/f'{index}.cdr'
            if (digest(file)!=checked['requests_sha256'][index]
                    or deserialize_message(file.read_bytes(),Query.Request)!=expected):
                raise ValueError('opening sweep changed its scene pose or command state')
    if (rows!=checked['rows'] or any(r['unexpected_collision'] for r in rows.values())
            or any(rows[str(i*100+STEPS)]['strict_collision'] for i in range(3))):
        raise ValueError('opening sweep verdict differs')
    outcome = run/'gazebo_release_result.json'
    if not outcome.exists():
        return dict(status='release_not_verified',descent_status=upstream['status'],errors=result['errors'],
            goal_sha256=digest(route),hand_goals=upstream['hand_goals'],retreat_commanded=False,qualification=False)
    data = read(outcome)
    samples = data['rows']
    if (len(samples)!=5 or upstream['hand_goals'] not in (2,)+(3,)*has_home_hand(run,plan)
            or data['retreat_commanded'] or data['qualification']):
        raise ValueError('release sample or action inventory differs')
    last = goal['object_before']['received_monotonic_s']
    for row in samples:
        contact = row['contacts']
        if (not last<row['object']['received_monotonic_s']
                or not goal['dispatch_ns']<row['joint_stamp_ns']<=row['observed_ns']
                or row['observed_ns']-row['joint_stamp_ns']>500_000_000
                or any(not goal['dispatch_ns']<x['stamp_ns']<=row['observed_ns']
                       or row['observed_ns']-x['stamp_ns']>200_000_000 for x in contact)
                or observed_support(contact)!=(row['table_stamps'],row['finger_contact_samples'])
                or any(abs(row['joints'][j]-OPEN)>.004 for j in JOINTS)):
            raise ValueError('post-release support, timestamp or hand feedback differs')
        last = row['object']['received_monotonic_s']
    delta = max(dist(positions(samples[0]['object']['pose']),positions(r['object']['pose'])) for r in samples)
    turn = max(rotation_distance(samples[0]['object']['pose'],r['object']['pose']) for r in samples)
    drift = max(abs(row['joints'][j]-goal['dispatch_joints'][j]) for row in samples for j in ARM)
    pose = placement(samples[-1]['object']['pose'])
    verified = (data['action_status']==4 and data['controller_error']==0 and delta<=.0008
                and turn<=.0174533 and drift<=.001
                and all(r['table_stamps']>=3 and not r['finger_contact_samples'] for r in samples)
                and all(placement(row['object']['pose'])['settled_geometry_passed'] for row in samples))
    if (delta,turn,drift,pose,verified)!=(data['max_drift_m'],data['max_drift_rad'],data['arm_drift_rad'],
            data['endpoint'],data['verified']):
        raise ValueError('settled position or release verdict does not replay')
    timing = run/'live_retreat_preview'
    preview = None
    if (timing/'result.json').exists():
        preview = read(timing/'result.json')
        trajectory = timing/'0-spline.cdr'
        log = timing/'retreat.log'
        reply = preview['trajectory']
        planned = args.archive/'timed-upright_on_table'/'1-spline.cdr'
        source = read(args.release_audit)
        source_spline = source['models']['upright_on_table']['retreat_timing']['1']['spline_sha256']
        jt = deserialize_message(trajectory.read_bytes(),JointTrajectory)
        replay_req = deserialize_message((timing/'0.cdr').read_bytes(),Query.Request)
        replay_state = replay_req.start_state.joint_state
        measured = samples[-1]
        reconstruct = world_request(template,replay_req.start_state,
            message_to_ordereddict(replay_req.waypoints[0]),object_models(measured['object']['pose'])['held'])
        release_scene,retreat_scene = (deserialize_message((folder/'scene-1.cdr').read_bytes(),PlanningScene)
                                      for folder in (directory,timing))
        fields = ('world','allowed_collision_matrix','link_padding','link_scale','fixed_frame_transforms')
        if (reconstruct!=replay_req or dict(zip(replay_state.name,replay_state.position,strict=True))!=measured['joints']
                or any(getattr(release_scene,k)!=getattr(retreat_scene,k) for k in fields)):
            raise ValueError('retreat preview is not based on the settled object and original scene')
        original = message_to_ordereddict(deserialize_message(planned.read_bytes(),JointTrajectory))
        rebase = rebase_start(original,[samples[-1]['joints'][j] for j in ARM],1.)
        expected,_ = serialize(JointTrajectory,original)
        grade = dict(submitted_points=len(jt.points))
        parse(log.read_text(),{'0':grade})
        if (not verified or preview['commands'] or preview['qualification']
                or preview['release_result_sha256']!=digest(outcome) or preview['log_sha256']!=digest(log)
                or digest(planned)!=source_spline or expected!=jt
                or preview['rebased_joint_delta_rad']!=rebase or reply['spline_sha256']!=digest(trajectory)
                or any(reply[k]!=v for k,v in grade.items()) or preview['admitted']!=(
                        grade['passed'] and grade['sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE)):
            raise ValueError('measured retreat preview differs')
    return dict(status='release_verified' if verified else 'release_not_verified',descent_status=upstream['status'],
        placement=pose,max_drift_m=delta,max_drift_rad=turn,arm_drift_rad=drift,
        table_stamps=[row['table_stamps'] for row in samples],
        finger_contact_samples=[row['finger_contact_samples'] for row in samples],
        action_status=data['action_status'],controller_error=data['controller_error'],retreat_preview=preview,
        release_sha256=digest(outcome),errors=result['errors'],retreat_commanded=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('run','timed','timed-audit','fk-build','parameters','release-audit','archive','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args)
    atomic(args.output,report)
    print(report['status'])
