"""One guarded Gazebo hand opening, then measured placement and offline retreat preview."""
from copy import deepcopy
from math import acos, dist
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rosidl_runtime_py.convert import message_to_ordereddict

from approach_rgbd_observation import stamp
from audit_overhead_reference import digest, read
from check_bounded_connection import parse
from check_corrected_contact import checker
from check_fresh_suffix import positions, rebase_start
from check_grasp_pitch import assign_pose
from check_live_transit import await_future
from check_measured_release import OPEN, STEPS, object_models, read_open
from check_timed_splice import write_case
from execute_live_transit import scene, scene_authority
from execute_loaded_descent import projection
from execute_loaded_reorientation import deviation, hand_pose
from gazebo_closure_probe import contact_fingers
from gazebo_probe_lift import await_stopped, bilateral
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import PoseSpec, Vector3, quaternion_from_euler, rotate_vector
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS, command, measured_feedback
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE


TABLE_PAIR = {'target_cube::target_link::collision','work_table::table_top::collision'}


def observed_support(rows):
    table = {row['stamp_ns'] for row in rows if any(
        {c['collision1']['name'],c['collision2']['name']}==TABLE_PAIR for c in row['contacts'])}
    return len(table),sum(bool(contact_fingers(row['contacts'])) for row in rows)


def placement(pose):
    status = projection(pose)
    upright = rotate_vector(Vector3(0.,0.,1.),_pose(pose).orientation).z
    tilt = acos(max(-1.,min(1.,upright)))
    return dict(status,tilt_rad=tilt,settled_geometry_passed=status['center_error_m']<=.002
        and abs(status['bottom_above_table_m'])<=.0015 and tilt<=.0523599)


def world_request(req,state,hand,pose):
    current = deepcopy(req)
    current.phase = 'RELEASED_CLEARANCE'
    current.start_state = state
    current.payload.header.frame_id = 'panda_link0'
    assign_pose(current.payload.pose,_pose(pose))
    assign_pose(current.payload.primitive_poses[0],
                PoseSpec('target_cube',Vector3(0.,0.,0.),quaternion_from_euler(0.,0.,0.)))
    assign_pose(current.waypoints[0],_pose(hand))
    return current


def preflight(out,req,state,hand,pose,full,args):
    directory = out/'live_release_check'
    directory.mkdir()
    (directory/'scene-1.cdr').write_bytes(bytes(serialize_message(full)))
    schedule,hashes = [],{}
    for i,(name,model) in enumerate(object_models(pose).items()):
        current = world_request(req,deepcopy(state),hand,model)
        js = current.start_state.joint_state
        fingers = [js.name.index(j) for j in JOINTS]
        start = [js.position[j] for j in fingers]
        for step in range(STEPS+1):
            index = str(i*100+step)
            for j,value in zip(fingers,start,strict=True):
                js.position[j] = value+(OPEN-value)*step/STEPS
            path = directory/f'{index}.cdr'
            path.write_bytes(bytes(serialize_message(current)))
            hashes[index] = digest(path)
            schedule.append(f'{index} 1')
    log = checker(args.checker.resolve(),args.parameters.resolve(),directory,schedule,'--release-state','opening')
    rows = read_open(log,list(hashes))
    admitted = not any(r['unexpected_collision'] for r in rows.values()) and all(
        not rows[str(i*100+STEPS)]['strict_collision'] for i in range(3))
    atomic(directory/'result.json',dict(admitted=admitted,rows=rows,requests_sha256=hashes,
        scene_sha256=digest(directory/'scene-1.cdr'),log_sha256=digest(directory/'opening.log'),
        commands=False,qualification=False))
    return directory,admitted


def stopped_open(probe):
    node = probe.node
    msg,receipt = probe.latest['joint_observation']
    status = measured_feedback(msg,node.get_clock().now().nanoseconds/1e9,time.monotonic()-receipt)
    q = dict(zip(status['joint_names'],status['positions'],strict=True))
    if any(abs(q[name]-OPEN)>.004 for name in JOINTS):
        raise ValueError('open fingers did not reach their endpoint')
    return q,stamp(msg)


def execute(out,probe,installed,observe_target,prior,fk,args,setup):
    archive,audit = setup
    evidence = read(audit)
    model = evidence['models']['upright_on_table']
    planned = archive/'timed-upright_on_table'/'1-spline.cdr'
    if (evidence['source_result_sha256']!=digest(archive/'result.json') or evidence['commands']
            or evidence['physical_release_verified'] or evidence['checker_sha256']!=digest(args.checker)
            or not model['retreat_timing']['1']['retreat_clearance_passed']
            or model['retreat_timing']['1']['spline_sha256']!=digest(planned)):
        raise ValueError('release requires audited strict retreat evidence')
    node = probe.node
    initial = observe_target(time.monotonic())
    state,q = await_stopped(node,probe.latest)
    hand = hand_pose(fk,[q[j] for j in ARM])
    if max(deviation(prior['hand_pose'],hand))>.001 or max(deviation(prior['object']['pose'],initial['pose']))>.001:
        raise ValueError('measured placement moved after descent')
    full = scene(node)
    if scene_authority(full)!=scene_authority(installed):
        raise ValueError('release scene authority differs')
    req = deserialize_message((out/'live_descent_check/0.cdr').read_bytes(),Query.Request)
    directory,passed = preflight(out,req,state,hand,initial['pose'],full,args)
    if not passed:
        raise ValueError('same-run strict release opening refused')
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('release scene changed after opening preflight')
    final=open_and_settle(out,probe,installed,observe_target,initial,q,directory,audit)
    if final is None:return
    preview_retreat_after_release(out,probe,installed,observe_target,final,fk,args,req,state,planned)


def open_and_settle(out,probe,installed,observe_target,initial,q,directory,audit,*,op=None,budget=None,wall_deadline=None):
    node=probe.node
    admission = []
    deadline = time.monotonic()+.75
    for _ in range(6):
        before = observe_target(time.monotonic())
        _,fresh = await_stopped(node,probe.latest)
        now = node.get_clock().now().nanoseconds
        shift,angle = deviation(initial['pose'],before['pose'])
        drift = max(abs(fresh[j]-q[j]) for j in q)
        age = time.monotonic()-before['received_monotonic_s']
        contact = bilateral(probe,now,probe.floor)
        server = probe.client.server_is_ready()
        admitted = (shift<=.0005 and angle<=.008727 and drift<=.0005
                    and 0.<=age<=.15 and contact>=3 and server)
        admission.append(dict(ros_ns=now,translation_m=shift,rotation_rad=angle,joint_drift_rad=drift,
            pose_age_s=age,bilateral_stamps=contact,server_ready=server,admitted=admitted))
        if admitted or shift>.0005 or angle>.008727 or drift>.0005 or time.monotonic()>=deadline:
            break
    atomic(directory/'dispatch_admission.json',dict(samples=admission,admitted=admitted))
    if not admitted:
        raise ValueError('placement changed after release preflight')
    spec = command([fresh[name] for name in JOINTS],OPEN)
    goal = FollowJointTrajectory.Goal(goal_time_tolerance=Duration(sec=4))
    goal.trajectory.joint_names = JOINTS
    for item in spec['points']:
        goal.trajectory.points.append(JointTrajectoryPoint(positions=item['positions'],
            time_from_start=Duration(sec=int(item['time_from_start_s']),nanosec=100_000_000)))
    for key in ('path_tolerance','goal_tolerance'):
        setattr(goal,key,[JointTolerance(**r) for r in spec[key]])
    atomic(out/'gazebo_release_goal.json',dict(goal=message_to_ordereddict(goal),dispatch_ns=now,
        preflight_sha256=digest(directory/'result.json'),archive_sha256=digest(audit),
        dispatch_admission_sha256=digest(directory/'dispatch_admission.json'),
        object_before=before,checked_object=initial,checked_joints=q,dispatch_joints=fresh,simulation_only=True))
    if op is not None:
        if (scene_authority(scene(node))!=scene_authority(installed) or
                time.monotonic()-before['received_monotonic_s']>.15 or bilateral(probe,node.get_clock().now().nanoseconds,probe.floor)<3):
            raise ValueError('release world, contact or pose changed during admission write')
        op.update(compute_at_send_s=budget(),sent=True,issued_monotonic_s=time.monotonic())
    handle = await_future(node,probe.client.send_goal_async(goal),3.)
    if not handle.accepted:
        raise ValueError('release hand goal rejected')
    pending = handle.get_result_async()
    try:
        if op is not None:op['wait_started_monotonic_s']=time.monotonic()
        timeout=15. if wall_deadline is None else min(15.,max(0.,wall_deadline-time.monotonic()))
        response = await_future(node,pending,timeout)
        if op is not None:op['terminal_monotonic_s']=time.monotonic()
    finally:
        if not pending.done():
            await_future(node,handle.cancel_goal_async(),3.)
    rows = []
    for _ in range(5):
        reading = observe_target(time.monotonic())
        clock = node.get_clock().now().nanoseconds
        feedback,stamp_ns = stopped_open(probe)
        contacts = [r for r in probe.recent_contacts(clock) if r['stamp_ns']>now]
        table,fingers = observed_support(contacts)
        rows.append(dict(object=reading,joints=feedback,joint_stamp_ns=stamp_ns,observed_ns=clock,
                         table_stamps=table,finger_contact_samples=fingers,contacts=contacts))
        until = time.monotonic()+.18
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.02)
    peak_motion = max(dist(positions(rows[0]['object']['pose']),positions(row['object']['pose'])) for row in rows)
    peak_rotation = max(rotation_distance(rows[0]['object']['pose'],row['object']['pose']) for row in rows)
    arm_drift = max(abs(row['joints'][j]-fresh[j]) for row in rows for j in ARM)
    endpoint = placement(rows[-1]['object']['pose'])
    verified = (response.status==4 and response.result.error_code==0 and peak_motion<=.0008
        and peak_rotation<=.0174533 and arm_drift<=.001
        and all(r['table_stamps']>=3 and not r['finger_contact_samples'] for r in rows)
        and all(placement(r['object']['pose'])['settled_geometry_passed'] for r in rows))
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('scene changed during release')
    atomic(out/'gazebo_release_result.json',dict(verified=verified,rows=rows,action_status=response.status,
        controller_error=response.result.error_code,endpoint=endpoint,max_drift_m=peak_motion,
        max_drift_rad=peak_rotation,arm_drift_rad=arm_drift,retreat_commanded=False,qualification=False))
    if op is not None:op.update(verified=verified,compute_s=budget())
    return rows[-1] if verified else None


def preview_retreat_after_release(out,probe,installed,observe_target,final,fk,args,req,state,planned):
    pose = object_models(final['object']['pose'])['held']
    js = state.joint_state
    js.position = [final['joints'][j] for j in js.name]
    tool = hand_pose(fk,[final['joints'][j] for j in ARM])
    actual = world_request(req,state,tool,pose)
    timing = out/'live_retreat_preview'
    timing.mkdir()
    (timing/'scene-1.cdr').write_bytes(bytes(serialize_message(installed)))
    path = message_to_ordereddict(deserialize_message(planned.read_bytes(),JointTrajectory))
    correction = rebase_start(path,[final['joints'][j] for j in ARM],1.)
    row = write_case(timing,'0',bytes(serialize_message(actual)),path)
    log = checker(args.checker.resolve(),args.parameters.resolve(),timing,['0 1'],'--release-spline','retreat')
    parse(log,{'0':row})
    admitted = row['passed'] and row['sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE
    atomic(timing/'result.json',dict(trajectory=row,rebased_joint_delta_rad=correction,
        admitted=admitted,
        release_result_sha256=digest(out/'gazebo_release_result.json'),
        log_sha256=digest(timing/'retreat.log'),commands=False,qualification=False))
    if admitted and probe.latest.get('execute_loaded_retreat'):
        from execute_loaded_retreat import execute as retreat
        retreat(out,probe,installed,observe_target,final,fk,args)
