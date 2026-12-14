"""Monitored retreat and opt-in Home return from a supported object."""
from math import isfinite
import time

import rclpy
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from check_bounded_connection import parse, stamp
from check_corrected_contact import checker
from check_live_transit import await_future
from check_measured_release import object_models
from check_timed_splice import sample_path, write_case
from execute_live_transit import scene, scene_authority, service
from execute_loaded_release import observed_support, placement, stopped_open, world_request
from execute_loaded_reorientation import deviation, hand_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import HOME
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE


MAX_OBJECT_MOVE = .0008
MAX_OBJECT_ROTATION = .0174533
MAX_OBSERVATION_GAP_S = .35


def evidence_reason(reference,reading,contact):
    distance,angle = deviation(reference,reading)
    if contact:
        return 'finger_contact_after_release'
    if not all(isfinite(x) for x in (distance,angle)) or distance>MAX_OBJECT_MOVE or angle>MAX_OBJECT_ROTATION:
        return 'placed_object_moved'
    return None


def execute(out,probe,installed,observe_target,final,fk,args):
    after = guarded_clearance_motion(out,probe,installed,observe_target,final,'retreat',out/'live_retreat_preview')
    if after and after['verified']:
        admitted = preview_home(out,probe,installed,after['object'],fk,args,after['joints'])
        if admitted and probe.latest.get('execute_loaded_home'):
            home = guarded_clearance_motion(out,probe,installed,observe_target,final,'home',out/'live_home_preview')
            if home and home['verified']:
                from execute_home_hand import restore
                restore(out,probe,installed,observe_target,home,final['object']['pose'],fk,args)


def open_start_admission(out,probe,observe_target,reference,expected,*,stage,tolerance):
    node = probe.node
    samples = []
    deadline = time.monotonic()+.75
    for _ in range(6):
        before = observe_target(time.monotonic())
        fresh,ns = stopped_open(probe)
        now = node.get_clock().now().nanoseconds
        support = probe.recent_contacts(now)
        table,fingers = observed_support(support)
        delta,turn = deviation(reference,before['pose'])
        drift = max(abs(fresh[j]-x) for j,x in expected.items())
        age = time.monotonic()-before['received_monotonic_s']
        changed = evidence_reason(reference,before['pose'],fingers)
        admitted = table>=3 and changed is None and 0.<=age<=.15 and drift<=tolerance
        samples.append(dict(clock_ns=now,table_stamps=table,finger_contacts=fingers,
            object_shift_m=delta,object_rotation_rad=turn,joint_drift=drift,pose_age_s=age,admitted=admitted))
        if admitted or changed or drift>tolerance or time.monotonic()>=deadline:
            break
    atomic(out/f'gazebo_{stage}_dispatch_admission.json',dict(samples=samples,admitted=admitted))
    if not admitted:
        raise ValueError(f'settled object or stopped arm changed before {stage}')
    return before,fresh,ns,now,support


def guarded_clearance_motion(out,probe,installed,observe_target,final,stage,timing,*,op=None,budget=None,wall_deadline=None):
    node = probe.node
    prefix = f'gazebo_{stage}'
    home = stage=='home'
    path = timing/'0-spline.cdr'
    jt = deserialize_message(path.read_bytes(),JointTrajectory)
    if op is not None:
        chk=read(timing/'result.json')
        if not chk['passed'] or chk['spline_sha256']!=digest(path):
            raise ValueError('strict released command is not bound to clearance verdict')
    reference = final['object']['pose']
    action = ActionClient(node,ExecuteTrajectory,'/execute_trajectory')
    handle = future = None
    rows = []
    reason = None
    try:
        if not action.wait_for_server(timeout_sec=.25) or scene_authority(scene(node))!=scene_authority(installed):
            raise ValueError('retreat controller or scene differs')
        before,fresh,ns,now,contacts = open_start_admission(out,probe,observe_target,reference,
            dict(zip(ARM,jt.points[0].positions,strict=True)),stage=stage,tolerance=.001)
        goal = ExecuteTrajectory.Goal(controller_names=['panda_arm_controller'])
        goal.trajectory.joint_trajectory = jt
        atomic(out/f'{prefix}_goal.json',dict(goal=message_to_ordereddict(goal),
            source_sha256=digest(path),preview_sha256=digest(timing/'result.json'),
            simulation_only=True,dispatch_ns=now,dispatch_joint_stamp_ns=ns,
            dispatch_joints=fresh,object_reference=reference,dispatch_observation=before,
            dispatch_contacts=contacts))
        if op is not None:
            clock=node.get_clock().now().nanoseconds;support=probe.recent_contacts(clock)
            tbl,fin=observed_support(support)
            qcheck,js_ns=stopped_open(probe)
            if (scene_authority(scene(node))!=scene_authority(installed) or tbl<3 or fin or
                    time.monotonic()-before['received_monotonic_s']>.15 or
                    max(abs(qcheck[j]-v) for j,v in zip(ARM,jt.points[0].positions,strict=True))>.0005):
                raise ValueError('released start, object or support changed during admission write')
            op.update(issued_monotonic_s=time.monotonic(),compute_at_send_s=budget(),sent=True)
        handle = await_future(node,action.send_goal_async(goal),3.)
        if not handle.accepted:
            raise ValueError('retreat action rejected')
        future = handle.get_result_async()
        if op is not None:op['wait_started_monotonic_s']=time.monotonic()
        last_support = last_fresh = time.monotonic()
        deadline = last_fresh+(90. if home else 40.)
        if wall_deadline is not None:deadline=min(deadline,wall_deadline)
        last_pose = before['received_monotonic_s']
        while True:
            rclpy.spin_once(node,timeout_sec=.02)
            t = time.monotonic()
            clock = node.get_clock().now().nanoseconds
            contact = [r for r in probe.recent_contacts(clock) if r['stamp_ns']>now]
            table,fingers = observed_support(contact)
            if table:
                last_support = t
            pose,receipt = probe.latest.get('gazebo_pose',(None,0.))
            if pose is not None and last_pose<receipt<=t and t-receipt<=.2:
                last_pose,last_fresh = receipt,t
                snapshot = message_to_ordereddict(pose)
                delta,angle = deviation(reference,snapshot)
                reason = evidence_reason(reference,snapshot,fingers)
                rows.append(dict(pose=snapshot,receipt=receipt,elapsed_ns=clock-now,
                                 translation_m=delta,rotation_rad=angle,table=table,fingers=fingers))
            reason = reason or ('finger_contact_after_release' if fingers else
                'object_feedback_timeout' if t-last_fresh>MAX_OBSERVATION_GAP_S else
                'table_support_timeout' if t-last_support>MAX_OBSERVATION_GAP_S else
                'trace_capacity' if len(rows)>=1500 else 'retreat_wall_deadline' if t>=deadline else None)
            if reason or future.done():
                break
        if op is not None and future.done():op['terminal_monotonic_s']=time.monotonic()
        stop = handle.cancel_goal_async() if reason and not future.done() else None
        atomic(out/f'{prefix}_trace.json',dict(rows=rows,reason=reason,qualification=False))
        ack = await_future(node,stop,3.) if stop else None
        result = await_future(node,future,5.)
        atomic(out/f'{prefix}_terminal.json',dict(status=result.status,error=result.result.error_code.val,
            reason=reason,cancel_acknowledged=bool(ack and ack.goals_canceling),home_commanded=home))
    finally:
        if handle is not None and handle.accepted and future is not None and not future.done():
            await_future(node,handle.cancel_goal_async(),3.)
        action.destroy()
    if reason or not rows or result.status!=4 or result.result.error_code.val!=1:
        return
    after = observe_target(time.monotonic())
    q,ns = stopped_open(probe)
    clock = node.get_clock().now().nanoseconds
    contacts = [r for r in probe.recent_contacts(clock) if r['stamp_ns']>now]
    table,fingers = observed_support(contacts)
    error = max(abs(q[j]-x) for j,x in zip(ARM,jt.points[-1].positions,strict=True))
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('scene changed during retreat')
    pos = placement(after['pose'])
    verified = (error<=.001 and table>=3 and not evidence_reason(reference,after['pose'],fingers)
                and pos['settled_geometry_passed'])
    if home:
        verified = verified and max(abs(q[j]-x) for j,x in zip(ARM,HOME[:7],strict=True))<=.0005
    outcome = dict(verified=verified,object=after,joints=q,joint_stamp_ns=ns,
        observed_ns=clock,endpoint_error_rad=error,contacts=contacts,placement=pos,home_commanded=home,
        qualification=False)
    atomic(out/f'{prefix}_result.json',outcome)
    if op is not None:op.update(verified=verified,compute_s=budget())
    return outcome


def preview_home(out,probe,installed,object_after,fk,args,q):
    from scipy.interpolate import BPoly

    directory = out/'live_home_preview'
    directory.mkdir()
    req = deserialize_message((out/'live_retreat_preview/0.cdr').read_bytes(),Query.Request)
    state = req.start_state
    state.joint_state.position = [q[j] for j in state.joint_state.name]
    tool = hand_pose(fk,[q[j] for j in ARM])
    req = world_request(req,state,tool,object_models(object_after['pose'])['held'])
    req.mode = Query.Request.PLAN
    req.waypoints = []
    req.velocity_scaling = req.acceleration_scaling = .05
    plan = req.motion_plan_request
    plan.group_name,plan.planner_id = 'panda_arm','RRTConnectkConfigDefault'
    plan.num_planning_attempts,plan.allowed_planning_time = 1,3.
    plan.goal_constraints = [Constraints(joint_constraints=[JointConstraint(
        joint_name=j,position=target,tolerance_above=.0002,tolerance_below=.0002,weight=1.)
        for j,target in zip(ARM,HOME[:7],strict=True)])]
    atomic(directory/'plan_request.json',message_to_ordereddict(req))
    reply = service(probe.node,Query,'/evaluate_payload_prediction',req,8.)
    atomic(directory/'plan_reply.json',message_to_ordereddict(reply))
    audit = None
    if reply.valid and reply.fraction==1. and reply.error_code.val==1:
        raw = message_to_ordereddict(reply.trajectory.joint_trajectory)
        points = raw['points']
        original = stamp(points[-1])/1e9
        if raw['joint_names']==list(ARM) and original<=28.:
            curve = BPoly.from_derivatives([stamp(p)/1e9 for p in points],
                [[p[k] for k in ('positions','velocities','accelerations')] for p in points])
            path = sample_path(curve,30.,1.,original,ARM,points[0]['positions'],points[-1]['positions'])
            req.mode = Query.Request.IK
            (directory/'scene-1.cdr').write_bytes(bytes(serialize_message(installed)))
            audit = write_case(directory,'0',bytes(serialize_message(req)),path)
            log = checker(args.checker.resolve(),args.parameters.resolve(),directory,['0 1'],
                           '--release-spline','home')
            parse(log,{'0':audit})
            audit['log_sha256'] = digest(directory/'home.log')
            audit['home_joint_error_rad'] = max(abs(a-b) for a,b in zip(points[-1]['positions'],HOME[:7],strict=True))
    if scene_authority(scene(probe.node))!=scene_authority(installed):
        raise ValueError('private Home preview modified scene')
    admitted = bool(audit and audit['passed'] and audit['sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE
                    and audit['home_joint_error_rad']<=.0005)
    atomic(directory/'result.json',dict(plan_valid=reply.valid,plan_fraction=reply.fraction,
        reason=reply.reason,timed_check=audit,admitted=admitted,home_joint_tolerance_rad=.0005,
        request_sha256=digest(directory/'plan_request.json'),reply_sha256=digest(directory/'plan_reply.json'),
        retreat_result_sha256=digest(out/'gazebo_retreat_result.json'),commands=False,qualification=False))
    return admitted
