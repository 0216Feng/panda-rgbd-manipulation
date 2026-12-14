"""One loaded Gazebo transfer to a high pre-place; no release or global attachment."""
from copy import deepcopy
from math import dist, isfinite
import time

import rclpy
from moveit_msgs.action import ExecuteTrajectory
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.action import ActionClient
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from check_live_transit import await_future
from execute_live_transit import scene, scene_authority, service
from gazebo_probe_lift import FINGERS, bilateral, contact_fingers, stopped
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3, compose_pose, relative_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from plan_corrected_reference import fk_pose, position


TRANSFER_MAX_DURATION_NS = 30_000_000_000
TRANSFER_MAX_ROTATION_RAD = .08727
GENTLE_TRANSFER_ACCELERATION = .02


def transfer_matches(hand_delta, object_delta, endpoint_error, angle, contact_samples):
    return (all(isfinite(v) for v in (*hand_delta,*object_delta,endpoint_error,angle))
            and dist(hand_delta[:2],[0.,0.])>=.25
            and 0<=endpoint_error<=.002 and dist(hand_delta,object_delta)<=.008
            and 0<=angle<=TRANSFER_MAX_ROTATION_RAD and contact_samples>=3)


def attitude_sample(reference, pose, receipt, elapsed_ns):
    if not all(isfinite(pose['orientation'][axis]) for axis in 'xyzw'):
        raise ValueError('nonfinite target attitude')
    angle = rotation_distance(reference,pose)
    if not isfinite(angle):
        raise ValueError('nonfinite target attitude')
    return dict(pose=pose,received_monotonic_s=receipt,elapsed_ros_ns=elapsed_ns,
                rotation_rad=angle,limit_exceeded=angle>TRANSFER_MAX_ROTATION_RAD)


def set_payload_center(payload,start_pose,physical):
    body = relative_pose(_pose(start_pose),_pose(physical),'panda_hand').as_dict()
    set_message_fields(payload.pose,{k:body[k] for k in ('position','orientation')})
    # The measured transform is to the composed box center, not to its object wrapper.
    identity = PoseSpec('panda_hand',Vector3(0.,0.,0.),Quaternion(0.,0.,0.,1.)).as_dict()
    if len(payload.primitive_poses)!=1:
        raise ValueError('transfer requires one box primitive')
    set_message_fields(payload.primitive_poses[0],
                       {k:identity[k] for k in ('position','orientation')})
    reconstructed = compose_pose(_pose(start_pose),_pose(body),'panda_link0').as_dict()
    if (dist(reconstructed['position'].values(),physical['position'].values())>1e-8
            or rotation_distance(reconstructed,physical)>1e-7):
        raise ValueError('measured payload center does not round-trip')


def route_options(start, physical, place_center, *, extended=False):
    high = deepcopy(start)
    high.position.z += .15
    end = deepcopy(high)
    end.position.x += place_center[0]-physical['position']['x']
    end.position.y += place_center[1]-physical['position']['y']
    yield 'straight',[high,end]
    # Keep the proven high endpoint; omit the square detour's perpendicular legs.
    for x in (.60,.65,.70):
        raised,entry,exit_,above_place = map(deepcopy,(high,high,end,end))
        for p in (raised,entry,exit_,above_place):
            p.position.z = start.position.z+.21
        entry.position.x = exit_.position.x = x
        entry.position.y -= .07
        exit_.position.y += .07
        yield f'beveled_outer_{x:.2f}',[raised,entry,exit_,above_place]
    for x in ((.65,.60,.70) if extended else (.65,)):
        outer,across = deepcopy(high),deepcopy(end)
        outer.position.x = across.position.x = x
        yield f'outer_{x:.2f}',[high,outer,across,end]
    if extended:
        for rise in (.21,.24):
            raised,far_side,far_end,above_place = map(deepcopy,(high,high,end,end))
            for p in (raised,far_side,far_end,above_place):
                p.position.z = start.position.z+rise
            far_side.position.x = far_end.position.x = .65
            yield f'raised_outer_{rise:.2f}',[raised,far_side,far_end,above_place]


def transfer_duration(path):
    stamps = [p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in path.points]
    if (len(path.joint_names)!=7 or set(path.joint_names)!=set(ARM) or not 2<=len(stamps)<=1024
            or stamps[0]<0 or any(b<=a for a,b in zip(stamps,stamps[1:]))
            or any(len(p.positions)!=7 or not all(isfinite(x) for x in p.positions) for p in path.points)
            or any(dist(a.positions,b.positions)>.06 for a,b in zip(path.points,path.points[1:]))):
        return None
    return stamps[-1]


def predict_routes(node,out,prediction,start,physical,place_center,*,extended=False):
    attempts = []
    for index,(name,waypoints) in enumerate(route_options(start,physical,place_center,extended=extended)):
        prediction.waypoints = waypoints
        atomic(out/f'gazebo_transfer_attempt_{index}_request.json',message_to_ordereddict(prediction))
        reply = service(node,Query,'/evaluate_payload_prediction',prediction,8.)
        atomic(out/f'gazebo_transfer_attempt_{index}_reply.json',message_to_ordereddict(reply))
        attempts.append(dict(route=name,fraction=reply.fraction,valid=reply.valid,
            reason=reply.reason,stage=reply.failure_stage,
            collision=[reply.first_collision_body_a,reply.first_collision_body_b]))
        if reply.valid and reply.fraction==1. and reply.error_code.val==1:
            duration = transfer_duration(reply.trajectory.joint_trajectory)
            within_cap = duration is not None and duration<=TRANSFER_MAX_DURATION_NS
            attempts[-1].update(duration_ns=duration,dispatch_eligible=within_cap)
            if within_cap:
                return reply,waypoints[-1],attempts
    return None,None,attempts


def run_transfer(out,probe,installed,observe_target,prediction,place_center):
    node = probe.node
    state,_ = stopped(node,probe.latest)
    start = fk_pose(node,state)
    before = observe_target(time.monotonic())
    start_pose = message_to_ordereddict(start)
    physical = deepcopy(before['pose'])
    physical['position']['z'] -= .72
    set_payload_center(prediction.payload,start_pose,physical)
    prediction.start_state = state
    prediction.phase = 'ATTACHED_TRANSFER'
    if probe.latest.get('gentle_transfer'):
        prediction.acceleration_scaling = GENTLE_TRANSFER_ACCELERATION
    reply,end,attempts = predict_routes(node,out,prediction,start,physical,place_center)
    if reply is None:
        reply = attempts[-1]
        raise ValueError(f"no dispatch-eligible loaded route; last fraction={reply['fraction']}, {reply['reason']}")
    atomic(out/'gazebo_transfer_request.json',message_to_ordereddict(prediction))
    atomic(out/'gazebo_transfer_reply.json',message_to_ordereddict(reply))
    path = reply.trajectory.joint_trajectory
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('global scene changed before transfer')
    action = ActionClient(node,ExecuteTrajectory,'/execute_trajectory')
    try:
        if not action.wait_for_server(timeout_sec=.25):
            raise ValueError('owned transfer action unavailable')
        current = observe_target(time.monotonic())
        _,q = stopped(node,probe.latest)
        now = node.get_clock().now().nanoseconds
        if (bilateral(probe,now,probe.floor)<3
                or dist(_pose(current['pose']).position.as_dict().values(),
                        _pose(before['pose']).position.as_dict().values())>.002
                or rotation_distance(before['pose'],current['pose'])>TRANSFER_MAX_ROTATION_RAD
                or any(abs(a-q[j])>.001 for a,j in zip(path.points[0].positions,path.joint_names,strict=True))):
            raise ValueError('loaded transfer start or contact changed')
        goal = ExecuteTrajectory.Goal(trajectory=reply.trajectory,controller_names=['panda_arm_controller'])
        atomic(out/'gazebo_transfer_goal.json',message_to_ordereddict(goal))
        dispatch_wall = time.monotonic()
        dispatch_ns = node.get_clock().now().nanoseconds
        handle = await_future(node,action.send_goal_async(goal),3.)
        if not handle.accepted:
            raise ValueError('owned transfer refused')
        future = handle.get_result_async()
        deadline = time.monotonic()+75.
        last_contact = time.monotonic()
        last_pose = dispatch_wall
        samples = []
        cancel = None
        trigger_joint = None
        while not future.done():
            rclpy.spin_once(node,timeout_sec=.04)
            t = time.monotonic()
            ns = node.get_clock().now().nanoseconds
            if bilateral(probe,ns,now):
                last_contact = t
            msg,receipt = probe.latest.get('gazebo_pose',(None,0.))
            reason = None
            if msg is not None and last_pose<receipt<=t and t-receipt<=.25:
                last_pose = receipt
                try:
                    sample = attitude_sample(before['pose'],message_to_ordereddict(msg),receipt,ns-dispatch_ns)
                except ValueError:
                    reason = 'invalid_target_attitude'
                else:
                    samples.append(sample)
                    sample['recent_bilateral_stamps'] = bilateral(probe,ns,now)
                if reason is None and sample['limit_exceeded']:
                    reason = 'object_rotation'
                    joint,joint_receipt = probe.latest.get('joint_observation',(None,0.))
                    if joint is not None and 0<=t-joint_receipt<=.25:
                        if len(joint.name)==len(joint.position) and all(isfinite(q) for q in joint.position):
                            trigger_joint = dict(name=list(joint.name),position=list(joint.position))
            reason = reason or ('trace_capacity' if len(samples)>=4096 else
                'target_feedback_timeout' if t-last_pose>.65 else
                'contact_timeout' if t-last_contact>.65 else
                'wall_deadline' if t>=deadline else None)
            if reason:
                cancel = dict(reason=reason,sample_index=len(samples)-1 if reason=='object_rotation' else None)
                break
        trace = dict(policy='transfer_attitude_watch_v1',pose_reference=before['pose'],
                     dispatch_wall_s=dispatch_wall,dispatch_ros_ns=dispatch_ns,
                     samples=samples,cancel=cancel,trigger_joint=trigger_joint)
        if cancel:
            pending_cancel = handle.cancel_goal_async()
            atomic(out/'gazebo_transfer_attitude_trace.json',trace)
            ack = await_future(node,pending_cancel,3.)
            reply_action = await_future(node,future,5.)
            atomic(out/'gazebo_transfer_stop.json',dict(controller_status=reply_action.status,
                moveit_error=reply_action.result.error_code.val,cancel_acknowledged=bool(ack.goals_canceling),
                release_commanded=False))
            raise ValueError(f'transfer stopped on {cancel["reason"]}')
        atomic(out/'gazebo_transfer_attitude_trace.json',trace)
        reply_action = future.result()
    finally:
        action.destroy()
    after = observe_target(time.monotonic())
    state,_ = stopped(node,probe.latest)
    reached = fk_pose(node,state)
    after_scene = scene(node)
    if scene_authority(after_scene)!=scene_authority(installed):
        raise ValueError('global scene ownership changed after transfer')
    hand = [b-a for a,b in zip(position(start),position(reached),strict=True)]
    obj = [after['pose']['position'][k]-before['pose']['position'][k] for k in 'xyz']
    observed = node.get_clock().now().nanoseconds
    contacts = [row for row in probe.recent_contacts(observed) if row['stamp_ns']>now]
    count = len({row['stamp_ns'] for row in contacts if contact_fingers(row['contacts'])==FINGERS})
    error = dist(position(reached),position(end))
    angle = rotation_distance(before['pose'],after['pose'])
    success = (reply_action.status==4 and reply_action.result.error_code.val==1
               and transfer_matches(hand,obj,error,angle,count))
    atomic(out/'gazebo_transfer_result.json',dict(verified=success,hand_start_m=position(start),
        hand_start_pose=start_pose,
        hand_end_m=position(reached),object_before=before,object_after=after,hand_delta_m=hand,
        object_delta_m=obj,endpoint_error_m=error,object_rotation_rad=angle,bilateral_samples=count,
        observed_ros_ns=observed,dispatch_ros_ns=now,contacts=contacts,
        controller_status=reply_action.status,moveit_error=reply_action.result.error_code.val,
        global_scene_after=message_to_ordereddict(after_scene),released=False,qualification=False))
    if success and probe.latest.get('capture_loaded_suffix'):
        from capture_loaded_suffix import capture
        evidence = capture(out,probe,after_scene,observe_target,after,reached)
        if probe.latest.get('live_suffix_setup'):
            from execute_loaded_reorientation import execute
            execute(out,probe,after_scene,observe_target,evidence,probe.latest['live_suffix_setup'])
