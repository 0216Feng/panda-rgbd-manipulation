"""One conditional 30 mm physics-only lift using private payload prediction."""
from copy import deepcopy
from math import dist, isfinite
import time

import rclpy
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import RobotState
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from approach_rgbd_observation import stamp
from check_live_transit import await_future
from execute_live_transit import scene, scene_authority, service
from gazebo_closure_probe import FINGERS, contact_fingers
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS
from plan_corrected_reference import fk_pose, position
from lift_motion_trace import LiftTrace, attitude_grade, summarize


LIFT_M = .030
GENTLE_LIFT_ACCELERATION = .015


def measure_lift(hand_delta, object_delta, bilateral):
    return (all(isfinite(x) for x in (*hand_delta,*object_delta))
            and .029<=hand_delta[2]<=.031 and dist(hand_delta[:2],[0.,0.])<=.001
            and object_delta[2]>=.015 and dist(hand_delta,object_delta)<=.005 and bilateral>=3)


class LiftFeedbackUnavailable(ValueError):
    """A sample has not arrived or is not fresh enough to evaluate."""


def stopped(node,latest):
    message,received = latest.get('joint_observation',(None,0.))
    now = node.get_clock().now().nanoseconds
    if (message is None or not 0<=now-stamp(message)<=250_000_000
            or not 0<=time.monotonic()-received<=.25 or len(set(message.name))!=9
            or set(message.name)!=set((*ARM,*JOINTS))):
        raise LiftFeedbackUnavailable('fresh lift joint feedback unavailable')
    q,v = (dict(zip(message.name,values,strict=True)) for values in (message.position,message.velocity))
    if (not all(isfinite(x) for x in (*q.values(),*v.values()))
            or any(abs(v[j])>.02 for j in q) or any(abs(q[j]-.024)>.004 for j in JOINTS)):
        raise ValueError('lift requires stable closed hand and stopped arm')
    state = RobotState(is_diff=True)
    state.joint_state.name = list(q)
    state.joint_state.position = list(q.values())
    return state,q


def await_stopped(node,latest,*,timeout=.6):
    deadline = time.monotonic()+timeout
    while True:
        try:
            return stopped(node,latest)
        except LiftFeedbackUnavailable:
            remaining = deadline-time.monotonic()
            if remaining<=0:
                raise
            rclpy.spin_once(node,timeout_sec=min(remaining,.04))


def bilateral(probe,now,floor):
    return len({row['stamp_ns'] for row in probe.recent_contacts(now)
                if row['stamp_ns']>floor and contact_fingers(row['contacts'])==FINGERS})


def run_lift(out,probe,installed,observe_target,target_before,*,place_center=None):
    node,latest = probe.node,probe.latest
    prediction = deserialize_message((out/'live_closure/0.cdr').read_bytes(),Query.Request)
    prediction.mode = Query.Request.CARTESIAN
    prediction.source_phase = 'READY_WORLD'
    prediction.phase = 'ATTACHED_LIFT'
    state,q = await_stopped(node,latest)
    start = fk_pose(node,state)
    end = deepcopy(start)
    end.position.z += LIFT_M
    prediction.waypoints = [end]
    prediction.start_state = state
    prediction.max_step = .001
    prediction.velocity_scaling = .03
    prediction.acceleration_scaling = GENTLE_LIFT_ACCELERATION if latest.get('gentle_lift') else .03
    atomic(out/'gazebo_lift_prediction_request.json',message_to_ordereddict(prediction))
    reply = service(node,Query,'/evaluate_payload_prediction',prediction,8.)
    atomic(out/'gazebo_lift_prediction_reply.json',message_to_ordereddict(reply))
    if not reply.valid or reply.fraction!=1. or reply.error_code.val!=1:
        raise ValueError(f'private lift prediction refused: {reply.reason}')
    path = reply.trajectory.joint_trajectory
    if (len(path.joint_names)!=7 or set(path.joint_names)!=set(ARM)
            or not 2<=len(path.points)<=256
            or any(len(p.positions)!=7 or not all(isfinite(x) for x in p.positions) for p in path.points)
            or sum(dist(a.positions,b.positions) for a,b in zip(path.points,path.points[1:]))>.3
            or any(dist(a.positions,b.positions)>.03 for a,b in zip(path.points,path.points[1:]))):
        raise ValueError('private lift has an unexpected joint inventory or length')
    offsets = [p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in path.points]
    if offsets[0]<0 or offsets[-1]>10e9 or any(b<=a for a,b in zip(offsets,offsets[1:])):
        raise ValueError('private lift duration differs from bounded probe')
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('global scene changed during private lift prediction')
    before = observe_target(time.monotonic())
    start_obj = [before['pose']['position'][axis] for axis in 'xyz']
    if dist(start_obj,[target_before['pose']['position'][axis] for axis in 'xyz'])>.002:
        raise ValueError('target moved before lift')
    action = ActionClient(node,ExecuteTrajectory,'/execute_trajectory')
    try:
        if not action.wait_for_server(timeout_sec=.25):
            raise ValueError('owned lift action unavailable')
        _,q = stopped(node,latest)
        if any(abs(a-q[j])>.001 for j,a in zip(path.joint_names,path.points[0].positions,strict=True)):
            raise ValueError('measured lift start no longer matches prediction')
        now = node.get_clock().now().nanoseconds
        if bilateral(probe,now,probe.floor)<3 or time.monotonic()-before['received_monotonic_s']>.25:
            raise ValueError('contact or object feedback expired before lift')
        goal = ExecuteTrajectory.Goal(trajectory=reply.trajectory,controller_names=['panda_arm_controller'])
        atomic(out/'gazebo_lift_goal.json',message_to_ordereddict(goal))
        trace = LiftTrace(probe,now)
        handle = await_future(node,action.send_goal_async(goal),3.)
        if not handle.accepted:
            raise ValueError('owned lift goal refused')
        future = handle.get_result_async()
        deadline = time.monotonic()+30.
        while not future.done() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.02)
            trace.sample()
        terminal_ns = node.get_clock().now().nanoseconds
        atomic(out/'gazebo_lift_motion_trace.json',dict(dispatch_ns=now,object_reference=before,
            terminal_ns=terminal_ns,samples=trace.rows,summary=summarize(trace.rows,before['pose']),
            qualification=False))
        if not future.done():
            await_future(node,handle.cancel_goal_async(),3.)
            raise ValueError('owned lift timed out')
        response = future.result()
    finally:
        action.destroy()
    after = observe_target(time.monotonic())
    endpoint_ns = node.get_clock().now().nanoseconds
    state,_ = stopped(node,latest)
    reached = fk_pose(node,state)
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('global scene ownership changed after probe lift')
    hand_delta = [b-a for a,b in zip(position(start),position(reached),strict=True)]
    object_delta = [after['pose']['position'][a]-before['pose']['position'][a] for a in 'xyz']
    observed = node.get_clock().now().nanoseconds
    recent = [row for row in probe.recent_contacts(observed) if row['stamp_ns']>now]
    count = len({row['stamp_ns'] for row in recent if contact_fingers(row['contacts'])==FINGERS})
    success = response.status==4 and response.result.error_code.val==1 and measure_lift(hand_delta,object_delta,count)
    attitude = attitude_grade(trace.rows,before['pose'],after['pose'],
                              dispatch_ns=now,terminal_ns=terminal_ns,endpoint_ns=endpoint_ns)
    atomic(out/'gazebo_lift_result.json',dict(verified=success,phase='30_mm_probe_lift',
        no_global_attachment=True,controller_status=response.status,moveit_error=response.result.error_code.val,
        hand_before_m=position(start),hand_after_m=position(reached),hand_delta_m=hand_delta,
        object_before=before,object_after=after,object_delta_m=object_delta,
        dispatch_ns=now,observed_ns=observed,bilateral_samples=count,contacts=recent,
        endpoint_readback_ns=endpoint_ns,attitude=attitude,qualification=False))
    if (success and place_center is not None and
            attitude['status']=='sampled_attitude_verified'):
        from gazebo_loaded_transfer import run_transfer
        run_transfer(out,probe,installed,observe_target,prediction,place_center)
    if success and probe.latest.get('gazebo_lift_hold'):
        from gazebo_lift_hold import run_hold
        run_hold(out,probe,after)
