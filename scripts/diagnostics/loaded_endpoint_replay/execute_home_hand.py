"""Restore the canonical Home finger opening after a verified arm return."""
from copy import deepcopy
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import Pose
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectoryPoint

from audit_overhead_reference import digest
from check_corrected_contact import checker
from check_live_transit import await_future
from check_measured_release import object_models, read_open
from execute_live_transit import scene, scene_authority
from execute_loaded_release import observed_support, placement, stopped_open, world_request
from execute_loaded_reorientation import hand_pose
from execute_loaded_retreat import evidence_reason, open_start_admission
from home_joint_readback import evaluate, witness
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS
from panda_manipulation.start_scene_admission import HOME


def restore(out,probe,installed,observe_target,arm_result,reference,fk,args,*,op=None,budget=None,wall_deadline=None):
    node = probe.node
    before = observe_target(time.monotonic())
    q,_ = stopped_open(probe)
    full = scene(node)
    if (scene_authority(full)!=scene_authority(installed)
            or evidence_reason(reference,before['pose'],0)
            or max(abs(q[j]-target) for j,target in zip(ARM,HOME[:7],strict=True))>.0005):
        raise ValueError('arm, object or scene changed before Home hand check')
    directory = out/'live_home_hand_check'
    directory.mkdir()
    (directory/'scene-1.cdr').write_bytes(bytes(serialize_message(full)))
    req = deserialize_message((out/'live_home_preview/0.cdr').read_bytes(),Query.Request)
    req.waypoints = [Pose()]
    state = deepcopy(req.start_state)
    state.joint_state.position = [q[j] for j in state.joint_state.name]
    req = world_request(req,state,hand_pose(fk,[q[j] for j in ARM]),object_models(before['pose'])['held'])
    indices = [state.joint_state.name.index(j) for j in JOINTS]
    ids = [str(i) for i in range(11)]
    files = {}
    for i,index in enumerate(ids):
        for j,k in zip(JOINTS,indices,strict=True):
            state.joint_state.position[k] = q[j]+(.04-q[j])*i/10.
        file = directory/f'{index}.cdr'
        file.write_bytes(bytes(serialize_message(req)))
        files[index] = digest(file)
    log = checker(args.checker.resolve(),args.parameters.resolve(),directory,
                   [f'{index} 1' for index in ids],'--release-state','open')
    rows = read_open(log,ids)
    passed = not any(row['strict_collision'] or row['unexpected_collision'] for row in rows.values())
    atomic(directory/'result.json',dict(passed=passed,log_sha256=digest(directory/'open.log'),
        scene_sha256=digest(directory/'scene-1.cdr'),samples=rows,request_hashes=files))
    if not passed or not probe.client.wait_for_server(timeout_sec=.25):
        raise ValueError('Home hand opening check refused')
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('scene changed after Home hand check')
    _,fresh,_,now,_ = open_start_admission(out,probe,observe_target,reference,q,
                                          stage='home_hand',tolerance=.0005)
    goal = FollowJointTrajectory.Goal(goal_time_tolerance=Duration(sec=4))
    goal.trajectory.joint_names = JOINTS
    goal.trajectory.points = [JointTrajectoryPoint(positions=[fresh[j] for j in JOINTS],
        time_from_start=Duration(nanosec=100_000_000)),JointTrajectoryPoint(positions=HOME[-2:],
        time_from_start=Duration(sec=2,nanosec=100_000_000))]
    goal.goal_tolerance = [JointTolerance(name=j,position=.001,velocity=.002) for j in JOINTS]
    atomic(out/'gazebo_home_hand_goal.json',dict(goal=message_to_ordereddict(goal),dispatch_ns=now,
        preflight_sha256=digest(directory/'result.json'),home_arm_result_sha256=digest(out/'gazebo_home_result.json'),
        object_reference=reference,simulation_only=True))
    if op is not None:
        fresh_obs=observe_target(time.monotonic());clock=node.get_clock().now().nanoseconds
        pose_shift=evidence_reason(reference,fresh_obs['pose'],0);table,fingers=observed_support(probe.recent_contacts(clock))
        held,_=stopped_open(probe)
        if (pose_shift or fingers or table<3 or scene_authority(scene(node))!=scene_authority(installed) or
                max(abs(held[n]-fresh[n]) for n in held)>.0005):
            raise ValueError('Home hand start changed during admission write')
        op.update(compute_at_send_s=budget(),sent=True,issued_monotonic_s=time.monotonic())
    handle = await_future(node,probe.client.send_goal_async(goal),3.)
    if not handle.accepted:
        raise ValueError('Home hand goal rejected')
    future = handle.get_result_async()
    try:
        if op is not None:op['wait_started_monotonic_s']=time.monotonic()
        reply = await_future(node,future,15. if wall_deadline is None else min(15.,max(0.,wall_deadline-time.monotonic())))
        if op is not None:op['terminal_monotonic_s']=time.monotonic()
    finally:
        if not future.done():
            await_future(node,handle.cancel_goal_async(),3.)
    check = []
    for _ in range(3):
        snapshot = observe_target(time.monotonic())
        stamp_ns = node.get_clock().now().nanoseconds
        message,receipt = probe.latest.get('joint_observation',(None,0.))
        contact = [row for row in probe.recent_contacts(stamp_ns) if row['stamp_ns']>now]
        tab,fin = observed_support(contact)
        raw = witness(message,stamp_ns,receipt,time.monotonic())
        state,refusal = evaluate(raw)
        check.append(dict(object=snapshot,joints=state,table_stamps=tab,finger_contacts=fin,
            contacts=contact,observed_ns=stamp_ns,joint_readback=raw,joint_refusal=refusal))
        until = time.monotonic()+.15
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.02)
    verified = (arm_result['verified'] and reply.status==4 and reply.result.error_code==0 and all(
        row['joints'] is not None and row['table_stamps']>=3
        and not evidence_reason(reference,row['object']['pose'],row['finger_contacts'])
        and placement(row['object']['pose'])['settled_geometry_passed'] for row in check))
    atomic(out/'gazebo_home_validation.json',dict(verified=verified,status=reply.status,
        controller_error=reply.result.error_code,rows=check,qualification=False))
    if op is not None:op.update(verified=verified,compute_s=budget())
    return verified
