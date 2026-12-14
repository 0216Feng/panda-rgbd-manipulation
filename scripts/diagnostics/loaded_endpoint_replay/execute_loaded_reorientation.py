"""Guarded Gazebo suffix motions with no hand action."""
from copy import deepcopy
from math import dist, isfinite
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import rclpy
from moveit_msgs.action import ExecuteTrajectory
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory
import yaml

from acquisition_pair_comparison import AcquisitionComparison
from acquisition_motion_guard import AcquisitionMotionGuard, check_history
from approach_rgbd_observation import stamp
from audit_overhead_reference import digest, read
from check_fresh_suffix import positions, run as recheck
from check_live_transit import await_future
from deferred_acquisition import DeferredAcquisition
from execute_live_transit import scene, scene_authority
from gazebo_probe_lift import await_stopped, bilateral
from paired_feedback_watch import FeedbackWatch, MAX_PAIR_SKEW_S
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3, relative_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import BASE_Z_M


MAX_SLIP_M = .008
MAX_SLIP_RAD = .08727
MAX_FEEDBACK_GAP_S = .35


def relative(hand,object_pose):
    physical = deepcopy(object_pose)
    physical['position']['z'] -= BASE_Z_M
    return relative_pose(_pose(hand),_pose(physical),'panda_hand').as_dict()


def deviation(reference,observed):
    return dist(positions(reference),positions(observed)),rotation_distance(reference,observed)


def hand_pose(fk,q):
    x,y,z,a,b,c,d = fk.pose(list(q))
    return PoseSpec('panda_link0',Vector3(x,y,z),Quaternion(a,b,c,d)).as_dict()


def paired_feedback(pose,t,joint,j,fk):
    q = dict(zip(joint.name,joint.position,strict=True))
    if not all(name in q and isfinite(q[name]) for name in ARM):
        raise ValueError('invalid paired Panda feedback')
    return dict(received_monotonic_s=t,joint_received_monotonic_s=j,joint_stamp_ns=stamp(joint),
                joints_rad=[q[name] for name in ARM],hand_pose=hand_pose(fk,[q[name] for name in ARM]),
                object_pose=message_to_ordereddict(pose))


def execute(out,probe,installed,observe_target,evidence,setup):
    timed,audit,checker,fk_build,parameters = setup
    cap,q = evidence
    args = SimpleNamespace(timed=timed,timed_audit=audit,checker=checker,parameters=parameters,
                           capture=out,output=out/'live_suffix_check')
    results = recheck(args,live_evidence=evidence)
    if (not results['transfer']['passed'] or not results['descent']['passed']
            or not results['descent']['placement_projection_admitted']):
        raise ValueError('same-run private suffix precheck refused')
    sys.path.insert(0,str(fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    if max(deviation(cap['hand_pose'],hand_pose(fk,[q[j] for j in ARM])))>1e-5:
        raise ValueError('local FK differs from MoveIt measured hand pose')
    result = guarded_motion(out,probe,installed,observe_target,cap,q,fk,
        Path(endpoint_fk.__file__),args.output/'0-spline.cdr')
    if result and result['verified'] and probe.latest.get('execute_loaded_descent'):
        from execute_loaded_descent import execute as descend
        descend(out,probe,installed,observe_target,result,fk,Path(endpoint_fk.__file__),args)


def guarded_motion(out,probe,installed,observe_target,cap,q,fk,fk_binary,path,*,stage='reorientation'):
    prefix = f'gazebo_{stage}'
    descent = stage=='descent'
    trajectory = deserialize_message(path.read_bytes(),JointTrajectory)
    action = ActionClient(probe.node,ExecuteTrajectory,'/execute_trajectory')
    reference = relative(cap['hand_pose'],cap['object_after']['pose'])
    handle = future = None
    rows = []
    legacy_pairs = []
    reason = None
    node = probe.node
    acquisition = probe.latest.get('acquisition_feedback')
    binding = probe.latest.get('acquisition_world_binding')
    guarded = probe.latest.get('use_acquisition_guard',False)
    history = probe.latest.get('stamped_joint_history')
    try:
        if not action.wait_for_server(timeout_sec=.25) or scene_authority(scene(node))!=scene_authority(installed):
            raise ValueError('reorientation controller or scene is unavailable')
        admission = []
        wait_until = time.monotonic()+.75
        for _ in range(6):
            latest_pose = observe_target(time.monotonic())
            _,fresh = await_stopped(node,probe.latest)
            at = node.get_clock().now().nanoseconds
            baseline = relative(hand_pose(fk,[fresh[j] for j in ARM]),latest_pose['pose'])
            delta,angle = deviation(reference,baseline)
            drift = max(abs(fresh[j]-q[j]) for j in q)
            contacts = bilateral(probe,at,probe.floor)
            age = time.monotonic()-latest_pose['received_monotonic_s']
            stationary = drift<=.001 and delta<=.002 and angle<=.0174533
            admitted = stationary and 0.<=age<=.15 and contacts>=3
            stamped = None
            if guarded:
                sample = acquisition.rows[-1] if acquisition.rows else None
                stamped = check_history(time.monotonic(),at,history,sample,acquisition.fault,0,binding)
                if stamped['rejection'] is None:
                    bound = stamped['joint_witness']
                    by_name = dict(zip(bound['names'],bound['positions'],strict=True))
                    history_drift = max(abs(by_name[j]-fresh[j]) for j in fresh)
                    history_stopped = all(abs(v)<=(.02 if j in ARM else .002)
                        for j,v in zip(bound['names'],bound['velocities'],strict=True))
                    displacement,rotation = deviation(reference,relative(
                        hand_pose(fk,[by_name[j] for j in ARM]),sample['pose']))
                    stamped['relative_move_m'],stamped['relative_rotation_rad'] = displacement,rotation
                    stamped['history_drift_rad_or_m'],stamped['history_stopped'] = history_drift,history_stopped
                    admitted = (admitted and displacement<=.002 and rotation<=.0174533
                                and history_drift<=.001 and history_stopped)
                else:
                    admitted = False
            admission.append(dict(clock_ns=at,joint_drift_rad=drift,relative_move_m=delta,
                relative_rotation_rad=angle,pose_age_s=age,bilateral_stamps=contacts,admitted=admitted,
                **({'acquisition':stamped} if stamped is not None else {})))
            if admitted or not stationary or time.monotonic()>=wait_until:
                break
        atomic(out/f'{prefix}_dispatch_admission.json',dict(samples=admission,admitted=admitted))
        if not admitted:
            raise ValueError('high-state feedback changed after private suffix check')
        goal = ExecuteTrajectory.Goal(controller_names=['panda_arm_controller'])
        goal.trajectory.joint_trajectory = trajectory
        atomic(out/f'{prefix}_goal.json',dict(goal=message_to_ordereddict(goal),
            source_spline_sha256=digest(path),fk_binary_sha256=digest(fk_binary),
            reference=reference,dispatch_ns=at,simulation_only=True,
            dispatch_pose=latest_pose,dispatch_arm_rad=[fresh[j] for j in ARM],
            dispatch_bilateral_stamps=bilateral(probe,at,probe.floor)))
        handle = await_future(node,action.send_goal_async(goal),3.)
        if not handle.accepted:
            raise ValueError('reorientation action rejected')
        future = handle.get_result_async()
        last_pair = last_contact = time.monotonic()
        watch = FeedbackWatch(last_pair)
        shadow = AcquisitionComparison(binding) if acquisition is not None else None
        deferred = DeferredAcquisition() if shadow is not None and probe.latest.get('defer_acquisition_shadow') else None
        delayed_shadow = AcquisitionComparison(binding) if deferred is not None else None
        active = AcquisitionMotionGuard(binding,at,last_pair,
            inject=descent and probe.latest.get('inject_stale_guard_descent',False)) if guarded else None
        deadline = last_pair+75.
        while True:
            rclpy.spin_once(node,timeout_sec=.02)
            t = time.monotonic()
            now = node.get_clock().now().nanoseconds
            contact = bilateral(probe,now,at)
            if contact:
                last_contact = t
            pose,pose_receipt = probe.latest.get('gazebo_pose',(None,0.))
            joint,joint_receipt = probe.latest.get('joint_observation',(None,0.))
            refused = watch.observe(t,now,pose_receipt if pose is not None else None,
                joint_receipt if joint is not None else None,stamp(joint) if joint is not None else None)
            latest = acquisition.rows[-1] if acquisition is not None and acquisition.rows else None
            if shadow is not None:
                shadow.observe(watch.tail[-1],latest,acquisition.fault)
                if deferred is not None:
                    delayed = deferred.observe(now,t,latest)
                    delayed_shadow.observe(watch.tail[-1],delayed,acquisition.fault or deferred.fault)
            sample = None
            if active is not None:
                if refused is None:
                    legacy_pairs.append(dict(received_monotonic_s=pose_receipt,joint_received_monotonic_s=joint_receipt,
                                              joint_stamp_ns=stamp(joint)))
                chosen,raw = active.observe(t,now,stamp(joint) if joint else None,
                    joint_receipt if joint else None,latest,acquisition.fault,history=history)
                if chosen is not None:
                    measured = raw['joint_witness']
                    q_read = dict(zip(measured['names'],measured['positions'],strict=True))
                    joints = [q_read[name] for name in ARM]
                    sample = dict(received_monotonic_s=chosen['steady_s'],joint_received_monotonic_s=measured['received_s'],
                        joint_stamp_ns=measured['stamp_ns'],joints_rad=joints,hand_pose=hand_pose(fk,joints),
                        object_pose=chosen['pose'],acquisition=raw)
            elif refused is None:
                sample = paired_feedback(pose,pose_receipt,joint,joint_receipt,fk)
            if sample is not None:
                last_pair = t
                offset,angle = deviation(reference,relative(sample['hand_pose'],sample['object_pose']))
                sample.update(translation_m=offset,angle_rad=angle,elapsed_ns=now-at,bilateral_stamps=contact)
                rows.append(sample)
                if offset>MAX_SLIP_M or angle>MAX_SLIP_RAD:
                    reason = 'relative_payload_slip'
            reason = reason or (('acquisition_feedback_timeout' if guarded else 'paired_feedback_timeout')
                if t-last_pair>MAX_FEEDBACK_GAP_S else
                'contact_timeout' if t-last_contact>MAX_FEEDBACK_GAP_S else
                'trace_limit' if len(rows)>=4096 else 'wall_deadline' if t>=deadline else None)
            if reason or future.done():
                break
        pending = handle.cancel_goal_async() if reason and not future.done() else None
        atomic(out/f'{prefix}_trace.json',dict(rows=rows,reason=reason,
            feedback_watch=watch.report(),qualification=False,
            **({'active_acquisition_guard':active.report(),'legacy_pairs':legacy_pairs} if active is not None else {}),
            **({'acquisition_comparison':shadow.report(acquisition.transport_readback())}
               if shadow is not None else {}),
            **({'delayed_acquisition_comparison':delayed_shadow.report(deferred.report())}
               if delayed_shadow is not None else {})))
        ack = await_future(node,pending,3.) if pending else None
        terminal = await_future(node,future,5.)
        atomic(out/f'{prefix}_terminal.json',dict(status=terminal.status,
            moveit_error=terminal.result.error_code.val,reason=reason,
            cancel_acknowledged=bool(ack and ack.goals_canceling),descent_commanded=descent,
            release_commanded=False,verified=False,qualification=False))
    finally:
        if handle is not None and handle.accepted and future is not None and not future.done():
            await_future(node,handle.cancel_goal_async(),3.)
        action.destroy()
    if reason or terminal.status!=4 or terminal.result.error_code.val!=1 or not rows:
        return
    final = observe_target(time.monotonic())
    _,f = await_stopped(node,probe.latest)
    now = node.get_clock().now().nanoseconds
    error = max(abs(f[j]-x) for j,x in zip(ARM,trajectory.points[-1].positions,strict=True))
    terminal_hand = hand_pose(fk,[f[j] for j in ARM])
    slip = deviation(reference,relative(terminal_hand,final['pose']))
    contact = bilateral(probe,now,at)
    if scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('scene changed after reorientation')
    result = dict(verified=error<=.001 and slip[0]<=MAX_SLIP_M
        and slip[1]<=MAX_SLIP_RAD and contact>=3,endpoint_error_rad=error,terminal_slip_m=slip[0],
        terminal_slip_rad=slip[1],terminal_bilateral_stamps=contact,
        object=final,hand_pose=terminal_hand,joints_rad=[f[j] for j in ARM],
        descent_commanded=descent,release_commanded=False,qualification=False)
    atomic(out/f'{prefix}_result.json',result)
    return result
