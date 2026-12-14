"""Record the real high-state readback after the existing Gazebo transfer."""
from math import dist
import time

from rosidl_runtime_py.convert import message_to_ordereddict

from approach_rgbd_observation import stamp
from audit_overhead_reference import digest
from execute_live_transit import scene, scene_authority
from gazebo_probe_lift import await_stopped, bilateral
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic
from plan_corrected_reference import fk_pose, position


def capture(out,probe,prior_scene,observe_target,previous,previous_hand):
    node = probe.node
    start = time.monotonic()
    before = observe_target(start)
    state,q = await_stopped(node,probe.latest)
    msg,receipt = probe.latest['joint_observation']
    hand = fk_pose(node,state)
    full_scene = scene(node)
    after = observe_target(time.monotonic())
    _,following = await_stopped(node,probe.latest)
    now = node.get_clock().now().nanoseconds
    contacts = bilateral(probe,now,probe.floor)
    drift = max(abs(q[j]-following[j]) for j in q)
    pose_delta = dist(*[[reading['pose']['position'][k] for k in 'xyz'] for reading in (before,after)])
    angle = rotation_distance(before['pose'],after['pose'])
    move = dist(*[[reading['pose']['position'][k] for k in 'xyz'] for reading in (previous,after)])
    hand_delta = dist(position(hand),position(previous_hand))
    if scene_authority(full_scene)!=scene_authority(prior_scene):
        raise ValueError('suffix capture changed scene authority')
    source_age = now-stamp(msg)
    joint_wall_age = time.monotonic()-receipt
    verified = (0<=source_age<=250_000_000 and 0<=joint_wall_age<=.25
                and drift<=.001 and pose_delta<=.002 and angle<=.017453292519943295
                and move<=.002 and rotation_distance(previous['pose'],after['pose'])<=.017453292519943295
                and hand_delta<=.001 and contacts>=3)
    atomic(out/'loaded_suffix_scene.json',message_to_ordereddict(full_scene))
    atomic(out/'loaded_suffix_capture.json',dict(policy='fresh_loaded_suffix_readback_v1',
        verified=verified,transfer_sha256=digest(out/'gazebo_transfer_result.json'),
        scene_sha256=digest(out/'loaded_suffix_scene.json'),joint_state=message_to_ordereddict(state),
        joint_stamp_ns=stamp(msg),observed_ns=now,joint_age_ns=source_age,
        joint_wall_age_s=joint_wall_age,hand_pose=message_to_ordereddict(hand),
        subsequent_joints=following,object_before=before,object_after=after,bilateral_stamps=contacts,
        max_joint_drift_rad=drift,object_delta_m=pose_delta,object_rotation_rad=angle,
        from_transfer_object_delta_m=move,from_transfer_hand_delta_m=hand_delta,
        suffix_commanded=False,release_commanded=False,qualification=False))
    from audit_overhead_reference import read
    return read(out/'loaded_suffix_capture.json'),q
