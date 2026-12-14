"""Observe the lifted object while no further arm or hand goal is sent."""
from math import dist, isfinite
import time

import rclpy
from rosidl_runtime_py.convert import message_to_ordereddict

from approach_rgbd_observation import stamp
from gazebo_loaded_transfer import TRANSFER_MAX_ROTATION_RAD, attitude_sample
from gazebo_probe_lift import FINGERS, contact_fingers, stopped
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS


WINDOW_NS = 600_000_000
MAX_GAP_NS = 200_000_000


def grade(samples):
    if not samples:
        return dict(status='insufficient_observation',samples=0)
    times = [s['elapsed_ros_ns'] for s in samples]
    if times!=sorted(times) or times[0]<0:
        raise ValueError('hold observations have invalid clock order')
    first = next((s for s in samples if s['rotation_rad']>TRANSFER_MAX_ROTATION_RAD),None)
    max_gap = max([times[0],*(b-a for a,b in zip(times,times[1:]))])
    full = times[-1]>=WINDOW_NS and max_gap<=MAX_GAP_NS
    if first is not None and max_gap<=MAX_GAP_NS:
        status = 'rotation_during_hold'
    elif full:
        status = 'no_rotation_violation_observed'
    else:
        status = 'insufficient_observation'
    return dict(status=status,samples=len(samples),max_gap_ns=max_gap,span_ns=times[-1],
                max_rotation_rad=max(s['rotation_rad'] for s in samples),
                first_violation_elapsed_ns=first['elapsed_ros_ns'] if first else None)


def run_hold(out,probe,object_reference):
    node = probe.node
    _,q = stopped(node,probe.latest)
    start = node.get_clock().now().nanoseconds
    initial_receipt = object_reference['received_monotonic_s']
    last,wall = initial_receipt,time.monotonic()
    rows = []
    while time.monotonic()-wall<5. and len(rows)<128:
        rclpy.spin_once(node,timeout_sec=.02)
        msg,receipt = probe.latest.get('gazebo_pose',(None,0.))
        if msg is None or not last<receipt or not 0<=time.monotonic()-receipt<=.25:
            continue
        now = node.get_clock().now().nanoseconds
        if now<start:
            raise ValueError('hold clock moved backwards')
        sample = attitude_sample(object_reference['pose'],message_to_ordereddict(msg),receipt,now-start)
        joint,joint_receipt = probe.latest.get('joint_observation',(None,0.))
        if joint is not None and 0<=now-stamp(joint)<=250_000_000 and 0<=time.monotonic()-joint_receipt<=.25:
            state = dict(zip(joint.name,joint.position,strict=True))
            if all(j in state and isfinite(state[j]) for j in (*ARM,*JOINTS)):
                sample['arm_positions_rad'] = [state[j] for j in ARM]
                sample['finger_positions_m'] = [state[j] for j in JOINTS]
                sample['joint_stamp_ns'] = stamp(joint)
        sample['bilateral_stamps'] = [row['stamp_ns'] for row in probe.recent_contacts(now)
                                     if contact_fingers(row['contacts'])==FINGERS]
        rows.append(sample)
        last = receipt
        if now-start>=WINDOW_NS:
            break
    _,end = stopped(node,probe.latest)
    drift = dist([q[j] for j in ARM],[end[j] for j in ARM])
    report = dict(policy='physical_lift_stationary_hold_v1',object_reference=object_reference,
                  reference_ros_ns=start,samples=rows,summary=grade(rows),
                  start_arm_rad=[q[j] for j in ARM],end_arm_rad=[end[j] for j in ARM],
                  end_joint_drift_rad=drift,arm_stationary_at_endpoints=drift<=.001,
                  transfer_commanded=False,qualification=False)
    atomic(out/'gazebo_lift_hold.json',report)
