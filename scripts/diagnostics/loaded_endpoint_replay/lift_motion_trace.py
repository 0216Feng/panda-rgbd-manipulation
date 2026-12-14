"""Compact observations during lift, without making another FK service call."""
from math import dist, isfinite
import time

from rosidl_runtime_py.convert import message_to_ordereddict

from approach_rgbd_observation import stamp
from audit_lift_contact_distribution import contact_frame
from gazebo_closure_probe import contact_fingers
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.shared_hand_execution import JOINTS

MAX_ATTITUDE_RAD = .08727
MAX_OBSERVATION_GAP_NS = 200_000_000


def attitude_grade(rows, before, after, *, dispatch_ns, terminal_ns, endpoint_ns):
    """Grade sampled attitude, including the tail between motion and readback."""
    summary = summarize(rows,before)
    endpoint_angle = rotation_distance(before,after)
    peak = max(summary.get('max_rotation_rad',0.),endpoint_angle)
    motion_ns = terminal_ns-dispatch_ns
    endpoint_offset = endpoint_ns-dispatch_ns
    last = summary.get('span_ns',0)
    if not 0<=last<=motion_ns<=endpoint_offset:
        raise ValueError('lift attitude windows are out of order')
    gap = max(summary.get('max_gap_ns',0),endpoint_offset-last)
    covered = bool(rows) and motion_ns>0 and gap<=MAX_OBSERVATION_GAP_NS
    status = ('rotation_limit_exceeded' if peak>MAX_ATTITUDE_RAD else
              'sampled_attitude_verified' if covered else 'insufficient_attitude_coverage')
    return dict(status=status,peak_rotation_rad=peak,endpoint_rotation_rad=endpoint_angle,
                maximum_observation_gap_ns=gap,coverage_verified=covered)


def summarize(rows, reference):
    if not rows:
        return dict(samples=0)
    offsets = [row['elapsed_ns'] for row in rows]
    if offsets!=sorted(offsets) or offsets[0]<0:
        raise ValueError('invalid lift trace clock')
    p = reference['position']
    angles = [rotation_distance(reference,row['pose']) for row in rows]
    lateral = [dist([p[k] for k in 'xy'],[row['pose']['position'][k] for k in 'xy']) for row in rows]
    def first(values,limit):
        return next((i for i,value in enumerate(values) if value>limit),None)
    lateral_index,rotation_index = first(lateral,.005),first(angles,.08727)
    return dict(samples=len(rows),max_gap_ns=max([offsets[0],*(b-a for a,b in zip(offsets,offsets[1:]))]),
        span_ns=offsets[-1],joint_samples=sum('joint_stamp_ns' in row for row in rows),
        max_lateral_m=max(lateral),max_rotation_rad=max(angles),
        first_lateral_over_5mm_ns=offsets[lateral_index] if lateral_index is not None else None,
        first_rotation_over_5deg_ns=offsets[rotation_index] if rotation_index is not None else None)


class LiftTrace:
    def __init__(self,probe,dispatch):
        self.probe,self.dispatch = probe,dispatch
        self.rows = []
        self.last = time.monotonic()
        self.last_contact_stamp = self.dispatch

    def sample(self):
        if len(self.rows)>=1024:
            return
        now = self.probe.node.get_clock().now().nanoseconds
        msg,receipt = self.probe.latest.get('gazebo_pose',(None,0.))
        if msg is None or receipt<=self.last or not 0<=time.monotonic()-receipt<=.25 or now<self.dispatch:
            return
        pose = message_to_ordereddict(msg)
        if any(not isfinite(v) for key in ('position','orientation') for v in pose[key].values()):
            return
        self.last = receipt
        row = dict(elapsed_ns=now-self.dispatch,received_monotonic_s=receipt,pose=pose,
                   recent_finger_labels=sorted(set().union(*(
                       contact_fingers(r['contacts']) for r in self.probe.recent_contacts(now)))))
        if self.probe.latest.get('trace_lift_contact'):
            candidates = [r for r in self.probe.recent_contacts(now)
                          if r['stamp_ns']>self.last_contact_stamp]
            if candidates:
                witness = max(candidates,key=lambda item:item['stamp_ns'])
                self.last_contact_stamp = witness['stamp_ns']
                row['contact_witness'] = witness
                row['contact_distribution'] = contact_frame(witness)
        joint,t = self.probe.latest.get('joint_observation',(None,0.))
        if joint is not None and 0<=now-stamp(joint)<=250_000_000 and 0<=time.monotonic()-t<=.25:
            q = dict(zip(joint.name,joint.position))
            if all(j in q and isfinite(q[j]) for j in (*ARM,*JOINTS)):
                row.update(joint_stamp_ns=stamp(joint),arm_positions_rad=[q[j] for j in ARM],
                           fingers_m=[q[j] for j in JOINTS])
        self.rows.append(row)
