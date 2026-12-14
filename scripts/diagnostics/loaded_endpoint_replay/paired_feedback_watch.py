"""Bounded evidence for the existing receipt-time feedback guard."""
from collections import Counter, deque


MAX_RECEIPT_AGE_S = .2
MAX_PAIR_SKEW_S = .05
MAX_JOINT_AGE_NS = 120_000_000
TAIL_LIMIT = 96


def rejection(row):
    wall,ros = row['wall_s'],row['ros_ns']
    pose,joint,stamp = row['pose_receipt_s'],row['joint_receipt_s'],row['joint_stamp_ns']
    if pose is None:
        return 'object_missing'
    if joint is None:
        return 'joint_missing'
    if not 0<=wall-pose<=MAX_RECEIPT_AGE_S:
        return 'object_receipt_age'
    if not 0<=wall-joint<=MAX_RECEIPT_AGE_S:
        return 'joint_receipt_age'
    if abs(pose-joint)>MAX_PAIR_SKEW_S:
        return 'receipt_skew'
    if not 0<=ros-stamp<=MAX_JOINT_AGE_NS:
        return 'joint_stamp_age'
    if pose<=row['previous_used_pose_receipt_s']:
        return 'no_new_object_sample'
    return None


class FeedbackWatch:
    def __init__(self, wall):
        self.started = self.last_pair = wall
        self.latest_used_pose = 0.
        self.counts = Counter()
        self.tail = deque(maxlen=TAIL_LIMIT)
        self.maximum_pair_gap_s = 0.

    def observe(self, wall, ros, pose, joint, stamp):
        row = dict(wall_s=wall,ros_ns=ros,pose_receipt_s=pose,joint_receipt_s=joint,
                   joint_stamp_ns=stamp,previous_used_pose_receipt_s=self.latest_used_pose,
                   since_prior_pair_s=wall-self.last_pair)
        refused = rejection(row)
        self.counts[refused or 'paired'] += 1
        self.maximum_pair_gap_s = max(self.maximum_pair_gap_s,row['since_prior_pair_s'])
        self.tail.append(dict(row,rejection=refused))
        if refused is None:
            self.latest_used_pose = pose
            self.last_pair = wall
        return refused

    def report(self):
        return dict(policy='receipt_pair_watch_v1',started_wall_s=self.started,
            checks=sum(self.counts.values()),counts=dict(self.counts),
            maximum_pair_gap_s=self.maximum_pair_gap_s,tail=list(self.tail),
            object_acquisition_stamp_available=False)
