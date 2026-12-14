"""Shadow acquisition-time verdicts; never supply a pose to action control."""
from collections import Counter, deque

from paired_feedback_watch import MAX_JOINT_AGE_NS, MAX_PAIR_SKEW_S, MAX_RECEIPT_AGE_S, TAIL_LIMIT


MAX_OBJECT_AGE_NS = 150_000_000
MAX_SOURCE_SKEW_NS = round(MAX_PAIR_SKEW_S*1e9)


def disposition(check,previous):
    acquisition = check['source_ns']
    joint = check['joint_stamp_ns']
    wall,ros = check['wall_s'],check['ros_ns']
    receipt = check['source_wall_receipt_s']
    wire = check['source_ros_receipt_ns']
    joint_receipt = check['joint_receipt_s']
    if check['source_fault']:
        return 'acquisition_fault'
    if acquisition is None:
        return 'acquisition_missing'
    if joint is None:
        return 'joint_missing'
    if not (0.<=wall-receipt<=MAX_RECEIPT_AGE_S and
            0<=ros-wire<=MAX_OBJECT_AGE_NS and 0<=ros-acquisition<=MAX_OBJECT_AGE_NS
            and abs(wire-acquisition)<=MAX_OBJECT_AGE_NS):
        return 'acquisition_age'
    if not 0.<=wall-joint_receipt<=MAX_RECEIPT_AGE_S or not 0<=ros-joint<=MAX_JOINT_AGE_NS:
        return 'joint_age'
    if abs(acquisition-joint)>MAX_SOURCE_SKEW_NS:
        return 'source_skew'
    if acquisition<=previous:
        return 'no_new_acquisition'
    return None


class AcquisitionComparison:
    def __init__(self,binding):
        self.binding = binding
        self.tail = deque(maxlen=TAIL_LIMIT)
        self.counts = Counter()
        self.cross = Counter()
        self.previous = 0
        self.contrast = None

    def observe(self,receipt_check,latest,fault):
        row = dict(wall_s=receipt_check['wall_s'],ros_ns=receipt_check['ros_ns'],
            joint_stamp_ns=receipt_check['joint_stamp_ns'],joint_receipt_s=receipt_check['joint_receipt_s'],
            receipt_rejection=receipt_check['rejection'],source_fault=fault,previous_source_ns=self.previous,
            source_ns=latest['ros_ns'] if latest else None,
            source_ros_receipt_ns=latest['received_ros_ns'] if latest else None,
            source_wall_receipt_s=latest['steady_s'] if latest else None,
            source_frame=latest['source_frame_id'] if latest else None,
            source_child=latest['child_frame_id'] if latest else None)
        if latest and 'origin_ros_receipt_ns' in latest:
            row.update(origin_ros_receipt_ns=latest['origin_ros_receipt_ns'],
                       deferred_sequence=latest['sequence'])
        refusal = disposition(row,self.previous)
        if refusal is None and row['receipt_rejection']=='receipt_skew' and self.contrast is None:
            self.contrast = dict(receipt=receipt_check,acquisition=dict(row,source_rejection=None))
        self.counts[refusal or 'paired'] += 1
        self.cross[(row['receipt_rejection'] or 'paired',refusal or 'paired')] += 1
        self.tail.append(dict(row,source_rejection=refusal))
        if refusal is None:
            self.previous = row['source_ns']

    def report(self,transport):
        return dict(policy='acquisition_shadow_comparison_v1',binding=self.binding,
            counts=dict(self.counts),cross=[dict(receipt=k[0],acquisition=k[1],checks=n)
                for k,n in sorted(self.cross.items())],tail=list(self.tail),
            transport_at_end=transport,receipt_skew_contrast=self.contrast,used_for_control=False)
