"""Bounded complete joint feedback for acquisition-time pairing."""
from collections import deque
from math import isfinite

from acquisition_pair_comparison import MAX_SOURCE_SKEW_NS
from paired_feedback_watch import MAX_JOINT_AGE_NS, MAX_RECEIPT_AGE_S
from panda_manipulation.start_scene_admission import NAMES


HISTORY_LIMIT = 128


class StampedJointHistory:
    def __init__(self):
        self.rows = deque(maxlen=HISTORY_LIMIT)
        self.fault = None

    def push(self,message,received_s):
        names = list(message.name)
        stamp = message.header.stamp
        ns = stamp.sec*1_000_000_000+stamp.nanosec
        if (len(names)!=9 or set(names)!=set(NAMES) or len(message.position)!=9 or len(message.velocity)!=9
                or not all(isfinite(x) for x in (*message.position,*message.velocity,received_s))
                or ns<=0 or stamp.sec<0 or not 0<=stamp.nanosec<1_000_000_000):
            self.rows.clear()
            self.fault = 'incomplete_or_invalid_joint_history'
            return
        if self.rows and (ns<self.rows[-1]['stamp_ns'] or received_s<=self.rows[-1]['received_s']):
            self.rows.clear()
            self.fault = 'joint_history_clock_regression'
            return
        if self.rows and ns==self.rows[-1]['stamp_ns']:
            return
        index = [names.index(name) for name in NAMES]
        self.rows.append(dict(stamp_ns=ns,received_s=received_s,names=list(NAMES),
            positions=[message.position[i] for i in index],velocities=[message.velocity[i] for i in index]))
        self.fault = None

    def select(self, source_ns, now_ns, wall_s):
        if not self.rows or self.fault:
            return None
        if source_ns is None:
            return self.rows[-1]
        eligible = (r for r in self.rows if 0<=now_ns-r['stamp_ns']<=MAX_JOINT_AGE_NS
            and 0.<=wall_s-r['received_s']<=MAX_RECEIPT_AGE_S
            and abs(source_ns-r['stamp_ns'])<=MAX_SOURCE_SKEW_NS)
        return min(eligible,key=lambda r:(abs(source_ns-r['stamp_ns']),-r['stamp_ns']),default=self.rows[-1])
