"""Bounded, simulation-clock transport delay for a shadow observer only."""
from collections import deque


DELAY_NS = 180_000_000
QUEUE_LIMIT = 64


class DeferredAcquisition:
    def __init__(self):
        self.pending = deque()
        self.seen = self.delivered = self.dropped = 0
        self.previous_sequence = 0
        self.released = None
        self.last_clock_ns = None
        self.fault = None
        self.minimum_actual_delay_ns = None

    def observe(self, now_ns, wall_s, acquired):
        if self.last_clock_ns is not None and now_ns<self.last_clock_ns:
            self.fault = 'shadow_simulation_clock_reversed'
            return None
        self.last_clock_ns = now_ns
        if acquired and acquired['sequence']>self.previous_sequence:
            self.previous_sequence = acquired['sequence']
            self.seen += 1
            if len(self.pending)==QUEUE_LIMIT:
                self.pending.popleft()
                self.dropped += 1
            due = max(acquired['received_ros_ns'],acquired['ros_ns'])+DELAY_NS
            self.pending.append((due,acquired))
        while self.pending and self.pending[0][0]<=now_ns:
            _,row = self.pending.popleft()
            self.delivered += 1
            actual = now_ns-row['received_ros_ns']
            self.minimum_actual_delay_ns = actual if self.minimum_actual_delay_ns is None else min(
                self.minimum_actual_delay_ns,actual)
            self.released = dict(row,origin_ros_receipt_ns=row['received_ros_ns'],
                received_ros_ns=now_ns,steady_s=wall_s)
        return self.released

    def report(self,*,used_for_control=False):
        return dict(policy='bounded_deferred_acquisition_v1',minimum_delay_ns=DELAY_NS,
            enqueued=self.seen,delivered=self.delivered,dropped=self.dropped,pending=len(self.pending),
            queue_limit=QUEUE_LIMIT,minimum_actual_delay_ns=self.minimum_actual_delay_ns,
            fault=self.fault,used_for_control=used_for_control)
