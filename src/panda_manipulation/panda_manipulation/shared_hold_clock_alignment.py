"""Let /clock catch up to one unchanged, narrowly ahead joint receipt."""
from copy import deepcopy
from math import isfinite

from .shared_hand_execution import ARM_JOINTS,JOINTS,FeedbackAdmissionError,feedback_input_errors,finite

SPEC=dict(policy='stationary_hold_immutable_joint_clock_v1',maximum_header_lead_ns=20_000_000,
          maximum_wall_wait_s=.05,maximum_feedback_age_s=.15,maximum_wait_records=128,
          stamp_rewritten=False)


def lead_ns(evidence):
    stamp=evidence['stamp_sec']*1_000_000_000+evidence['stamp_nanosec']
    return stamp,stamp-round(evidence['ros_now_s']*1e9)


def waitable(evidence):
    return (evidence['errors']==['header_ahead_of_ros_clock']==feedback_input_errors(evidence)
            and 0<lead_ns(evidence)[1]<=SPEC['maximum_header_lead_ns']
            and 0<=evidence['receipt_age_s']<=SPEC['maximum_feedback_age_s'])


class HoldJointClockAlignment:
    def __init__(self,node):
        self.node=node
        self.pending=None
        self.record=dict(contract=deepcopy(SPEC),waits=[])

    def observe(self,validate):
        node=self.node
        latest=node.latest_joint_state,node.latest_joint_state_received_monotonic_s
        if self.pending is not None:
            receipt,row=self.pending
            now=node.loaded_transfer_now()
            if (not 0<=now-row['started_monotonic_s']<=SPEC['maximum_wall_wait_s']
                    or not 0<=now-receipt[1]<=SPEC['maximum_feedback_age_s']):
                raise ValueError('stationary hold joint clock catch-up exceeded original freshness budget')
            try:
                current=validate(receipt)
            except FeedbackAdmissionError as error:
                if waitable(error.evidence) and lead_ns(error.evidence)[0]==row['source_stamp_ns']:
                    return None
                raise
            if (current['feedback']['stamp_ns']!=row['source_stamp_ns'] or current['joint_received_monotonic_s']!=receipt[1]
                    or not 0<=current['captured_monotonic_s']-row['started_monotonic_s']<=SPEC['maximum_wall_wait_s']):
                raise ValueError('stationary hold joint receipt changed or was checked too late')
            row['accepted']=dict(captured_monotonic_s=current['captured_monotonic_s'],ros_now_ns=current['ros_now_ns'],
                feedback=deepcopy(current['feedback']))
            self.pending=None
            if latest[0] is receipt[0] and latest[1]==receipt[1]:
                return current
        try:
            return validate(latest)
        except FeedbackAdmissionError as error:
            if not waitable(error.evidence) or len(self.record['waits'])>=SPEC['maximum_wait_records']:
                raise
            stamp,_=lead_ns(error.evidence)
            now=node.loaded_transfer_now()
            entry=dict(source_stamp_ns=stamp,started_monotonic_s=now,joint_received_monotonic_s=latest[1],
                       initial_feedback_refusal=deepcopy(error.evidence),accepted=None)
            self.record['waits'].append(entry)
            self.pending=latest,entry
            return None


def validate_hold_alignment(value,requested,ended,success,anchor_positions):
    if value['contract']!=SPEC or len(value['waits'])>SPEC['maximum_wait_records']:
        raise ValueError('stationary joint clock policy or capacity differs')
    previous=requested
    for index,row in enumerate(value['waits']):
        at=row['started_monotonic_s'];received=row['joint_received_monotonic_s'];evidence=row['initial_feedback_refusal']
        if (not all(isfinite(v) for v in (at,received)) or not previous<=at<=ended
                or not 0<=at-received<=SPEC['maximum_feedback_age_s'] or not waitable(evidence)
                or lead_ns(evidence)[0]!=row['source_stamp_ns']):
            raise ValueError('stationary joint clock wait does not bind the original future receipt')
        accepted=row['accepted']
        if accepted is None:
            if success or index!=len(value['waits'])-1:
                raise ValueError('unresolved stationary joint receipt was promoted')
            continue
        captured=accepted['captured_monotonic_s'];now_ns=accepted['ros_now_ns'];feedback=accepted['feedback']
        stamp=row['source_stamp_ns']
        if (not isfinite(captured) or not 0<=captured-at<=SPEC['maximum_wall_wait_s'] or captured>ended
                or type(now_ns) is not int or not 0<=now_ns-stamp<=150_000_000
                or not 0<=captured-received<=SPEC['maximum_feedback_age_s'] or feedback['stamp_ns']!=stamp
                or abs(feedback['receipt_age_s']-(captured-received))>1e-8
                or abs(feedback['header_age_s']-(now_ns-stamp)*1e-9)>1e-8
                or feedback['joint_names']!=ARM_JOINTS+JOINTS or not finite(feedback['positions'],9)
                or not finite(feedback['velocities'],9) or not finite(anchor_positions,9)
                or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
                or any(abs(a-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(anchor_positions,feedback['positions'])))):
            raise ValueError('stationary joint clock receipt was rewritten, stale or not yet acquired')
        previous=captured
