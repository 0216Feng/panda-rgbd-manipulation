"""Opt-in Gazebo stamped-pose motion guard without receipt fallback."""
from collections import deque

from acquisition_pair_comparison import disposition
from deferred_acquisition import DeferredAcquisition


INJECT_AT_SIM_NS = 1_000_000_000


def check(wall,now,joint_stamp,joint_receipt,acquired,fault,previous,binding):
    row = dict(wall_s=wall,ros_ns=now,joint_stamp_ns=joint_stamp,joint_receipt_s=joint_receipt,
        source_ns=acquired['ros_ns'] if acquired else None,
        source_ros_receipt_ns=acquired['received_ros_ns'] if acquired else None,
        source_wall_receipt_s=acquired['steady_s'] if acquired else None,
        source_frame=acquired['source_frame_id'] if acquired else None,
        source_child=acquired['child_frame_id'] if acquired else None,
        source_fault=fault,previous_source_ns=previous)
    if acquired and (row['source_frame']!=binding['frame_id'] or row['source_child']!='target_cube'):
        row['source_fault'] = 'unexpected_acquisition_entity'
    if acquired and 'origin_ros_receipt_ns' in acquired:
        row['origin_ros_receipt_ns'] = acquired['origin_ros_receipt_ns']
    row['rejection'] = disposition(row,previous)
    return row


def check_history(wall,now,history,acquired,fault,previous,binding):
    # Avoid scanning the history on every poll of an already consumed acquisition.
    source = acquired['ros_ns'] if acquired and acquired['ros_ns']>previous else None
    witness = history.select(source,now,wall)
    checked = check(wall,now,witness['stamp_ns'] if witness else None,
        witness['received_s'] if witness else None,acquired,fault or history.fault,previous,binding)
    if checked['rejection'] is None:
        checked['joint_witness'] = witness
    return checked


class AcquisitionMotionGuard:
    def __init__(self,binding,dispatch_ns,wall,*,inject=False):
        self.binding,self.dispatch_ns = binding,dispatch_ns
        self.last_pair_wall = wall
        self.previous = 0
        self.count = 0
        self.deferred = DeferredAcquisition() if inject else None
        self.injection = None
        self.tail = deque(maxlen=96)

    def observe(self,wall,now,joint_stamp,joint_receipt,acquired,fault,*,history=None):
        if self.deferred is not None:
            delayed = self.deferred.observe(now,wall,acquired)
            if (self.injection is None and self.count and delayed is not None
                    and now-self.dispatch_ns>=INJECT_AT_SIM_NS):
                self.injection = dict(ros_ns=now,wall_s=wall,prior_valid_pairs=self.count)
            if self.injection is not None:
                acquired = delayed
                fault = fault or self.deferred.fault
        row = (check(wall,now,joint_stamp,joint_receipt,acquired,fault,self.previous,self.binding)
               if history is None else check_history(wall,now,history,acquired,fault,self.previous,self.binding))
        row['using_deferred'] = self.injection is not None
        self.tail.append(row)
        if row['rejection'] is not None:
            return None,row
        self.previous = row['source_ns']
        self.last_pair_wall = wall
        self.count += 1
        return acquired,row

    def report(self):
        return dict(policy='isolated_acquisition_guard_v1',binding=self.binding,
            valid_pairs=self.count,last_pair_wall_s=self.last_pair_wall,injection=self.injection,
            tail=list(self.tail),deferred=self.deferred.report(used_for_control=self.injection is not None)
                if self.deferred else None)
