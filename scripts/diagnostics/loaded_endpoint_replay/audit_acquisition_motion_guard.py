"""Regrade stamped action evidence and its injected-stop boundary."""
from math import isfinite

from acquisition_motion_guard import INJECT_AT_SIM_NS
from acquisition_pair_comparison import disposition
from deferred_acquisition import DELAY_NS
from paired_feedback_watch import MAX_PAIR_SKEW_S
from panda_manipulation.start_scene_admission import NAMES


def aligned(row,dispatch_ns,*,guarded):
    if not guarded:
        return (0<=dispatch_ns+row['elapsed_ns']-row['joint_stamp_ns']<=120_000_000
            and abs(row['joint_received_monotonic_s']-row['received_monotonic_s'])<=MAX_PAIR_SKEW_S)
    source = row['acquisition']
    witness = source.get('joint_witness')
    if witness and (witness['names']!=NAMES or len(witness['positions'])!=9 or len(witness['velocities'])!=9
            or not all(isfinite(v) for v in (*witness['positions'],*witness['velocities']))
            or witness['stamp_ns']!=row['joint_stamp_ns'] or witness['received_s']!=row['joint_received_monotonic_s']
            or witness['positions'][:7]!=row['joints_rad']):
        return False
    return (not source['using_deferred'] and source['source_child']=='target_cube'
        and source['rejection'] is None and disposition(source,source['previous_source_ns']) is None
        and source['ros_ns']==dispatch_ns+row['elapsed_ns'] and source['joint_stamp_ns']==row['joint_stamp_ns']
        and source['joint_receipt_s']==row['joint_received_monotonic_s']
        and source['source_wall_receipt_s']==row['received_monotonic_s'])


def audit(trace,dispatch_ns,world,maximum_gap_s,*,require_history=False):
    guard = trace['active_acquisition_guard']
    if (guard['policy']!='isolated_acquisition_guard_v1' or guard['binding']['world_sha256']!=world
            or guard['valid_pairs']!=len(trace['rows'])):
        raise ValueError('active acquisition guard world or sample count differs')
    prior = 0
    for row in trace['rows']:
        source = row['acquisition']
        if (not aligned(row,dispatch_ns,guarded=True) or source['source_frame']!=guard['binding']['frame_id']
                or source['previous_source_ns']!=prior or require_history and 'joint_witness' not in source):
            raise ValueError('active guard reused or substituted an acquisition')
        prior = source['source_ns']
    injection = guard['injection']
    using = False
    for row in guard['tail']:
        if (row['rejection']!=disposition(row,row['previous_source_ns'])
                or row['source_ns'] is not None and row['source_frame']!=guard['binding']['frame_id']):
            raise ValueError('active tail verdict differs')
        if row['using_deferred']:
            using = True
            if (not injection or row['ros_ns']<injection['ros_ns'] or row['rejection'] is None
                    or row['source_ns'] is not None and row['source_ros_receipt_ns']<
                    max(row['origin_ros_receipt_ns'],row['source_ns'])+DELAY_NS):
                raise ValueError('faulted guard admitted or rewrote an old sample')
        elif using:
            raise ValueError('active guard fell back after injection')
    tail = guard['tail']
    if not tail or not isfinite(guard['last_pair_wall_s']):
        raise ValueError('missing active feedback chronology')
    if trace['rows'] and trace['rows'][-1]['acquisition']['wall_s']!=guard['last_pair_wall_s']:
        raise ValueError('active freshness clock differs from final admitted pair')
    end = tail[-1]
    timeout = end['rejection'] is not None and end['wall_s']-guard['last_pair_wall_s']>maximum_gap_s
    if timeout!=(trace['reason']=='acquisition_feedback_timeout'):
        raise ValueError('active timeout interval does not replay')
    if injection and (injection['ros_ns']-dispatch_ns<INJECT_AT_SIM_NS
            or not len(trace['rows'])==injection['prior_valid_pairs']>0 or not using):
        raise ValueError('invalid injected motion boundary')
    return dict(samples=guard['valid_pairs'],injection=injection,last_rejection=end['rejection'],
        gap_at_end_s=end['wall_s']-guard['last_pair_wall_s'],stopped_on_timeout=timeout,
        deferred_fault_input_selected=injection is not None,
        deferred=guard['deferred'])
