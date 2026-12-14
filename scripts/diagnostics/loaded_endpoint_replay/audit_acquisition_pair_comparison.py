"""Replay time-stamped shadow pairing independently of motion admission."""
from collections import Counter
from math import isfinite

from acquisition_pair_comparison import disposition
from deferred_acquisition import DELAY_NS, QUEUE_LIMIT
from paired_feedback_watch import rejection


def audit(shadow,receipt,expected_world):
    binding = shadow['binding']
    if (shadow['policy']!='acquisition_shadow_comparison_v1' or shadow['used_for_control']
            or binding['world_sha256']!=expected_world or not binding['frame_id']
            or len(shadow['tail'])!=len(receipt['tail'])):
        raise ValueError('stamped shadow scope or capture duration differs')
    def grade(a,r):
        if (any(a[k]!=r[k] for k in ('wall_s','ros_ns','joint_stamp_ns','joint_receipt_s'))
                or a['receipt_rejection']!=r['rejection'] or r['rejection']!=rejection(r)
                or a['source_rejection']!=disposition(a,a['previous_source_ns'])):
            raise ValueError('stamped and receipt checks do not pair')
        if a['source_ns'] is not None and (
                a['source_frame']!=binding['frame_id'] or a['source_child']!='target_cube'
                or not isfinite(a['source_wall_receipt_s'])):
            raise ValueError('unbound stamped target in comparison')
        return a['source_rejection'] or 'paired'

    prior = None
    subset = Counter()
    for a,r in zip(shadow['tail'],receipt['tail'],strict=True):
        actual = grade(a,r)
        if prior is not None and prior!=a['previous_source_ns']:
            raise ValueError('stamped comparison reused an admitted pose')
        prior = a['source_ns'] if actual=='paired' else a['previous_source_ns']
        subset[(a['receipt_rejection'] or 'paired',actual)] += 1
    cross = {}
    for row in shadow['cross']:
        key = row['receipt'],row['acquisition']
        if key in cross or type(row['checks']) is not int or row['checks']<=0:
            raise ValueError('invalid stamped cross-count')
        cross[key] = row['checks']
    receipt_counts,source_counts = Counter(),Counter()
    for (before,after),n in cross.items():
        receipt_counts[before] += n
        source_counts[after] += n
    if (dict(receipt_counts)!=receipt['counts'] or dict(source_counts)!=shadow['counts']
            or any(cross.get(k,0)<n for k,n in subset.items())
            or len(shadow['tail'])==receipt['checks'] and dict(subset)!=cross):
        raise ValueError('stamped cross-counts are not consistent with checked rows')
    contrast = shadow['receipt_skew_contrast']
    count = cross.get(('receipt_skew','paired'),0)
    if bool(contrast)!=bool(count):
        raise ValueError('missing receipt-skew comparison witness')
    if contrast:
        row,legacy = contrast['acquisition'],contrast['receipt']
        if grade(row,legacy)!='paired' or legacy['rejection']!='receipt_skew':
            raise ValueError('invalid receipt-skew comparison witness')
        contrast = dict(receipt_skew_s=abs(legacy['pose_receipt_s']-legacy['joint_receipt_s']),
            acquisition_skew_ns=abs(row['source_ns']-row['joint_stamp_ns']),
            transport_ns=row['source_ros_receipt_ns']-row['source_ns'])
    return dict(counts=shadow['counts'],eligible_when_receipt_skew=count,contrast=contrast,
        transport_at_end=shadow['transport_at_end'],used_for_control=False)


def audit_deferred(shadow,receipt,expected_world):
    result = audit(shadow,receipt,expected_world)
    queue = shadow['transport_at_end']
    if (queue['policy']!='bounded_deferred_acquisition_v1' or queue['used_for_control']
            or queue['minimum_delay_ns']!=DELAY_NS or queue['queue_limit']!=QUEUE_LIMIT
            or not 0<=queue['pending']<=QUEUE_LIMIT
            or queue['enqueued']!=queue['delivered']+queue['pending']+queue['dropped']
            or result['counts'].get('paired',0)
            or queue['delivered'] and queue['minimum_actual_delay_ns']<DELAY_NS):
        raise ValueError('deferred source age, causality or delivery inventory differs')
    previous = 0
    for row in shadow['tail']:
        if row['source_ns'] is None:
            continue
        if (row['deferred_sequence']<previous or row['source_ros_receipt_ns']<
                max(row['origin_ros_receipt_ns'],row['source_ns'])+DELAY_NS
                or row['source_ros_receipt_ns']>row['ros_ns'] or row['source_rejection'] is None):
            raise ValueError('deferred shadow did not preserve a stale source stamp')
        previous = row['deferred_sequence']
    return result
