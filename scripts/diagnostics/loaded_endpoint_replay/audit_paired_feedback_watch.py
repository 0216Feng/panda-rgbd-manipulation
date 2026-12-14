"""Recompute receipt admission and the available tail of the feedback guard."""
from collections import Counter
from math import isclose, isfinite

from paired_feedback_watch import TAIL_LIMIT, rejection


def audit(watch,samples,reason,maximum_gap_s,*,authoritative=True):
    tail = watch['tail']
    counts = watch['counts']
    checks = watch['checks']
    if (watch['policy']!='receipt_pair_watch_v1' or watch['object_acquisition_stamp_available']
            or len(tail)!=min(TAIL_LIMIT,checks) or not tail or sum(counts.values())!=checks
            or any(type(v) is not int or v<=0 for v in counts.values())
            or counts.get('paired',0)!=len(samples)):
        raise ValueError('feedback watch count or policy differs')
    previous,last_wall = None,watch['started_wall_s']
    pose_receipt = None
    tail_counts = Counter()
    inspected_pairs = []
    gap_counts = Counter()
    for row in tail:
        wall,gap,prior_pose = (row[key] for key in (
            'wall_s','since_prior_pair_s','previous_used_pose_receipt_s'))
        if (not all(isfinite(value) for value in (wall,gap,prior_pose)) or wall<last_wall
                or not 0.<=gap<=watch['maximum_pair_gap_s'] or row['rejection']!=rejection(row)
                or previous is not None and not isclose(wall-previous,gap,abs_tol=1e-12)
                or pose_receipt is not None and prior_pose!=pose_receipt):
            raise ValueError('feedback watch chronology or refusal differs')
        last_wall = wall
        previous = wall-gap
        pose_receipt = prior_pose
        refusal = row['rejection']
        tail_counts[refusal or 'paired'] += 1
        if refusal is None:
            previous,pose_receipt = wall,row['pose_receipt_s']
            inspected_pairs.append((row['pose_receipt_s'],row['joint_receipt_s'],row['joint_stamp_ns']))
            gap_counts.clear()
        else:
            gap_counts[refusal] += 1
    matched = [(r['received_monotonic_s'],r['joint_received_monotonic_s'],r['joint_stamp_ns'])
        for r in (samples[-len(inspected_pairs):] if inspected_pairs else [])]
    if (inspected_pairs!=matched or any(counts.get(key,0)<n for key,n in tail_counts.items())
            or len(tail)==checks and (dict(tail_counts)!=counts or
                max(row['since_prior_pair_s'] for row in tail)!=watch['maximum_pair_gap_s'])):
        raise ValueError('feedback watch did not match admitted pairs or counters')
    terminal = tail[-1]
    expired = terminal['rejection'] is not None and terminal['since_prior_pair_s']>maximum_gap_s
    # A simultaneous relative-slip stop takes precedence; other stop reasons cannot mask this timeout.
    if authoritative and (reason=='paired_feedback_timeout')!=expired:
        raise ValueError('terminal pairing timeout is not supported by the samples')
    return dict(counters=counts,maximum_pair_gap_s=watch['maximum_pair_gap_s'],
        terminal_input_rejection=terminal['rejection'],
        ending_gap_tail_counts=dict(gap_counts),
        terminal_pair_gap_s=terminal['since_prior_pair_s'],
        terminal_object_receipt_age_s=terminal['wall_s']-terminal['pose_receipt_s']
            if terminal['pose_receipt_s'] is not None else None,
        terminal_joint_receipt_age_s=terminal['wall_s']-terminal['joint_receipt_s']
            if terminal['joint_receipt_s'] is not None else None,
        terminal_joint_stamp_age_ns=terminal['ros_ns']-terminal['joint_stamp_ns']
            if terminal['joint_stamp_ns'] is not None else None,
        terminal_receipt_skew_s=abs(terminal['pose_receipt_s']-terminal['joint_receipt_s'])
            if terminal['pose_receipt_s'] is not None and terminal['joint_receipt_s'] is not None else None,
        object_clock='receipt_only')
