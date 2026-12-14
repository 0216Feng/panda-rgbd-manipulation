#!/usr/bin/env python3
"""Replay a held-dispatch refusal and compare simulation, DDS and receipt clocks."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.held_state_window import ContactContinuityError,MAX_GAP_NS,coherent_snapshot
from panda_manipulation.held_dispatch import loaded_phase
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.finger_contact_geometry import collision_names,task_contact_profile
from panda_manipulation.postplan_hold import TARGET


def _delta(a,b,field):
    x,y=a[field],b[field]
    if not all(type(v) is int and v>0 for v in (x,y)) or y<=x:
        raise ValueError('missing or non-advancing '+field)
    return y-x


def _clocks(a,b):
    return dict(simulation_delta_ns=_delta(a,b,'stamp_ns'),dds_publication_delta_ns=_delta(a,b,'source_time_ns'),
                reader_receipt_delta_ns=_delta(a,b,'wall_ns'),sequence_delta=_delta(a,b,'sequence'))


def replay(capture):
    """Derive evidence about where a gap is visible, never infer physical contact inside it."""
    task=capture['pipeline_result']
    event,=[event for event in task['arm_timing_events']
            if (event.get('late_held_dispatch') or {}).get('contact_refusal')]
    hold=event['late_held_dispatch']
    witness=hold['contact_refusal']
    step=event['step']
    if (capture['final_state']!='FAILED' or task['final_state']!='FAILED'
            or hold['status']!='REFUSED' or hold['commands']!=0 or witness['kind']!='monotonic_receipt'
            or loaded_phase(step)!=hold.get('phase') or loaded_phase(step) is None
            or event.get('controller_commanded') is not False
            or any(e['stage']==step and e['transport_attempted'] for e in task['arm_action_deadline_events'])
            or task['failure_reason']!='late held dispatch refused: '+hold['reason']):
        raise ValueError('not an owned receipt-gap refusal before dispatch')
    try:
        coherent_snapshot(hold['raw'],**hold['evidence'])
    except ContactContinuityError as error:
        if error.witness!=witness or str(error)!=hold['reason']:
            raise ValueError('raw interval does not reproduce the retained refusal') from error
    else:
        raise ValueError('archive reports a discontinuity in a continuous interval')
    raw=hold['raw']
    by_seq={row['sequence']:row for row in raw['contacts']}
    before,after=(by_seq[witness[name]] for name in ('previous_sequence','following_sequence'))
    deltas=_clocks(before,after)
    if (deltas['reader_receipt_delta_ns']!=witness['receipt_delta_ns']
            or deltas['simulation_delta_ns']!=witness['source_delta_ns'] or deltas['sequence_delta']!=1):
        raise ValueError('selected contacts do not match the rejected interval')
    pose_pub=hold['evidence']['expected_publishers']['pose']
    lower,upper=before['wall_ns'],after['wall_ns']
    earlier=[r for r in raw['poses'] if r['publisher']==pose_pub and r['wall_ns']<=lower]
    later=[r for r in raw['poses'] if r['publisher']==pose_pub and r['wall_ns']>=upper]
    interior=[r for r in raw['poses'] if r['publisher']==pose_pub and lower<r['wall_ns']<upper]
    bracket=None
    if earlier and later:
        a=max(earlier,key=lambda row:row['wall_ns']);b=min(later,key=lambda row:row['wall_ns'])
        bracket=dict(_clocks(a,b),observations_inside_gap=len(interior))
    gc=hold.get('gc_preparation')
    encode=[r['server_encode_ns'] for r in hold.get('wire_reads',[])]
    decode=[r['decode_ns'] for r in hold.get('wire_reads',[])]
    expected={frozenset((TARGET,name)) for name in collision_names(task_contact_profile(task))}
    return dict(policy='held_contact_publication_gap_replay_v1',stage=step,controller_commanded=False,failed=True,
                threshold_ns=MAX_GAP_NS,contact=witness,clocks=deltas,related_pose=bracket,
                contact_anchors=[{k:r[k] for k in ('sequence','stamp_ns','source_time_ns','wall_ns')}
                                 for r in (before,after)],
                publication_gap_already_over_limit=deltas['dds_publication_delta_ns']>MAX_GAP_NS,
                receipt_minus_publication_delta_ns=deltas['reader_receipt_delta_ns']-deltas['dds_publication_delta_ns'],
                bracket_contacts_bilateral=all(r['complete'] and {frozenset(p) for p in r['pairs']}==expected
                                               for r in (before,after)),
                gc_finished_before_gap=(gc['end_ns']<=lower) if gc else None,
                largest_reader_encode_ns=max(encode,default=None),largest_python_decode_ns=max(decode,default=None),
                interval_contact_state='unobserved',upstream_cause='not_identified',formal_slots=0)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    raw=args.result.read_bytes()
    report=dict(replay(json.loads(raw)),capture_sha256=sha256(raw).hexdigest())
    atomic(args.output,report)
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
