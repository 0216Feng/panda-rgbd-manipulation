"""Recompute the online candidate verdict from retained clouds and measured clocks."""
import argparse
from math import dist
from pathlib import Path

from audit_live_silhouette import audit as audit_observations
from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic
from reference_lease import ReferenceLease, baseline_from_audit


def replay(events,reference,depth,rgb):
    if not events or events[0]['event']!='start' or events[-1]['event']!='stop':
        raise ValueError('expected complete online lifecycle')
    lease = ReferenceLease(enabled=True)
    floor = events[0]['ros_ns']
    lease.start(reference,floor)
    wall = -1
    last_observation_wall = None
    for event in events:
        now = event['ros_ns']
        if event['wall_ns']<=wall:
            raise ValueError('monotonic witness time did not increase')
        wall = event['wall_ns']
        if event['event']=='observation':
            rgb_stamp,*stamps = event['stamps_ns']
            pair,shape = depth[tuple(stamps)],rgb[rgb_stamp]
            expected = pair.get('center_m') if pair['valid'] else None
            actual = event['center_m']
            if ((actual is None)!=(expected is None) or (actual is not None and dist(actual,expected)>1e-9)
                    or event['overhead_refused']!=(shape.get('reason')=='incomplete_or_incompatible_silhouette')
                    or not 0<event['processing_wall_ns']<=event['wall_ns']):
                raise ValueError('online inference does not match retained sensor evidence')
            lease.observe(now,event['stamps_ns'],expected,overhead_refused=event['overhead_refused'])
            last_observation_wall = wall
        elif event['event']=='wall_expiry':
            if (last_observation_wall is None or wall-last_observation_wall<499_000_000
                    or not 500_000_000<=event['wall_since_update_ns']<=wall):
                raise ValueError('wall timeout not supported by the recorded timer')
            lease.observe(now,None,None,overhead_refused=False)
        elif event['event']=='physical_target_moved':
            lease.revoke_physical_movement()
        if any(event[k]!=v for k,v in lease.snapshot(now).items()):
            raise ValueError('online reference verdict does not replay')
    candidate = next((event for event in events if event['state']=='CANDIDATE'),None)
    return dict(acquired=candidate is not None,
                acquisition_sim_ns=candidate['ros_ns']-floor if candidate else None,
                acquisition_wall_ns=candidate['wall_ns'] if candidate else None,
                max_processing_wall_ns=max((e['processing_wall_ns'] for e in events if e['event']=='observation'),
                                           default=None),
                terminal=events[-1]['state'],reason=events[-1]['reason'])


def verify_pause(events):
    markers = [(index,row) for index,row in enumerate(events)
               if row['event'] in ('pause_ack','wall_expiry','resume_ack')]
    if [row['event'] for _,row in markers]!=['pause_ack','wall_expiry','resume_ack']:
        raise ValueError('missing pause, expiry or resume witness')
    (a,pause),(b,revoke),(c,resume) = markers
    if (b!=a+1 or c!=b+1 or pause['state']!='CANDIDATE' or revoke['state']!='REVOKED'
            or revoke['reason']!='missing_observation' or resume['state']!='REVOKED'
            or pause['ros_ns']!=revoke['ros_ns'] or resume['ros_ns']<=pause['ros_ns']
            or not pause['wall_ns']<revoke['wall_ns']<resume['wall_ns']):
        raise ValueError('paused-clock revocation or resume evidence differs')
    return dict(frozen_sim_ns=pause['ros_ns'], pause_ack_to_revoke_wall_ns=revoke['wall_ns']-pause['wall_ns'],
                last_good_to_revoke_wall_ns=revoke['wall_since_update_ns'],
                resumed_sim_ns=resume['ros_ns'])


def verify_outage(events):
    markers = [(i,e) for i,e in enumerate(events)
               if e['event'] in ('bridge_stopped','outage_observed','bridge_resumed')]
    if [e['event'] for _,e in markers]!=['bridge_stopped','outage_observed','bridge_resumed']:
        raise ValueError('missing isolated outage, revocation or resumption')
    (a,start),(b,outage),(c,resume) = markers
    revoked = events[a+1:b]
    if (len(revoked)!=1 or revoked[0]['event'] not in ('wall_expiry','tick') or b+1!=c
            or start['state']!='CANDIDATE' or any(e['state']!='REVOKED' for e in (revoked[0],outage,resume))
            or not start['ros_ns']<outage['ros_ns']<=resume['resume_floor_ns']<resume['ros_ns']
            or outage['fresh_oblique_ns'] or not outage['fresh_near_top_ns'] or not resume['fresh_oblique_ns']
            or any(not start['ros_ns']<t<=outage['ros_ns'] for t in outage['fresh_near_top_ns'])
            or any(not resume['resume_floor_ns']<t<=resume['ros_ns'] for t in resume['fresh_oblique_ns'])):
        raise ValueError('outage timing or stream evidence differs')
    return dict(outage_to_revoke_wall_ns=revoked[0]['wall_ns']-start['wall_ns'],
                outage_to_revoke_sim_ns=revoked[0]['ros_ns']-start['ros_ns'],
                fresh_near_top_during_outage=len(set(outage['fresh_near_top_ns'])),
                fresh_oblique_after_resume=len(set(resume['fresh_oblique_ns'])),
                terminal_reason=revoked[0]['reason'])


def audit(run,source):
    plan = read(run/'plan.json')
    shifted = plan.get('target_shift_sim',False)
    if plan.get('observe_live_lease') is not True or plan.get('reliable_observation_depth') is not True:
        raise ValueError('expected declared Reliable online diagnostic')
    if shifted:
        from audit_simulator_target_shift import audit as audit_shift
        movement = audit_shift(run,source)
        observed = movement['comparison']
    else:
        observed = audit_observations(run,source)
        movement = None
    record = read(run/'live_reference_lease.json')
    reference = baseline_from_audit(observed)
    phase = observed['depth']['stages']['endpoint']
    if (record['reference_m']!=reference or record['used_for_control'] or record['closure_authorized']
            or record['events'][0]['ros_ns']!=phase['pairing']['floor_ns']):
        raise ValueError('record and offline reference or window differ')
    summary = replay(record['events'],reference,
        {tuple(p['stamps_ns']):p for p in phase['report']['pairs']},
        {r['stamp_ns']:r for r in observed['endpoint_rgb']})
    pause = verify_pause(record['events']) if plan.get('pause_lease_world') else None
    outage = verify_outage(record['events']) if plan.get('interrupt_oblique_bridge') else None
    return dict(policy='online_reference_timing_audit_v1',summary=summary,events=record['events'],
                target_displacement_m=movement['measured_delta_xyz_m'] if movement else None,
                record_sha256=digest(run/'live_reference_lease.json'),
                result_sha256=digest(run/'result.json'),
                **({'paused_clock':pause} if pause else {}),
                **({'oblique_bridge_outage':outage} if outage else {}),
                used_for_control=False,closure_authorized=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run,args.source)
    atomic(args.output,result)
    print(result['summary'])
