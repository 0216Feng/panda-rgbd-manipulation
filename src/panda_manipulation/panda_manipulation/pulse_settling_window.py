"""Offline scoring of measured settling after a Gazebo hand-axis pulse (no dispatch authority)."""
from math import acos, degrees, dist, isfinite, sqrt
from .passive_joint_window import NS, WINDOW, evaluate
from .settling_disturbance import HAND_PROFILE


def require(ok,why):
    if not ok:raise ValueError(why)


def bounded(rows,start,end):
    return ([r for r in rows if r['wall']<start][-1:]+
            [r for r in rows if start<=r['wall']<=end]+[r for r in rows if r['wall']>end][:1])


def extract(capture,poses,task):
    intervals=task.get('payload_settling_events',[])
    start=round(intervals[0]['started_monotonic_s']*NS) if intervals else None
    out=dict(policy='hand_pulse_passive_v1',start_ns=start,counts=capture.counts)
    for k,rows in [('joints',capture.joints),('contacts',capture.contacts),('poses',poses)]:
        out[k]=bounded(rows,start-150_000_000,start+2*NS) if start else []
    return out


def pose_changes(rows,applied,start,end):
    before=[r for r in rows if r['wall']<=applied]
    observed=[r for r in rows if start<=r['wall']<=end]
    require(before and observed and applied-before[-1]['wall']<=150_000_000,'no fresh pre-pulse pose')
    require(max(b-a for a,b in zip([start]+[r['wall'] for r in observed],
                                   [r['wall'] for r in observed]+[end]))<=100_000_000,'pose sample gap')
    ref=before[-1]
    for r in [ref]+observed:
        require(len(r['xyz'])==3 and len(r['xyzw'])==4 and all(map(isfinite,r['xyz']+r['xyzw'])) and
                abs(sum(x*x for x in r['xyzw'])-1)<.0001,'invalid target pose')
    delta=[dist(ref['xyz'],r['xyz']) for r in observed]
    def angle(q):
        a=ref['xyzw'];dot=sum(x*y for x,y in zip(a,q))
        return degrees(2*acos(min(1.,abs(dot)/sqrt(sum(x*x for x in a)*sum(x*x for x in q)))))
    angles=[angle(r['xyzw']) for r in observed]
    return dict(samples=len(observed),max_translation_m=max(delta),last_translation_m=delta[-1],
                max_rotation_deg=max(angles),last_rotation_deg=angles[-1],
                last_sample_before_end_ms=(end-observed[-1]['wall'])/1e6)


def score(raw,task,pulse):
    result=dict(scope='post-clear wall time, simulation diagnostic only',formal_slots=0,observation='insufficient')
    try:
        require(raw['policy']=='hand_pulse_passive_v1' and pulse['profile']==HAND_PROFILE and pulse['injection_verified']
                and not pulse['injection_errors'],'pulse not independently verified')
        armed,apply,clear=pulse['events']
        require([e['state'] for e in pulse['events']]==['ARMED','APPLIED','CLEARED'] and
                all(e['controller_commanded'] is False for e in pulse['events']),'invalid event lifecycle')
        require(raw['start_ns']==round(armed['trigger']['started_monotonic_s']*NS),'unbound pulse trigger')
        applied=round(apply['monotonic_s']*NS);start=round(clear['monotonic_s']*NS);end=start+WINDOW
        require(raw['start_ns']<applied<start,'pulse clock order')
        arm=task['arm_action_deadline_events'];hands=task['gripper_command_history'];done=task['gripper_execution_results']
        require(arm and hands and [h['stage'] for h in hands]==[d['stage'] for d in done],'incomplete action ledger')
        intervals=[(round(a['sent_monotonic_s']*NS),round(a['completed_monotonic_s']*NS))
                   for a in arm if a['transport_attempted']]
        intervals += [(h['registered_monotonic_ns'],round(d['completed_monotonic_s']*NS)) for h,d in zip(hands,done)]
        require(all(0<a<=b and (b<applied or a>end) for a,b in intervals) and any(b<applied for a,b in intervals),
                'arm or finger action overlaps pulse or observation')
        result.update(no_new_task_commands=True,applied_ns=applied,clear_ns=start,end_ns=end)
        window=dict(anchor='pulse_clear',start_ns=start,end_ns=end,prior_arm_done_ns=max(b for a,b in intervals if b<applied),
                    invalid_capture=False)
        for k,kind in [('joints','joint'),('contacts','contact')]:
            window[k]=bounded(raw[k],start,end)
            cap=raw['counts'][kind]['overflow_ns']
            if any('error' in r for r in window[k]) or (cap is not None and cap<=end):window['invalid_capture']=True
        motion=[r for r in raw['joints'] if applied<=r['wall']<=end and 'error' not in r]
        require(motion,'no measured joint response')
        peak=max(max(map(abs,r['v'][7:])) for r in motion)
        post=[r for r in motion if start<=r['wall']<=end]
        require(post,'no post-clear joint samples')
        excess=[r for r in post if max(map(abs,r['v'][7:]))>.002]
        result.update(peak_finger_m_s=peak,measured_finger_excursion=peak>.002,post_clear_samples=len(post),
                      post_clear_exceedances=len(excess),last_exceedance_ms=(excess[-1]['wall']-start)/1e6 if excess else None)
        result['pose']=pose_changes(raw['poses'],applied,start,end)
        result.update(evaluate(window))
    except (KeyError,TypeError,ValueError,IndexError,OverflowError) as e:result.update(reason=str(e))
    return result
