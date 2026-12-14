"""Observe a stationary handoff after an executed stage; no action or scene mutation."""
from copy import deepcopy
from math import isfinite
import time
from .start_scene_admission import JointReadbackError,NAMES
from .velocity_limited_descent import MAX_AGE,check_feedback


TRANSFER_CLOCK_ENTRY = 'checked_transfer_wait_for_one_tick_entry_v1'


def _prior_transfer_executed(timing,step):
    from .outside_route import CARRY_STEPS

    previous=CARRY_STEPS[CARRY_STEPS.index(step)-1]
    rows=[r for r in timing if r.get('step')==previous]
    return len(rows)==1 and rows[0].get('controller_commanded') is True and rows[0].get('executed') is True


def transfer_clock_entry_allowed(policy,origin,owned_dispatch,phase,step,timing):
    from .outside_route import CARRY_STEPS
    from .qualified_python_success import POLICY
    return (policy==POLICY and origin is True and owned_dispatch is True and phase=='ATTACHED_TRANSFER'
            and step in CARRY_STEPS[1:] and _prior_transfer_executed(timing,step))


def check_transfer_clock_entry(event, entry):
    from .joint_refusal import check_reading
    from .outside_scene_handoff import ORIGIN_CLOCK_STEP_NS

    at=entry['discarded_at'];began=event['started']
    witness=entry['discarded'];sample=entry['joint']
    check_reading(witness,'initial joints are future-dated')
    if (entry['policy']!=TRANSFER_CLOCK_ENTRY or witness['age_ns']!=-ORIGIN_CLOCK_STEP_NS
            or not began<=at<=began+MAX_AGE or event['commands']!=0 or event['moving']
            or sample['names']!=NAMES or sample['stamp_ns']!=witness['stamp_ns']
            or not 0.<=at-sample['received_monotonic_s']<=MAX_AGE
            or len(sample['positions'])!=9 or len(sample['velocities'])!=9
            or not all(map(isfinite,sample['positions']+sample['velocities']))
            or any(abs(v)>lim for v,lim in zip(sample['velocities'],[.02]*7+[.002]*2,strict=True))
            or any(type(entry[k]) is not int or entry[k]<0 for k in ('scene_revision','joint_fault_revision','pose_fault_revision'))):
        raise ValueError('future transfer entry is not a one-tick stationary receipt in the original window')
    replacement=entry.get('replacement')
    reads=event['scene_reads']
    if replacement is None:
        if event['status']!='REFUSED' or reads:
            raise ValueError('future transfer entry advanced before fresh feedback')
        return
    check_feedback(replacement)
    if (not at<replacement['received_monotonic_s']<=replacement['observed_monotonic_s']<=began+MAX_AGE
            or not witness['stamp_ns']<=round(replacement['ros_now_s']*1e9)
            or abs(replacement['observed_monotonic_s']-replacement['received_monotonic_s']-replacement['receipt_age_s'])>1e-8
            or abs(replacement['ros_now_s']-replacement['stamp_ns']/1e9-replacement['header_age_s'])>1e-8
            or (reads and reads[0]['before']!=replacement)):
        raise ValueError('new transfer feedback did not follow the discarded receipt')
    check_progress(sample['positions'],witness['stamp_ns'],replacement['stamp_ns'],replacement['positions'])


def _discard_transfer_clock_entry(node,event,witness,journal,at):
    message=node.latest_joint_state
    if len(message.name)!=9 or set(message.name)!=set(NAMES) or len(message.position)!=9 or len(message.velocity)!=9:
        raise ValueError('future transfer entry lacks complete joint feedback')
    indices=[message.name.index(name) for name in NAMES]
    sample=dict(names=NAMES, positions=[message.position[i] for i in indices],
                velocities=[message.velocity[i] for i in indices],
                stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                received_monotonic_s=node.latest_joint_state_received_monotonic_s)
    entry=dict(policy=TRANSFER_CLOCK_ENTRY,discarded=deepcopy(witness),discarded_at=at,joint=sample,
               scene_revision=journal.scene_revision,joint_fault_revision=journal.joint_fault_revision,
               pose_fault_revision=journal.pose_fault_revision)
    check_transfer_clock_entry(dict(event,status='REFUSED'),entry)
    return entry


def moving_sample(node,err):
    msg=node.latest_joint_state
    if len(msg.name)!=9 or set(msg.name)!=set(NAMES) or len(msg.position)!=9 or len(msg.velocity)!=9:
        raise ValueError('handoff requires complete unambiguous nine-joint feedback')
    q=[msg.position[msg.name.index(n)] for n in NAMES];v=[msg.velocity[msg.name.index(n)] for n in NAMES]
    stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    age=(node.get_clock().now().nanoseconds-stamp)*1e-9
    wall=time.monotonic()-node.latest_joint_state_received_monotonic_s
    if (not all(map(isfinite,q+v)) or stamp<=0 or not 0<=age<=MAX_AGE or not 0<=wall<=MAX_AGE or
            err.joint not in NAMES or abs(v[NAMES.index(err.joint)])<=(.02 if NAMES.index(err.joint)<7 else .002)):
        raise ValueError('invalid moving handoff observation')
    return dict(stamp_ns=stamp,positions=list(q),velocities=list(v),joint=err.joint,header_age_s=age,receipt_age_s=wall)


def check_progress(first,previous,stamp,positions):
    if stamp<=previous:raise ValueError('stationary handoff needs advancing joint stamp')
    if any(abs(a-b)>limit for a,b,limit in zip(first,positions,[.005]*7+[.001]*2,strict=True)):
        raise ValueError('handoff motion exceeds measured start drift limits')


def _clock_scope(policy, origin, phase, step):
    from .qualified_python_success import POLICY
    return (policy == POLICY and origin and phase == 'ATTACHED_DESCENT'
            and step.startswith('cartesian_place_descent_stage_'))


def replay_handoffs(task):
    live={r['step']:r for r in task['outside_live_events']}
    graph=task.get('scene_authority_graph')
    initial_graph=task.get('initial_scene_graph_reobservation')
    if graph is not None and 'empty_graph_reobservation' in graph and initial_graph!=graph:
        raise ValueError('initial scene graph reobservation receipt differs')
    if initial_graph is not None:
        if task.get('fixed_pad_diagnostic') is not True or task.get('use_scene_origin') is not True:
            raise ValueError('empty graph reobservation outside protected initial scene scope')
        from .outside_scene_handoff import validate_scene_graph_resume
        validate_scene_graph_resume(initial_graph,task['start_scene_admission'])
    if task.get('use_scene_origin') and (task['outside_handoffs'] or task['final_state']=='SUCCESS'):
        from .outside_scene_handoff import ORIGIN
        g=task['scene_authority_graph']
        if (g['providers'][ORIGIN]!=['/move_group'] or len(g['providers']['/get_planning_scene'])!=1 or
                g['per_rpc_authenticated'] is not False or not isfinite(g['elapsed_s']) or g['elapsed_s']<0):
            raise ValueError('missing unique scene service graph observation')
    events=task['outside_handoffs'];steps=[r['step'] for r in events]
    if len(events)>10 or len(set(steps))!=len(steps) or not set(live)<=set(steps):
        raise ValueError('stationary handoff inventory differs')
    for i,r in enumerate(events):
        wait=r.get('fresh_entry')
        if wait is not None:
            if not task.get('fresh_handoff_entry'):raise ValueError('unexpected handoff entry wait')
            replay_fresh_entry(r,wait)
        clock_entry=r.get('transfer_clock_entry')
        if clock_entry is not None:
            from .qualified_python_success import FIELD
            if (wait is not None or not task.get('require_scene_handoff') or not task.get('settled_transfer_handoff')
                    or not transfer_clock_entry_allowed((task.get(FIELD) or {}).get('policy'),
                         task.get('use_scene_origin'),task.get('enable_held_dispatch'),r['phase'],r['step'],
                         task['arm_timing_events'])):
                raise ValueError('unexpected transfer clock entry outside the guarded later transfer')
            check_transfer_clock_entry(r,clock_entry)
        clock_policy=r.get('producer_clock_policy')
        if clock_policy is not None:
            from .qualified_python_success import DESCENT_CLOCK_POLICY,FIELD
            qualified=(task.get(FIELD) or {}).get('policy')
            if (clock_policy!=DESCENT_CLOCK_POLICY or not task.get('require_scene_handoff')
                    or not _clock_scope(qualified,task.get('use_scene_origin'),r['phase'],r['step'])):
                raise ValueError('unexpected ordinary descent clock confirmation policy')
        if task.get('require_scene_handoff'):
            from .outside_scene_handoff import CLOCK_UNCONFIRMED,replay_scene
            if clock_policy is not None and (wait is not None or r['moving']) and any(
                    entry['status']==CLOCK_UNCONFIRMED for entry in r['scene_reads']):
                raise ValueError('ordinary descent clock confirmation lacked a stationary unbroken owner window')
            replay_scene(r,task,allow_clock_confirmation=clock_policy is not None,
                         strict_clock_followup=clock_policy is not None)
        if r['commands']!=0 or r['phase']!=('ATTACHED_TRANSFER' if r['step'].startswith('cartesian_pre_place_transfer_stage_') else 'ATTACHED_DESCENT'):
            raise ValueError('unexpected handoff phase or command')
        seen=r['moving']
        for j,s in enumerate(seen):
            if (len(s['velocities'])!=9 or len(s['positions'])!=9 or not all(map(isfinite,s['positions']+s['velocities']))
                    or not 0<=s['header_age_s']<=MAX_AGE or not 0<=s['receipt_age_s']<=MAX_AGE or s['stamp_ns']<=0
                    or abs(s['velocities'][NAMES.index(s['joint'])])<=(.02 if s['joint'] in NAMES[:7] else .002)):
                raise ValueError('invalid moving handoff witness')
            if j:check_progress(seen[0]['positions'],seen[j-1]['stamp_ns'],s['stamp_ns'],s['positions'])
        if r['status']=='REFUSED' and i==len(events)-1 and task['final_state']=='FAILED' and r['step'] not in live:continue
        if r['status']!='ACCEPTED' or not 0<=r['elapsed_s']<=MAX_AGE:raise ValueError('invalid stationary handoff verdict')
        fb=r['accepted'];check_feedback(fb)
        if seen:check_progress(seen[0]['positions'],seen[-1]['stamp_ns'],fb['stamp_ns'],fb['positions'])
        if r['step'] in live and fb!=live[r['step']]['feedback']:raise ValueError('handoff differs from route generation feedback')
    if task['final_state']=='SUCCESS' and steps!=list(live):raise ValueError('missing completed handoff')


def check_expired_entry(old, at, began):
    from .start_scene_admission import MAX_AGE_S
    if (old['names']!=NAMES or type(old['stamp_ns']) is not int or old['stamp_ns']<=0
            or len(old['positions'])!=9 or len(old['velocities'])!=9 or not all(map(isfinite,old['positions']+old['velocities']))
            or any(abs(v)>lim for v,lim in zip(old['velocities'],[.02]*7+[.002]*2))
            or old['timestamps_rewritten'] is not False or old['positions_rewritten'] is not False
            or not all(0<=old[k]<=MAX_AGE_S for k in ('receipt_age_s','header_age_s'))
            or not MAX_AGE<max(old['header_age_s'],old['receipt_age_s'])
            or not began<=old['observed_monotonic_s']<=at<=began+MAX_AGE
            or abs(old['observed_monotonic_s']-old['received_monotonic_s']-old['receipt_age_s'])>1e-8
            or abs(old['ros_now_s']-old['stamp_ns']/1e9-old['header_age_s'])>1e-8):
        raise ValueError('discarded entry was not a stationary age-only refusal')


def replay_fresh_entry(event,wait):
    old=wait['discarded'];at=wait['discarded_at'];began=event['started']
    if event['commands']!=0:raise ValueError('discarded entry was not a stationary age-only refusal')
    check_expired_entry(old,at,began)
    fb=wait.get('replacement')
    if fb is None:
        if event['status']!='REFUSED' or event.get('scene_reads'):raise ValueError('advanced without new entry')
        return
    check_feedback(fb)
    if (not at<fb['received_monotonic_s']<=fb['observed_monotonic_s']<=began+MAX_AGE or
            fb['received_monotonic_s']<=old['received_monotonic_s']):
        raise ValueError('replacement not received after refusal within deadline')
    check_progress(old['positions'],old['stamp_ns'],fb['stamp_ns'],fb['positions'])
    reads=event.get('scene_reads',[])
    if reads and reads[0]['before']!=fb:raise ValueError('new scene read did not use replacement')
    if event['status']=='ACCEPTED' and not reads:raise ValueError('accepted without new scene read')
    if event['status']=='ACCEPTED':raise ValueError('fresh-entry diagnostic cannot authorize a route')
    if wait.get('matched_no_dispatch') and (event['status']!='REFUSED' or not reads or reads[-1]['status']!='MATCHED'):
        raise ValueError('fresh-entry diagnostic lacks final scene match and refusal')


def await_owned(node,step,observe,ready,*,now=time.monotonic):
    from rclpy.clock import Clock,ClockType
    from .outside_scene_handoff import LOCAL_CLOCK_DISCARDED,ORIGIN_CLOCK_STEP_NS
    from .velocity_limited_descent import ExpiredHandoffFeedback
    session=node.payload_contact_session
    if session is None or session.busy or session.phase not in ('ATTACHED_TRANSFER','ATTACHED_DESCENT') or len(node.outside_handoffs)>=10:
        node.finish_failed('outside stationary handoff: invalid held phase or stage inventory');return
    owner=deepcopy(session.expected);phase=session.phase
    start=now();timer=None;finished=False
    event=dict(step=step,phase=phase,started=start,moving=[],status='PENDING',commands=0)
    node.outside_handoffs.append(event)
    gate=None
    strict_clock=False
    recover_transfer_clock=False
    if getattr(node,'require_scene_handoff',False):
        from .outside_scene_handoff import SceneAgreement
        strict_clock=_clock_scope(getattr(node,'qualified_python_success_path',None),
                                  getattr(node,'use_scene_origin',False),phase,step)
        if strict_clock:
            from .qualified_python_success import DESCENT_CLOCK_POLICY
            event['producer_clock_policy']=DESCENT_CLOCK_POLICY
            gate=SceneAgreement(node,event,owner,allow_clock_confirmation=True,strict_clock_followup=True)
        else:
            gate=SceneAgreement(node,event,owner)
            recover_transfer_clock=(getattr(node,'held_dispatch_inputs',None) is not None and
                transfer_clock_entry_allowed(getattr(node,'qualified_python_success_path',None),
                    getattr(node,'use_scene_origin',False),getattr(node,'enable_held_dispatch',False),
                    phase,step,getattr(node,'arm_timing_events',[])))
    def stop():
        nonlocal finished
        finished=True
        if gate is not None:gate.close()
        if timer is not None:
            timer.cancel();node.destroy_timer(timer)
    def poll():
        nonlocal timer
        if finished:return
        if not node.active:
            stop();return
        try:
            node.computation_budget.check()
            if not 0<=now()-start<=MAX_AGE:raise ValueError('stationary handoff exceeded 150 ms')
            if node.payload_contact_session is not session or session.busy or session.phase!=phase or session.expected!=owner:
                raise ValueError('handoff payload owner or contact phase changed')
            if (strict_clock or recover_transfer_clock) and session.events[-1]['sequence']!=event['scene_owner_sequence']:
                raise ValueError('handoff payload owner transaction changed')
            clock_entry=event.get('transfer_clock_entry')
            if clock_entry is not None:
                journal=node.held_dispatch_inputs
                if any(getattr(journal,key)!=clock_entry[key] for key in
                       ('scene_revision','joint_fault_revision','pose_fault_revision')):
                    raise ValueError('held feedback or scene changed during transfer clock reacquisition')
                if 'replacement' not in clock_entry:
                    clock_now=node.get_clock().now().nanoseconds
                    if clock_now<clock_entry['discarded']['now_ns']:
                        raise ValueError('transfer clock regressed after discarding a future entry')
                    if (clock_now<clock_entry['discarded']['stamp_ns'] or
                            node.latest_joint_state_received_monotonic_s<=clock_entry['discarded_at']):
                        return
            wait=event.get('fresh_entry')
            if wait is not None and 'replacement' not in wait:
                if node.latest_joint_state_received_monotonic_s<=wait['discarded_at']:return
            reads=event.get('scene_reads')
            local_clock=bool(strict_clock and reads and reads[0]['status']==LOCAL_CLOCK_DISCARDED)
            if local_clock:
                gate.validate_local_clock_scope()
                if gate.waiting_local_clock():
                    discard=reads[0]['discarded_clock']; witness=discard['witness']
                    clock_now=node.get_clock().now().nanoseconds
                    if clock_now<witness['now_ns']:
                        raise ValueError('descent clock regressed after discarding a future sample')
                    if (clock_now<witness['stamp_ns'] or
                            node.latest_joint_state_received_monotonic_s<=discard['at']):return
            try:
                captured=observe()
            except ExpiredHandoffFeedback as err:
                if (not getattr(node,'fresh_handoff_entry',False) or gate is None or event.get('scene_reads')
                        or wait is not None or clock_entry is not None or event['moving']
                        or event.get('scene_endpoint')!='/move_group/read_scene_origin'):
                    raise
                event['fresh_entry']=dict(discarded=err.feedback,discarded_at=now())
                if timer is None:timer=node.create_timer(.005,poll,clock=Clock(clock_type=ClockType.STEADY_TIME))
                return
            except JointReadbackError as err:
                if (strict_clock and not local_clock and err.reason=='future_joint_stamp'
                        and gate.try_discard_local_clock(err.witness,now())):
                    if timer is None:timer=node.create_timer(.005,poll,clock=Clock(clock_type=ClockType.STEADY_TIME))
                    return
                if local_clock:raise
                if (recover_transfer_clock and clock_entry is None and wait is None and not event['moving']
                        and not event['scene_reads'] and err.reason=='future_joint_stamp'
                        and isinstance(err.witness,dict) and err.witness.get('age_ns')==-ORIGIN_CLOCK_STEP_NS):
                    event['transfer_clock_entry']=_discard_transfer_clock_entry(
                        node,event,err.witness,node.held_dispatch_inputs,now())
                    if timer is None:timer=node.create_timer(.005,poll,clock=Clock(clock_type=ClockType.STEADY_TIME))
                    return
                if clock_entry is not None:raise
                if wait is not None and 'replacement' not in wait:raise
                if err.reason!='moving_joint':raise
                if strict_clock and gate.clock_confirmation_used:
                    raise ValueError('movement interrupted ordinary descent clock confirmation') from err
                row=moving_sample(node,err);seen=event['moving']
                if not seen or row['stamp_ns']!=seen[-1]['stamp_ns']:
                    if seen:check_progress(seen[0]['positions'],seen[-1]['stamp_ns'],row['stamp_ns'],row['positions'])
                    seen.append(row)
                elif row['positions']!=seen[-1]['positions'] or row['velocities']!=seen[-1]['velocities']:
                    raise ValueError('moving observation changed at the same stamp')
                if timer is None:timer=node.create_timer(.005,poll,clock=Clock(clock_type=ClockType.STEADY_TIME))
                return
            fb=captured[2];check_feedback(fb)
            if clock_entry is not None and 'replacement' not in clock_entry:
                replacement=dict(clock_entry,replacement=deepcopy(fb))
                check_transfer_clock_entry(event,replacement)
                clock_entry.update(replacement=replacement['replacement'])
            if wait is not None and 'replacement' not in wait:
                replay_fresh_entry(event,dict(wait,replacement=fb))
                wait['replacement']=deepcopy(fb)
            if event['moving']:check_progress(event['moving'][0]['positions'],event['moving'][-1]['stamp_ns'],fb['stamp_ns'],fb['positions'])
            if strict_clock and (event['moving'] or wait is not None):
                gate.allow_clock_confirmation=False
            if gate is not None and not gate.poll(fb,now()):
                if timer is None:timer=node.create_timer(.005,poll,clock=Clock(clock_type=ClockType.STEADY_TIME))
                return
            elapsed=now()-start
            if not 0<=elapsed<=MAX_AGE:raise ValueError('stationary handoff exceeded 150 ms')
            if wait is not None:
                wait['matched_no_dispatch']=True
                raise ValueError('fresh handoff entry matched; continuous held-payload evidence required before replanning')
            stop();event.update(status='ACCEPTED',elapsed_s=elapsed,accepted=fb)
        except (ValueError,RuntimeError,KeyError,TypeError,AttributeError) as err:
            if isinstance(err,JointReadbackError) and err.witness is not None:
                event['joint_refusal']=err.witness
            stop();event.update(status='REFUSED',elapsed_s=now()-start,reason=str(err))
            node.finish_failed('outside stationary handoff: '+str(err));return
        ready(captured)
    poll()
