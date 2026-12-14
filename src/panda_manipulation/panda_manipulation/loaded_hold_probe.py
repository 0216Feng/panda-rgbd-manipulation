"""Opt-in stationary simulated hold; observe existing commands without sending any."""
from copy import deepcopy
from math import isfinite

from .loaded_transfer_watch import (ACQUISITION_CLOCK,RECEIPT_CLOCK,build_for_node,clock_contract,task_clock_binding,
                                    observation_context,replay_sample,SPEC as WATCH_SPEC)
from .shared_hand_execution import FeedbackAdmissionError,feedback_input_errors

POLICY='stationary_loaded_hold_v1'
STEP='held_loaded_contact_probe'
SPEC=dict(duration_s=1.5,initial_wait_s=.15,timer_period_s=.02,
          controller_commanded=False,contact_force_interpreted=False)


def validate_policy(value,watch_policy):
    if value not in ('none',POLICY) or value==POLICY and watch_policy!='owned_loaded_transfer_watch_v1':
        raise ValueError('stationary loaded hold requires the watched carry diagnostic')
    return value


def start(operation,complete):
    from rclpy.clock import Clock,ClockType
    from .computation_budget import BudgetExceeded
    from .private_loaded_reverse import verify_anchor
    node=operation.node
    requested=node.loaded_transfer_now()
    counts=lambda:dict(arm=len(node.arm_action_deadline_events),hand=len(node.gripper_command_history))
    record=dict(policy=POLICY,contract=deepcopy(SPEC),requested_monotonic_s=requested,started_monotonic_s=None,
        completed_monotonic_s=None,source_event_sequence=operation.anchor['source_event_sequence'],
        anchor=deepcopy(operation.anchor),command_counts_before=counts(),command_counts_after=None,
        outcome='PENDING',reason=None,watch=None,maximum_arm_delta_rad=0.,maximum_finger_delta_m=0.)
    operation.audit['stationary_hold']=record
    timer=[None];finished=[False]
    alignment=None
    if getattr(node,'loaded_transfer_pose_clock',RECEIPT_CLOCK)==ACQUISITION_CLOCK:
        from .shared_hold_clock_alignment import HoldJointClockAlignment
        alignment=HoldJointClockAlignment(node)
        record['joint_clock_alignment']=alignment.record

    def stop(outcome,reason=None):
        finished[0]=True
        record.update(outcome=outcome,reason=reason,completed_monotonic_s=node.loaded_transfer_now(),command_counts_after=counts())
        if timer[0] is not None:
            timer[0].cancel();node.destroy_timer(timer[0]);timer[0]=None
        if record['started_monotonic_s'] is not None:node.publish_demo_state(STEP,None,'observed')

    def refuse(reason):
        stop('FAILED',str(reason))
        node.finish_failed('stationary loaded hold: '+str(reason))

    try:
        node.computation_budget.check()
        watch=build_for_node(node)
        record['watch']=watch.record
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
        refuse(error);return

    def tick():
        if finished[0]:return
        if not node.active:stop('ABANDONED','task ended during stationary observation');return
        try:
            node.computation_budget.check()
            if counts()!=record['command_counts_before']:raise ValueError('controller commands changed during hold')
            if alignment is None:
                current=verify_anchor(node,record['anchor'])
            else:
                now=node.loaded_transfer_now()
                if record['started_monotonic_s'] is None and now-requested>SPEC['initial_wait_s']:
                    raise ValueError('fresh stationary hold observation unavailable')
                if record['started_monotonic_s'] is not None and now-watch.last_good_s>WATCH_SPEC['maximum_gap_s']:
                    raise ValueError('stationary hold observation gap while waiting for joint clock')
                current=alignment.observe(lambda receipt:verify_anchor(node,record['anchor'],joint_receipt=receipt))
                if current is None:return
            old=record['anchor']['feedback']['positions'];new=current['feedback']['positions']
            record['maximum_arm_delta_rad']=max(record['maximum_arm_delta_rad'],*(abs(a-b) for a,b in zip(old[:7],new[:7])))
            record['maximum_finger_delta_m']=max(record['maximum_finger_delta_m'],*(abs(a-b) for a,b in zip(old[7:],new[7:])))
            now=node.loaded_transfer_now()
            if record['started_monotonic_s'] is None:
                if not 0<=now-requested<=SPEC['initial_wait_s']:raise ValueError('fresh stationary hold observation unavailable')
                row=watch.sample(preflight=True)
                if row is None:return
                if not row['passed']:raise ValueError('initial held payload pose exceeds original limits')
                now=node.loaded_transfer_now()
                if not 0<=now-requested<=SPEC['initial_wait_s']:
                    raise ValueError('stationary observation missed its initial deadline')
                record['started_monotonic_s']=now
                watch.sent_s=record['started_monotonic_s']  # Receipt floor only; no action exists.
                if watch.acquisition_aligned:
                    watch.mark_acquisition_start(node.get_clock().now().nanoseconds)
                node.publish_demo_state(STEP,None,'observing')
                return
            reason=watch.tick()
            if reason:raise ValueError(reason)
            if now-record['started_monotonic_s']<SPEC['duration_s']:return
            if len(watch.record['samples'])<2:raise ValueError('no fresh samples during stationary hold')
            stop('SUCCESS')
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            if isinstance(error,FeedbackAdmissionError):
                record['joint_feedback_refusal']=error.evidence
            refuse(error);return
        complete()

    timer[0]=node.create_timer(SPEC['timer_period_s'],tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    tick()


def readback_errors(task):
    try:
        policy=validate_policy(task.get('loaded_hold_probe_policy','none'),task.get('loaded_transfer_watch_policy','none'))
        audits=task.get('loaded_reverse_execution_audits',[])
        records=[audit['stationary_hold'] for audit in audits if 'stationary_hold' in audit]
        if policy=='none':
            if records:raise ValueError('unrequested stationary hold')
            return []
        if len(records)>1:raise ValueError('stationary hold repeated')
        if not records:
            if task.get('final_state')=='SUCCESS':raise ValueError('stationary hold result missing')
            return []
        record,=records
        requested=record['requested_monotonic_s'];start_s=record['started_monotonic_s'];ended=record['completed_monotonic_s']
        if (record['policy']!=POLICY or record['contract']!=SPEC or not 0<=requested<=ended
                or record['outcome'] not in ('SUCCESS','FAILED','ABANDONED')):
            raise ValueError('stationary hold policy or timing differs')
        if start_s is not None and not (requested<=start_s<=ended and start_s-requested<=SPEC['initial_wait_s']):
            raise ValueError('hold start clock differs')
        if 'joint_clock_alignment' in record:
            from .shared_hold_clock_alignment import validate_hold_alignment
            if task.get('loaded_transfer_pose_clock')!=ACQUISITION_CLOCK:
                raise ValueError('joint clock catch-up was not requested for this hold')
            validate_hold_alignment(record['joint_clock_alignment'],requested,ended,record['outcome']=='SUCCESS',
                                    record['anchor']['feedback']['positions'])
        if record['outcome']!='SUCCESS':
            if not record['reason'] or task.get('final_state')=='SUCCESS' or any(a['whole_suffix_passed'] for a in audits):
                raise ValueError('failed hold proceeded to transfer')
            refusal=record.get('joint_feedback_refusal')
            if refusal is not None and (record['outcome']!='FAILED'
                    or record['reason']!='shared hand requires complete fresh joint feedback'
                    or not refusal['errors'] or refusal['errors']!=feedback_input_errors(refusal)):
                raise ValueError('hold joint feedback refusal does not recompute')
            return []
        if 'joint_feedback_refusal' in record:
            raise ValueError('successful hold records a feedback refusal')
        audit,=audits
        if (start_s is None or ended-start_s<SPEC['duration_s'] or record['reason'] is not None
                or not 0<=record['maximum_arm_delta_rad']<=.001
                or not 0<=record['maximum_finger_delta_m']<=.0001
                or record['command_counts_before']!=record['command_counts_after']):
            raise ValueError('stationary hold duration, movement or command counts differ')
        before=record['command_counts_before']
        actions=task.get('arm_action_deadline_events',[])
        if (len(actions)<before['arm'] or len(task.get('gripper_command_history',[]))<before['hand']
                or any(requested<=event['sent_monotonic_s']<=ended for event in actions)):
            raise ValueError('arm command occurred inside stationary hold')
        watch=record['watch'];anchor=record['anchor'];proof=audit['pre_transfer_attachment_check']
        clock,binding=task_clock_binding(task)
        contract=clock_contract(clock,binding);floor=watch.get('acquisition_start_ros_ns')
        if (watch['contract']!=contract or watch['context']!=observation_context(proof,anchor)
                or clock==ACQUISITION_CLOCK and (type(floor) is not int or floor<=0)
                or clock==RECEIPT_CLOCK and floor is not None
                or record['source_event_sequence']!=anchor['source_event_sequence'] or watch['trigger'] is not None):
            raise ValueError('stationary hold attachment owner differs')
        rows=watch['samples']
        if len(rows)<2 or not 0<=ended-rows[-1]['steady_s']<=WATCH_SPEC['maximum_gap_s']:
            raise ValueError('stationary hold final receipt missing or stale')
        previous=None
        for index,row in enumerate(rows):
            if (row['preflight'] is not (index==0) or row['steady_s']>ended
                    or index>0 and row['receipt']['steady_s']<start_s
                    or index>0 and floor is not None and row['receipt']['ros_ns']<floor
                    or previous is not None and (
                        row['receipt']['sequence']<=previous['receipt']['sequence']
                        or floor is not None and (row['receipt']['ros_ns']<=previous['receipt']['ros_ns']
                            or row['receipt']['received_ros_ns']<previous['receipt']['received_ros_ns'])
                        or not 0<=row['steady_s']-previous['steady_s']<=WATCH_SPEC['maximum_gap_s'])):
                raise ValueError('stationary hold receipt order/gap differs')
            values=replay_sample(watch['context'],row,contract)
            if not values['passed'] or any(row[key]!=value for key,value in values.items()):
                raise ValueError('stationary hold pose metric differs')
            previous=row
        if not all(isfinite(record[key]) for key in ('maximum_arm_delta_rad','maximum_finger_delta_m')):
            raise ValueError('stationary hold movement is nonfinite')
        return []
    except (ValueError,KeyError,TypeError,IndexError,AttributeError) as error:
        return ['stationary loaded hold evidence: '+str(error)]
