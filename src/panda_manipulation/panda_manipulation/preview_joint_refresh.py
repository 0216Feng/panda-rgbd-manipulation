"""One bounded, pre-planning wait for newer measurements of the same held owner."""
import time
from copy import deepcopy
from math import dist,isfinite,radians

from .computation_budget import BudgetExceeded
from .private_loaded_reverse import LoadedFeedbackStale, verify_anchor

LIMIT_S=.15
FIELD='preview_joint_refresh'


def check_initial(first,anchor):
    if (not all(isfinite(first[k]) and 0<=first[k]<=.5 for k in ('receipt_age_s','header_age_s'))
            or max(first['receipt_age_s'],first['header_age_s'])<=LIMIT_S
            or type(first['stamp_ns']) is not int or type(first['ros_now_ns']) is not int
            or not 0<anchor['feedback']['stamp_ns']<=first['stamp_ns']
            or not anchor['joint_received_monotonic_s']<=first['joint_received_monotonic_s']<=first['checked_monotonic_s']
            or abs((first['ros_now_ns']-first['stamp_ns'])*1e-9-first['header_age_s'])>1e-8
            or abs(first['checked_monotonic_s']-first['joint_received_monotonic_s']-first['receipt_age_s'])>1e-8):
        raise ValueError('preview wait requires a measured, age-only joint refusal')


def validate(record,anchor):
    from .attachment_calibration import reference,rotation_distance
    from .calibrated_suffix import _confirmed
    first=record['initial'];check_initial(first,anchor)
    if (record['maximum_wait_s']!=LIMIT_S or type(record['polls']) is not int or not 0<=record['polls']<=32
            or record['outcome'] not in ('FAILED','INACTIVE','VERIFIED')):
        raise ValueError('invalid preview refresh terminal')
    if record['outcome']!='VERIFIED':
        if 'verified_anchor' in record:raise ValueError('failed preview refresh retained an approval')
        return
    current=record['verified_anchor'];f=current['feedback']
    start,end=first['checked_monotonic_s'],record['ended_monotonic_s'];at=current['captured_monotonic_s']
    sample=current['physical_reference']['sample'];before=anchor['physical_reference']['sample']
    xyz=lambda s:[s['pose']['position'][k] for k in 'xyz']
    if (record['polls']==0 or not 0<=end-start<=LIMIT_S or not start<current['joint_received_monotonic_s']<=at<=end
            or not start<sample['received_monotonic_s']<=at or f['stamp_ns']<=first['stamp_ns']
            or not before['sequence']<=record['initial_payload_sequence']<sample['sequence']
            or reference(sample,at)!=current['physical_reference'] or not _confirmed(anchor,current)
            or abs((current['ros_now_ns']-f['stamp_ns'])*1e-9-f['header_age_s'])>1e-8
            or abs(at-current['joint_received_monotonic_s']-f['receipt_age_s'])>1e-8
            or dist(xyz(sample),xyz(before))>.002 or rotation_distance(sample['pose'],before['pose'])>radians(1.)):
        raise ValueError('preview refresh did not prove fresh unchanged held state')


def refresh(operation, stale, ready, failed, *, now=time.monotonic, verify=verify_anchor):
    from rclpy.clock import Clock, ClockType
    n=operation.node
    if FIELD in operation.audit:
        failed('preview feedback refresh already consumed')
        return
    first=deepcopy(stale.observation)
    record=dict(initial=first,maximum_wait_s=LIMIT_S,outcome='PENDING',polls=0)
    operation.audit[FIELD]=record
    timer=None
    done=False

    def finish(outcome,reason):
        nonlocal done
        done=True
        if timer is not None:
            timer.cancel()
            n.destroy_timer(timer)
        record.update(outcome=outcome,reason=reason,ended_monotonic_s=now())

    def check_owner():
        session=n.payload_contact_session
        if (n.private_loaded_execution is not operation or session.busy or session.phase!='ATTACHED_TRANSFER'
                or session.events[-1]['sequence']!=operation.anchor['source_event_sequence']
                or session.expected!=operation.anchor['source_expected']):
            raise ValueError('held scene or operation changed during preview refresh')
        n.computation_budget.check()

    def time_check():
        if not 0<=now()-first['checked_monotonic_s']<=LIMIT_S:
            raise ValueError('preview feedback refresh deadline exceeded')

    def poll():
        nonlocal timer
        if done:return
        if not n.active:
            finish('INACTIVE','task no longer active')
            return
        try:
            time_check()
            check_owner()
            if record['polls']>=32:raise ValueError('preview refresh poll capacity exceeded')
            record['polls']+=1
            current=None
            try:
                current=verify(n,operation.anchor)
            except LoadedFeedbackStale as error:
                record['last_stale']=deepcopy(error.observation)
            if current is not None:
                f=current['feedback'];sample=current['physical_reference']['sample']
                if (f['stamp_ns']>max(first['stamp_ns'],operation.anchor['feedback']['stamp_ns'])
                        and first['checked_monotonic_s']<current['joint_received_monotonic_s']<=current['captured_monotonic_s']
                        and first['checked_monotonic_s']<sample['received_monotonic_s']<=current['captured_monotonic_s']
                        and sample['sequence']>record['initial_payload_sequence']):
                    if not all(0<=f[k]<=LIMIT_S for k in ('header_age_s','receipt_age_s')):
                        raise ValueError('refreshed sample exceeds original freshness limits')
                    time_check()
                    accepted=dict(record,verified_anchor=current,outcome='VERIFIED',ended_monotonic_s=now())
                    validate(accepted,operation.anchor)
                    finish('VERIFIED','new joint and payload receipts verified against original anchor')
                    if not 0<=record['ended_monotonic_s']-first['checked_monotonic_s']<=LIMIT_S:
                        record.update(outcome='FAILED',reason='preview feedback refresh deadline exceeded')
                        failed(record['reason']);return
                    record['verified_anchor']=current
                    ready()
                    return
            if timer is None:
                timer=n.create_timer(.005,poll,clock=Clock(clock_type=ClockType.STEADY_TIME))
        except (ValueError,KeyError,AttributeError,TypeError,IndexError,BudgetExceeded) as error:
            if done:raise
            finish('FAILED',str(error))
            failed(str(error))

    try:
        check_initial(first,operation.anchor)
        record['initial_payload_sequence']=n.payload_recovery_measurements.samples[-1]['sequence']
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        finish('FAILED',str(error));failed(str(error));return
    poll()
