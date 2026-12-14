"""Native raw-event arm cancellation and independent read-only stationarity."""
from copy import deepcopy
from math import isfinite
from .arm_stop_feedback import PROBE_SPEC,STOP_SPEC,stop_errors
from .hand_stop_feedback import HandStopFeedback,finite
from .hand_cancellation import cancellation_errors
from .arm_action_deadlines import CANCEL_POLICY
from .home_feedback import JOINT_NAMES
from .shared_hand_execution import readback_errors as hand_errors,audit_samples
from .shared_arm_timing import native_readback_errors as timing_errors
from .computation_budget import POLICY as BUDGET_POLICY,result_readback_errors
from .controlled_target_snapshot import native_readback_errors as target_errors
from .arm_stop_clock import ClockAlignedStop

REASON='move to pick: development arm motion cancellation probe'


def probe_errors(native):
    try:
        expected=dict(final_state='FAILED',native_arm_cancel_probe=True,execute_task_requested=True,
            execution_performed=True,physical_execution_verified=False,controller_stop_unconfirmed=False,
            cancellation_acknowledged=True,cancellation_terminal_confirmed=True,
            execution_stage='move to pick',executed_stage_names=['open gripper'],executed_home_verified=False,
            execution_validated_arm_stages=1,current_task_audit_passed=True,geometry_validation_passed=True,
            measured_start_verified=True,detected_center_verified=False,controlled_live_guard_verified=True,
            target_effective_source='controlled_rgbd_control_snapshot',payload_contact_phase='READY_WORLD',
            native_recovery_attempt=0,computation_budget_policy=BUDGET_POLICY,failure_reason=REASON,reason=REASON)
        mismatch=[k for k,v in expected.items() if native[k]!=v or type(native[k]) is not type(v)]
        if mismatch:raise ValueError('native first-arm-only failed scope differs: '+', '.join(mismatch))
        if native['native_arm_cancel_probe_contract']!=PROBE_SPEC:raise ValueError('native arm trigger contract differs')
        from .hand_effort_runtime import POLICY as effort_policy
        bounded=native.get('gripper_execution_policy')==effort_policy
        if bounded:
            from .native_hand_effort_readback import readback_errors
            errors=readback_errors(native,initial_open_stop=True)
        else:errors=hand_errors(native,native=True,scope='initial_open')
        errors+=timing_errors(native)+result_readback_errors(native,True)
        errors+=target_errors(native,native['controlled_target_snapshot'])
        records=native['controller_cancellations'];events=native['execution_events']
        if len(records)!=1:raise ValueError('one owned arm cancellation required')
        record=records[0];errors+=cancellation_errors(record,policy=CANCEL_POLICY)
        if (record['goal_uuid']!=record['terminal_goal_uuid'] or record['stage']!='move to pick'
                or record['action_name']!='/execute_trajectory' or record['original_reason']!=REASON
                or record['verified'] is not True or record['errors'] or record['physical_stop_verified'] is not False
                or type(record['terminal_error_code']) is not int):raise ValueError('owned native arm terminal binding differs')
        commands=[e for e in events if e.get('event')=='controller_command']
        results=[e for e in events if e.get('event')=='arm_controller_result']
        endpoints=[e for e in events if e.get('event')=='measured_endpoint']
        completed=[e['stage'] for e in events if e.get('event')=='motion_completed']
        if ([e['stage'] for e in commands]!=['open gripper','move to pick'] or completed!=['open gripper']
                or len(results)!=1 or len(endpoints)!=1 or endpoints[0]['stage']!='open gripper'
                or not events.index(endpoints[0])<events.index(commands[1])<events.index(results[0])):
            raise ValueError('native hand prefix/arm command ordering incomplete or continued')
        result=results[0]
        if (result['action_status']!=record['terminal_status'] or result['error_code']!=record['terminal_error_code']
                or result['success'] is not False or result['action_failure_promoted'] is not False):
            raise ValueError('native arm failure promoted or unbound')
        audits=[e for e in events if e.get('event')=='hand_path_audit']
        expected_samples=audit_samples(commands[0]['measured_positions'],.035)
        samples=audits[0]['samples'] if len(audits)==1 else []
        if not bounded and (len(samples)!=len(expected_samples) or any(not finite(a) or any(abs(x-y)>1e-12 for x,y in zip(a,b))
                for a,b in zip(samples,expected_samples))):
            raise ValueError('native initial hand raw sweep differs')
        start=native['native_arm_probe_start'];trigger=native['native_arm_probe_trigger']
        if (not finite(start['positions']) or not finite(start['velocities']) or start['positions']!=commands[1]['measured_positions']
                or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(start['velocities']))
                or any(type(start[k]) not in (int,float) or not 0<=start[k]<=.5 for k in ('header_age_s','receipt_age_s'))):
            raise ValueError('native arm measured command start invalid')
        if (not finite(trigger['positions']) or not finite(trigger['velocities']) or type(trigger['stamp_ns']) is not int
                or trigger['stamp_ns']<=start['stamp_ns'] or not 0<=trigger['elapsed_s']<2.
                or any(type(trigger[k]) not in (int,float) or not 0<=trigger[k]<=.5 for k in ('header_age_s','receipt_age_s'))):
            raise ValueError('native advancing motion trigger missing')
        delta=[abs(trigger['positions'][i]-start['positions'][i]) for i in range(7)]
        if trigger['displacement_rad']!=delta or max(delta)<.01:raise ValueError('native actual arm motion missing')
        ledger=native['computation_budget']['events'];begins=[e for e in ledger if e['kind']=='controller_wait_begin'];ends=[e for e in ledger if e['kind']=='controller_wait_end']
        if ([e['label'] for e in begins]!=['/panda_hand_controller/follow_joint_trajectory','/execute_trajectory']
                or [e['label'] for e in ends]!=[e['label'] for e in begins]
                or ends[0]['request_completed'] is not True or ends[1]['request_completed'] is not False
                or ledger[-1]['kind']!='finish_failed'):raise ValueError('native original controller waits/task failure differ')
        times=native['native_arm_probe_times']
        values=[ends[0]['monotonic_s'],begins[1]['monotonic_s'],times['sent_s'],times['accepted_s'],times['cancel_s'],
            times['completed_s'],ends[1]['monotonic_s'],ledger[-1]['monotonic_s']]
        if any(type(v) not in (int,float) or not isfinite(v) for v in values) or values!=sorted(values):
            raise ValueError('native cancellation does not bind original controller/budget lifetime')
        if type(native['execution_validated_samples']) is not int or native['execution_validated_samples']<=0:
            raise ValueError('native retimed full-robot path audit missing')
        return errors
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['native arm cancellation: '+str(error)]


class NativeArmStopObserver:
    def __init__(self,*,clock_aligned=False):
        self.clock_aligned=clock_aligned
        self.audit=ClockAlignedStop() if clock_aligned else HandStopFeedback()
        self.native=None;self.report=None
    def on_result(self,native,now):
        if self.native is None and isinstance(native,dict) and native.get('final_state') in ('SUCCESS','FAILED'):
            self.native=deepcopy(native)
            if self.clock_aligned:self.audit.start(now)
            else:self.audit.on_result(dict(final_state=native['final_state']),now)
    def on_joint(self,message,now,ros_now_s=None):
        if self.report is None:
            if self.clock_aligned:self.audit.on_joint(message,now)
            else:self.audit.on_joint(message,now,ros_now_s)
    def on_clock(self,message,now):
        if self.clock_aligned and self.report is None:self.audit.on_clock(message.clock,now)
    def tick(self,now):
        if self.report is None and self.audit.ready(now):self.report=self.finish(now)
        return self.report
    def finish(self,now):
        if self.report is not None:return self.report
        native=self.native or {};records=native.get('controller_cancellations') or []
        fields=self.audit.fields(now) if self.clock_aligned else dict(
            elapsed_s=None if self.audit.started_at is None else now-self.audit.started_at,
            latest_receipt_age_s=None if self.audit.latest_at is None else now-self.audit.latest_at,
            samples=deepcopy(self.audit.samples))
        report=dict(STOP_SPEC,observer_source='native_ros_read_only',joint_names=JOINT_NAMES[:],
            probe_errors=probe_errors(native),pipeline_state=native.get('final_state'),failure_reason=native.get('failure_reason'),
            cancellation_goal_uuid=records[0].get('goal_uuid') if len(records)==1 else None,
            command_start_positions=(native.get('native_arm_probe_start') or {}).get('positions'),
            **fields)
        report['errors']=stop_errors(report);report['final_state']='FAILED' if report['errors'] else 'SUCCESS'
        return report


def capture_errors(native,stop,physical):
    errors=probe_errors(native)+stop_errors(stop)
    try:
        if (stop['observer_source']!='native_ros_read_only' or stop['pipeline_state']!=native['final_state']
                or stop['failure_reason']!=native['failure_reason'] or stop['cancellation_goal_uuid']!=native['controller_cancellations'][0]['goal_uuid']
                or stop['command_start_positions']!=native['native_arm_probe_start']['positions']
                or stop['probe_errors']!=probe_errors(native) or stop['errors']!=stop_errors(stop)):
            errors.append('native independent arm stop not bound to original raw terminal')
        if physical['final_state']!='FAILED' or physical['pipeline_state']!='FAILED' or physical['reason']!='pick pipeline failed: '+REASON:
            errors.append('native arm probe original physical failure missing/promoted')
    except (KeyError,TypeError,IndexError) as error:errors.append('native arm stop binding: '+str(error))
    return errors
