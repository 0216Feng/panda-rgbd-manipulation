"""Owned ExecuteTrajectory deadlines; protocol confirmation is not physical stop."""
from contextlib import nullcontext
from math import isfinite
from time import monotonic
from types import SimpleNamespace
from .computation_budget import ClientProxy
from .hand_cancellation import CancellationObservation, cancellation_errors, uuid_values

POLICY='owned_arm_action_deadlines_v1'
CANCEL_POLICY='owned_controller_cancel_v1'
SPEC=dict(policy=POLICY,accept_wait_s=5.,result_wait_s=60.,timer_period_s=.02,
          cancel_ack_wait_s=5.,cancel_terminal_wait_s=5.,late_acceptance_verified=False,
          action_failure_promoted=False,automatic_retry=False,physical_stop_verified=False)


def raw_future(future):return getattr(future,'raw',future)


class ArmActionExecution:
    def __init__(self,node,client,goal,action,stage,accepted,succeeded,failed,steady_clock,now=monotonic,motion_probe=None,
                 transfer_watch=None,direct_before_send=None,before_send=None,send_context=None):
        self.node,self.client,self.goal=node,client,goal
        self.accepted,self.succeeded,self.failed=accepted,succeeded,failed
        self.clock,self.now=steady_clock,now
        self.motion_probe=motion_probe;self.probe_error='fresh measured arm motion missing'
        self.transfer_watch=transfer_watch
        self.direct_before_send=direct_before_send
        self.before_send=before_send
        self.send_context=send_context
        self.phase='new';self.timer=None;self.handle=None;self.result_future=None;self.cancel_watch=None
        self.finished=False;self.stop_unconfirmed=False;self.cancel_claimed=False
        self.record=dict(policy=POLICY,action=action,stage=stage,goal_uuid=[],sent_monotonic_s=None,
            accepted_monotonic_s=None,terminal_monotonic_s=None,action_status=None,error_code=None,
            outcome='PENDING',original_reason=None,cancellation=None,stop_unconfirmed=False,motion_probe=None,
            cancel_requested_monotonic_s=None,completed_monotonic_s=None,transport_attempted=False)
        if transfer_watch is not None:self.record['loaded_transfer_watch']=transfer_watch.record
        if direct_before_send is not None:
            from .carry_prefix_execution import ACTION,STEP
            if stage!=STEP or action!=ACTION or transfer_watch is None or motion_probe is not None:
                raise ValueError('direct arm execution is restricted to the watched frozen carry')
            self.record['direct_goal_attempted']=False

    def error_code(self,result):
        return result.error_code if self.direct_before_send is not None else result.error_code.val

    def start(self):
        try:
            wire=None
            if self.direct_before_send is not None:
                from moveit_msgs.msg import RobotTrajectory
                from rosidl_runtime_py.convert import message_to_ordereddict
                from .shared_arm_timing import trajectory_digest
                digest=trajectory_digest(RobotTrajectory(joint_trajectory=self.goal.trajectory))
                wire=message_to_ordereddict(self.goal)
            self.sent=self.now();self.record['sent_monotonic_s']=self.sent
            if not isfinite(self.sent):raise ValueError('nonfinite arm action clock')
            if self.transfer_watch is not None:
                self.transfer_watch.require_dispatch_freshness(self.sent)
                self.transfer_watch.sent_s=self.sent
            self.phase='accepting'
            self.timer=self.node.create_timer(.02,self.tick,clock=self.clock)
            acquired=getattr(self.transfer_watch,'acquisition_aligned',False)
            if wire is not None or acquired:
                ros_ns=self.node.get_clock().now().nanoseconds
                if type(ros_ns) is not int or ros_ns<=0:
                    raise ValueError('watched controller dispatch lacks simulation time')
                if acquired:self.transfer_watch.mark_acquisition_start(ros_ns)
            if wire is not None:
                self.direct_before_send(digest)
                self.record.update(direct_goal_attempted=True,direct_goal=wire,direct_goal_sha256=digest,
                                   direct_dispatch_ros_ns=ros_ns)
            def before_transport():
                if self.before_send is not None:self.before_send()
                self.record['transport_attempted']=True
            with self.send_context if self.send_context is not None else nullcontext():
                if isinstance(self.client,ClientProxy):
                    future=self.client.send_observed_controller_goal(self.goal,before_transport)
                else:
                    before_transport()
                    future=self.client.send_goal_async(self.goal)
            future=raw_future(future)
            future.add_done_callback(self.on_accept)
        except Exception as error:
            self.fail('arm goal dispatch failed: '+str(error),unconfirmed=self.record['transport_attempted'])

    def stop_timer(self):
        if self.timer is not None:
            self.timer.cancel();self.node.destroy_timer(self.timer);self.timer=None

    def tick(self):
        if self.finished or self.phase=='canceling':return
        now=self.now()
        if not isfinite(now) or now<self.sent or self.phase=='executing' and now<self.accepted_at:
            self.fail('invalid arm action monotonic clock',unconfirmed=True);return
        if self.phase=='accepting' and now-self.sent>=5.:
            self.fail('arm goal acceptance timed out',unconfirmed=True)
        elif self.phase=='executing':
            if self.motion_probe is not None:
                if now-self.accepted_at>=2.:
                    self.cancel_and_fail('arm cancellation motion trigger not observed: '+self.probe_error);return
                try:sample=self.motion_probe()
                except (ValueError,TypeError,AttributeError,KeyError) as error:
                    self.probe_error=str(error);return
                sample['elapsed_s']=now-self.accepted_at;self.record['motion_probe']=sample
                self.cancel_and_fail('development arm motion cancellation probe');return
            if now-self.accepted_at>=60.:self.cancel_and_fail('arm result timed out');return
            if self.transfer_watch is not None:
                reason=self.transfer_watch.tick()
                if reason:self.cancel_and_fail(reason)

    def on_accept(self,future):
        self.tick()
        try:handle=future.result()
        except Exception as error:
            if not self.finished:self.fail('arm goal response failed: '+str(error),unconfirmed=True)
            return
        if self.finished:
            if handle is not None and handle.accepted and not self.cancel_claimed:
                self.cancel_claimed=True
                try:handle.cancel_goal_async()
                except Exception:pass
            return
        if handle is None or not handle.accepted:
            self.fail('arm goal rejected',unconfirmed=False);return
        self.handle=handle;self.accepted_at=self.now();self.phase='executing'
        self.record['accepted_monotonic_s']=self.accepted_at
        try:
            self.record['goal_uuid']=uuid_values(handle.goal_id)
            self.result_future=raw_future(handle.get_result_async())
            self.accepted(handle)
            self.result_future.add_done_callback(self.on_result)
        except Exception as error:self.cancel_and_fail('arm accepted goal setup failed: '+str(error))

    def on_result(self,future):
        self.tick()
        if self.finished or self.phase=='canceling':return
        try:
            result=future.result();status=result.status;code=self.error_code(result.result)
            if type(status) is not int or type(code) is not int:raise ValueError('invalid arm result payload')
            self.record.update(terminal_monotonic_s=self.now(),action_status=status,error_code=code)
        except Exception as error:
            self.cancel_and_fail('arm result transport failed: '+str(error));return
        if status!=4 or code!=(0 if self.direct_before_send is not None else 1):
            self.fail(f'arm execution failed: status={status}, code={code}',unconfirmed=True);return
        if self.motion_probe is not None:
            self.fail('arm probe goal completed before measured trigger',unconfirmed=True);return
        if self.transfer_watch is not None:
            reason=self.transfer_watch.completion_error()
            if reason:self.fail(reason,unconfirmed=True);return
        self.finished=True;self.phase='terminal';self.stop_timer();self.record['outcome']='SUCCESS'
        self.record['completed_monotonic_s']=self.record['terminal_monotonic_s']
        self.succeeded(future)

    def cancel_and_fail(self,reason):
        if self.finished or self.phase=='canceling':return
        if self.handle is None:
            self.fail(reason,unconfirmed=True);return
        self.phase='canceling';self.stop_timer();self.stop_unconfirmed=True
        self.record.update(original_reason=reason,stop_unconfirmed=True)
        self.record['cancel_requested_monotonic_s']=self.now()
        self.cancel_claimed=True
        def observed(report):
            self.record['cancellation']=report
            self.fail(reason,unconfirmed=not report['verified'])
        self.cancel_watch=CancellationObservation(self.node,self.handle,self.result_future,self.record['stage'],
            reason,observed,self.clock,now=self.now,policy=CANCEL_POLICY,
            error_code_reader=self.error_code)
        self.cancel_watch.start()

    def fail(self,reason,unconfirmed):
        if self.finished:return
        self.finished=True;self.phase='terminal';self.stop_timer();self.stop_unconfirmed=unconfirmed
        self.record.update(outcome='FAILED',original_reason=reason,stop_unconfirmed=unconfirmed)
        completed=self.now();self.record['completed_monotonic_s']=completed if isfinite(completed) else None
        self.failed(reason)

    def abandon(self,reason):
        if self.finished:return
        if self.phase=='canceling':return
        if self.handle is not None:self.cancel_and_fail(reason)
        else:self.fail(reason,unconfirmed=True)


def readback_errors(result):
    if result.get('arm_action_deadline_policy','none')=='none':return []
    try:
        if result['arm_action_deadline_policy']!=POLICY or result['arm_action_deadline_contract']!=SPEC:
            raise ValueError('arm deadline contract differs')
        events=result['arm_action_deadline_events']
        if not 1<=len(events)<=128:raise ValueError('arm action invocation coverage missing')
        for index,event in enumerate(events):
            from .carry_prefix_execution import ACTION,ROLES,STEP
            direct=event['stage']==STEP and result.get('carry_prefix_execution_role') in ROLES
            if (event['stage']==STEP and not direct
                    or direct!=(type(event.get('direct_goal_attempted')) is bool)):
                raise ValueError('direct frozen arm invocation scope differs')
            expected_action=ACTION if direct else result['execute_trajectory_action_name']
            if (event['sequence']!=index+1 or event['policy']!=POLICY
                    or event['action']!=expected_action or not event['stage']):
                raise ValueError('owned arm invocation identity differs')
            sent=event['sent_monotonic_s']
            if type(sent) not in (int,float) or not isfinite(sent):raise ValueError('invalid arm dispatch time')
            attempted=event.get('transport_attempted',True)
            if (type(attempted) is not bool or direct and 'transport_attempted' in event
                    and event['direct_goal_attempted'] is not attempted):
                raise ValueError('arm transport attempt scope differs')
            if not attempted and (event['outcome']!='FAILED' or event['stop_unconfirmed'] is not False
                    or event['goal_uuid'] or any(event[key] is not None for key in (
                        'accepted_monotonic_s','terminal_monotonic_s','cancellation','cancel_requested_monotonic_s'))):
                raise ValueError('unsent arm action contains controller-side evidence')
            if event['outcome']=='SUCCESS':
                accepted=event['accepted_monotonic_s'];terminal=event['terminal_monotonic_s']
                if (any(type(v) not in (int,float) or not isfinite(v) for v in (accepted,terminal))
                        or not 0<=accepted-sent<5. or not 0<=terminal-accepted<60.
                        or type(event['action_status']) is not int or type(event['error_code']) is not int
                        or event['action_status']!=4 or event['error_code']!=(0 if direct else 1)
                        or direct and event['direct_goal_attempted'] is not True or event['stop_unconfirmed'] is not False
                        or event['original_reason'] is not None or event['cancellation'] is not None):
                    raise ValueError('successful arm action violates strict deadline/result gates')
                uuid_values(SimpleNamespace(uuid=event['goal_uuid']))
            elif event['outcome']=='FAILED':
                if not event['original_reason']:raise ValueError('original arm failure missing')
                cancel=event['cancellation']
                if cancel is not None:
                    errors=cancellation_errors(cancel,policy=CANCEL_POLICY)
                    if (cancel['original_reason']!=event['original_reason'] or cancel['goal_uuid']!=event['goal_uuid']
                            or cancel['verified']!=(not errors) or event['stop_unconfirmed']!=bool(errors)):
                        raise ValueError('arm cancellation proof/identity differs')
            else:raise ValueError('arm action has no terminal evidence')
        if result['final_state']=='SUCCESS':
            timing=[v for v in result['arm_timing_events'] if v.get('controller_commanded')]
            if ([v['stage'] for v in events]!=[v['step'] for v in timing]
                    or any(v['outcome']!='SUCCESS' for v in events)):
                raise ValueError('all actual arm commands must have strict terminal/deadline evidence')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['owned arm action deadlines: '+str(error)]
