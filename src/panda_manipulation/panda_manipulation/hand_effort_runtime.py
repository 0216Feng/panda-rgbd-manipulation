"""Task-scoped effort admission/observation; dispatch stays with the existing owner."""
from contextlib import contextmanager
from copy import deepcopy
import gc
from threading import get_ident
import time

from . import bounded_hand_effort as effort,hand_effort_observation as observe
from .hand_effort_control import ControllerConfiguration
from .hand_effort_sdk_probe import controller_identity,installed_inputs
from .shared_hand_execution import SPEC as BASE_EXECUTION_SPEC

POLICY='shared_hand_effort_execution_v2'
EXECUTOR_WITNESS='single_thread_hand_hold_executor_witness_v1'
HELD_WINDOW_WITNESS='negative_y_descent_4_executor_witness_v1'
HELD_WINDOW_STAGE='cartesian_place_descent_stage_4_of_6'
EXECUTOR_TRACE_CAPACITY=16384
EXECUTOR_GAP_MIN_NS=100_000_000
TACTILE_DETAIL_POLICY='typed_contact_handler_detail_v1'
TACTILE_LABEL='Subscription:/gazebo/target_cube/contacts'
TACTILE_DETAIL_MIN_NS=5_000_000
TACTILE_DETAIL_CAPACITY=128
CLOSE_GC_POLICY='guarded_close_hold_automatic_gc_deferral_v1'
ARM_STOP_RESERVATION='zero-effort arm-stop prefix retained at reserved PID17'
SPEC=dict(deepcopy(BASE_EXECUTION_SPEC),policy=POLICY,start_time_s=0.,end_time_s=2.,
    effort_contract=deepcopy(effort.SPEC),reference_audit_policy=effort.REFERENCE_AUDIT_POLICY)


class ObservationPending(ValueError):
    pass


class HandExecutorTrace:
    """Bounded in-memory timing; results are published only with the normal task report."""
    def __init__(self, *, held_window_only=False):
        self.held_window_only=held_window_only
        self.window=None
        self.labels={}
        self.spans=[]
        self.dropped=0
        self.tactile=None
        self.tactile_details=[]
        self.tactile_dropped=0
        self.gc_thread=None

    def open_window(self,began):
        if not self.held_window_only or self.window is not None:
            raise ValueError('held-window witness already used or outside scope')
        self.window=dict(began_ns=began,ended_ns=None)

    def close_window(self,ended):
        if self.window is None or self.window['ended_ns'] is not None or ended<self.window['began_ns']:
            raise ValueError('held-window witness lacks a matching open')
        self.window['ended_ns']=ended

    def append(self,hold,label,waiting,started,finished,cpu_ns,detail=None):
        if len(self.spans)>=EXECUTOR_TRACE_CAPACITY or (label not in self.labels and len(self.labels)>=128):
            self.dropped+=1
            return
        kind=self.labels.setdefault(label,len(self.labels))
        self.spans.append([hold,kind,waiting,started,finished,cpu_ns])
        if detail is not None and finished-started>=TACTILE_DETAIL_MIN_NS:
            if len(self.tactile_details)>=TACTILE_DETAIL_CAPACITY:
                self.tactile_dropped+=1
            else:
                self.tactile_details.append(dict(span_index=len(self.spans)-1,take=detail['take'],body=detail['body'],
                    gc=detail['gc'],gc_incomplete=detail['gc_incomplete'] or detail['gc_open'] is not None))

    def observe_gc(self,phase,info):
        detail=self.tactile
        if detail is None or get_ident()!=self.gc_thread:
            return
        now=time.monotonic_ns()
        generation=info.get('generation')
        if type(generation) is not int or generation not in (0,1,2):
            detail['gc_incomplete']=True
        elif phase=='start' and detail['gc_open'] is None:
            detail['gc_open']=(generation,now)
        elif phase=='stop' and detail['gc_open'] is not None and detail['gc_open'][0]==generation:
            if len(detail['gc'])<8:
                detail['gc'].append([generation,detail['gc_open'][1],now])
            else:
                detail['gc_incomplete']=True
            detail['gc_open']=None
        else:
            detail['gc_incomplete']=True

    @contextmanager
    def collect_gc(self):
        self.gc_thread=get_ident()
        callback=self.observe_gc
        gc.callbacks.append(callback)
        try:
            yield
        finally:
            gc.callbacks.remove(callback)
            self.gc_thread=None

    def report(self):
        report=dict(policy=EXECUTOR_WITNESS,labels=list(self.labels),spans=list(self.spans),
                    dropped=self.dropped,capacity=EXECUTOR_TRACE_CAPACITY,tactile_detail_policy=TACTILE_DETAIL_POLICY,
                    tactile_details=list(self.tactile_details),tactile_dropped=self.tactile_dropped)
        if self.held_window_only:
            report.update(policy=HELD_WINDOW_WITNESS,window=deepcopy(self.window))
        return report


def executor_label(entity):
    if entity is None:
        return 'task'
    kind=type(entity).__name__
    for field in ('topic_name','srv_name','action_name','_action_name'):
        try:
            name=getattr(entity,field,None)
        except Exception:
            continue
        if isinstance(name,str) and name:
            return (kind+':'+name)[:180]
    callback=getattr(entity,'callback',None)
    name=getattr(callback,'__qualname__','')
    code=getattr(callback,'__code__',None)
    if name:
        return (kind+':'+name+(':'+str(code.co_firstlineno) if code else ''))[:180]
    return kind[:180]


def hand_witness_executor(node,trace):
    from rclpy.executors import ConditionReachedException, ShutdownException, SingleThreadedExecutor, TimeoutException

    class WitnessExecutor(SingleThreadedExecutor):
        def _take_subscription(self,sub):
            detail=trace.tactile
            if detail is None:
                return super()._take_subscription(sub)
            begin=time.monotonic_ns()
            cpu0=time.thread_time_ns()
            try:
                invoke=super()._take_subscription(sub)
            finally:
                cpu=time.thread_time_ns()-cpu0
                detail['take']=[begin,time.monotonic_ns(),cpu]
            if invoke is None:
                return None

            async def timed_body():
                begin=time.monotonic_ns()
                cpu0=time.thread_time_ns()
                try:
                    await invoke()
                finally:
                    cpu=time.thread_time_ns()-cpu0
                    detail['body']=[begin,time.monotonic_ns(),cpu]
            return timed_body

        def _spin_once_impl(self,timeout_sec=None,wait_condition=lambda:False):
            runtime=node.hand_effort_runtime
            if trace.held_window_only:
                if trace.window is None or trace.window['ended_ns'] is not None:
                    return super()._spin_once_impl(timeout_sec,wait_condition)
                hold=1
            elif runtime.hold is None or runtime.mode!='VERIFY':
                return super()._spin_once_impl(timeout_sec,wait_condition)
            else:
                hold=runtime.hold['proof']['sequence']
            waiting=time.monotonic_ns()
            try:
                handler,entity,_=self.wait_for_ready_callbacks(timeout_sec,None,wait_condition)
            except (ShutdownException,TimeoutException,ConditionReachedException):
                return
            label=executor_label(entity)
            detail=(dict(take=None,body=None,gc=[],gc_open=None,gc_incomplete=False)
                    if trace.held_window_only or label==TACTILE_LABEL else None)
            started=time.monotonic_ns()
            trace.tactile=detail
            cpu_start=time.thread_time_ns()
            try:
                handler()
            finally:
                cpu=time.thread_time_ns()-cpu_start
                finished=time.monotonic_ns()
                trace.tactile=None
                trace.append(hold,label,waiting,started,finished,cpu,detail)
            if handler.exception() is not None:
                raise handler.exception()
            handler.result()

    return WitnessExecutor(context=node.context)


def read_tactile_details(trace,labels,spans):
    if 'tactile_detail_policy' not in trace:
        return None
    details=trace['tactile_details']
    if (trace['tactile_detail_policy']!=TACTILE_DETAIL_POLICY or not isinstance(details,list)
            or len(details)>TACTILE_DETAIL_CAPACITY or type(trace['tactile_dropped']) is not int
            or trace['tactile_dropped']<0):
        raise ValueError('tactile span coverage or policy differs')
    checked={}
    previous=-1
    for detail in details:
        index=detail['span_index']
        if type(index) is not int or not previous<index<len(spans):
            raise ValueError('tactile span index is invalid or reused')
        _,kind,_,started,finished,_=spans[index]
        if (labels[kind]!=TACTILE_LABEL or finished-started<TACTILE_DETAIL_MIN_NS
                or type(detail['gc_incomplete']) is not bool):
            raise ValueError('tactile details are not bound to a slow contact handler')
        before=started
        for key in ('take','body'):
            phase=detail[key]
            if phase is None:
                if key=='take' and detail['body'] is not None:
                    raise ValueError('tactile callback body lacks a recorded take')
                continue
            if (not isinstance(phase,list) or len(phase)!=3 or any(type(v) is not int for v in phase)
                    or not before<=phase[0]<=phase[1]<=finished or not 0<=phase[2]<=phase[1]-phase[0]):
                raise ValueError('tactile take/body timings differ')
            before=phase[1]
        cycles=detail['gc']
        if not isinstance(cycles,list) or len(cycles)>8:
            raise ValueError('tactile GC lifetime inventory differs')
        before=started
        for cycle in cycles:
            if (not isinstance(cycle,list) or len(cycle)!=3 or any(type(v) is not int for v in cycle)
                    or cycle[0] not in (0,1,2) or not before<=cycle[1]<=cycle[2]<=finished):
                raise ValueError('tactile GC cycles overlap or escape their handler')
            before=cycle[2]
        previous=index
        checked[index]=detail
    return checked


def tactile_overlap(detail,overlap,handler_coverage,*,eligible):
    take,body=(overlap(*item[:2]) if item else 0 for item in (detail['take'],detail['body']))
    gc_ns=sum(overlap(a,b) for _,a,b in detail['gc'])
    if not eligible:
        verdict='tactile_handler_not_the_large_gap_driver'
    elif detail['gc_incomplete']:
        verdict='tactile_gc_coverage_incomplete'
    elif 2*gc_ns>=handler_coverage:
        verdict='same_thread_gc_occupied_at_least_half'
    elif 2*take>=handler_coverage:
        verdict='take_and_typed_conversion_occupied_at_least_half'
    elif 2*body>=handler_coverage:
        verdict='callback_body_occupied_at_least_half'
    else:
        verdict='tactile_handler_split_inconclusive'
    return dict(take_typed_overlap_ns=take,callback_body_overlap_ns=body,
                other_handler_overlap_ns=handler_coverage-take-body,gc_overlay_ns=gc_ns,
                gc_generations=[g for g,a,b in detail['gc'] if overlap(a,b)],conclusion=verdict)


def executor_gap_report(trace,holds):
    """Replay monotonic overlap; an unobserved gap is not evidence of CPU scheduling."""
    if (trace['policy']!=EXECUTOR_WITNESS or trace['capacity']!=EXECUTOR_TRACE_CAPACITY
            or type(trace['dropped']) is not int or trace['dropped']<0):
        raise ValueError('unknown hand executor witness')
    labels,spans=trace['labels'],trace['spans']
    if (not isinstance(labels,list) or len(labels)>128 or len(set(labels))!=len(labels)
            or any(not isinstance(s,str) or not 1<=len(s)<=180 for s in labels)
            or not isinstance(spans,list) or len(spans)>EXECUTOR_TRACE_CAPACITY):
        raise ValueError('hand executor witness exceeds its declared storage')
    sequence={h['sequence'] for h in holds}
    previous=0
    for row in spans:
        if len(row)!=6 or any(type(v) is not int for v in row):
            raise ValueError('malformed executor span')
        hold,kind,waiting,started,finished,cpu=row
        if (hold not in sequence or not 0<=kind<len(labels) or not previous<=waiting<=started<=finished
                or not 0<=cpu<=finished-started):
            raise ValueError('executor witness order, owner or thread CPU differs')
        previous=finished
    details=read_tactile_details(trace,labels,spans)
    results=[]
    for hold in holds:
        records=hold['records']
        adjacent=[(a,b) for a,b in zip(records,records[1:]) if 'delivery' in a and 'delivery' in b]
        if not adjacent:
            continue
        a,b=max(adjacent,key=lambda p:p[1]['delivery']['callback_monotonic_s']-p[0]['delivery']['callback_monotonic_s'])
        for record in (a,b):
            observe.validate_delivery(record['delivery'],record['snapshot'])
        first,last=(round(p['delivery']['callback_monotonic_s']*1e9) for p in (a,b))
        if first>=last:
            raise ValueError('executor interval has no advancing callback clock')
        def overlap(x,y):
            return max(0,min(last,y)-max(first,x))
        selection=work=0
        largest=None
        largest_index=None
        for i,(hold_id,kind,waiting,started,finished,cpu) in enumerate(spans):
            if hold_id!=hold['sequence']:
                continue
            s,w=overlap(waiting,started),overlap(started,finished)
            selection+=s;work+=w
            if w and (largest is None or w>largest['overlap_ns']):
                largest=dict(label=labels[kind],overlap_ns=w,whole_handler_wall_ns=finished-started,
                             whole_handler_cpu_ns=cpu)
                largest_index=i
        total=last-first
        unknown=total-selection-work
        if unknown<0:
            raise ValueError('executor accounted for more than the observed gap')
        if trace['dropped'] or 10*unknown>total:
            verdict='incomplete_executor_coverage'
        elif total<EXECUTOR_GAP_MIN_NS:
            verdict='large_callback_gap_not_observed'
        elif largest and 2*largest['overlap_ns']>=total:
            verdict='one_handler_occupied_at_least_half'
        elif 2*selection>=total:
            verdict='ready_selection_occupied_at_least_half'
        else:
            verdict='mixed_executor_activity'
        if details is not None and largest is not None and largest['label']==TACTILE_LABEL and largest_index in details:
            largest['tactile_timing']=tactile_overlap(details[largest_index],overlap,largest['overlap_ns'],
                eligible=verdict=='one_handler_occupied_at_least_half' and not trace['tactile_dropped'])
        results.append(dict(hold_sequence=hold['sequence'],target_m=hold['target_m'],
                            first_sim_ns=a['snapshot']['stamp_ns'],last_sim_ns=b['snapshot']['stamp_ns'],
                            callback_gap_ns=total,ready_selection_ns=selection,handler_ns=work,
                            uncovered_ns=unknown,largest_handler=largest,conclusion=verdict))
    report=dict(policy=EXECUTOR_WITNESS,recorded_spans=len(spans),dropped=trace['dropped'],holds=results)
    if details is not None:
        report.update(tactile_detail_policy=TACTILE_DETAIL_POLICY,slow_tactile_spans=len(details),
                      tactile_detail_dropped=trace['tactile_dropped'])
    return report


class TaskEffortRuntime:
    def __init__(self,node,*,clock=time.monotonic,attach=True,inputs=None,release_waveform=effort.LINEAR_RELEASE,
                 defer_close_gc=False):
        if release_waveform not in effort.RELEASE_WAVEFORMS:raise ValueError('unknown release waveform')
        self.release_waveform=release_waveform
        self.node=node;self.clock=clock;self.configuration=ControllerConfiguration(node,clock=clock)
        self.mode='NEW';self.held_ff=0.;self.latest=None;self.last_stamp=None;self.events=[]
        self.samples=0;self.maximum_output=0.;self.hold=None;self.finished=False;self.finalizing=False
        self.operation_failed=None;self.inputs=None;self.input_loader=inputs or self.load_inputs
        self.last_valid_message=None;self.final_outcome=None
        self.latest_delivery=None
        self.defer_close_gc=defer_close_gc
        self.close_gc_scope=None
        if attach:
            from control_msgs.msg import JointTrajectoryControllerState
            from rclpy.clock import Clock,ClockType
            callback=(self.on_timed_state if getattr(node,'fixed_pad_diagnostic',False)
                      and getattr(node,'enable_held_dispatch',False) else self.on_state)
            self.subscription=node.create_subscription(JointTrajectoryControllerState,
                '/panda_hand_controller/controller_state',callback,10)
            self.timer=node.create_timer(.02,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def load_inputs():
        from ament_index_python.packages import get_package_share_directory
        return installed_inputs(*[get_package_share_directory(name) for name in
            ('panda_manipulation','joint_trajectory_controller','control_toolbox')])

    def event(self,kind,**values):
        if len(self.events)>=128:raise ValueError('task hand effort event capacity exceeded')
        value=dict(sequence=len(self.events)+1,kind=kind,observed_monotonic_s=self.clock(),**values)
        self.events.append(value);return value

    def fault(self,reason):
        self.restore_close_gc('failure')
        if self.finished or self.mode=='FAILED':return
        self.mode='FAILED'
        self.event('failure',reason=str(reason))
        callback=self.operation_failed;self.operation_failed=None
        if callback is not None:callback(str(reason))
        elif getattr(self.node,'active',False):self.node.finish_failed('hand effort runtime: '+str(reason))

    def on_state(self,message):
        self._accept_state(message)

    def on_timed_state(self,message,info):
        callback=self.clock()
        metadata=observe.delivery_record(info,callback,time.time_ns()) if self.mode=='VERIFY' else None
        self._accept_state(message,callback,metadata)

    def _accept_state(self,message,callback=None,delivery=None):
        if self.latest is not None and self.configuration.state=='READY' and not self.finished:
            old=self.latest[0]
            old_stamp=old.header.stamp.sec*1000000000+old.header.stamp.nanosec
            stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            if stamp<old_stamp or stamp==old_stamp and message!=old:
                if self.mode!='FAILED':
                    from rosidl_runtime_py.convert import message_to_ordereddict
                    from .hand_effort_sdk_probe import json_evidence
                    evidence,invalid=json_evidence(dict(previous=message_to_ordereddict(old),incoming=message_to_ordereddict(message)))
                    self.event('controller_state_conflict',previous_stamp_ns=old_stamp,incoming_stamp_ns=stamp,
                        previous_received_monotonic_s=self.latest[1],incoming_received_monotonic_s=self.clock(),
                        observed_ros_ns=self.node.get_clock().now().nanoseconds,mode_before_failure=self.mode,
                        evidence=evidence,invalid_paths=invalid)
                self.fault('controller state reordered or changed at an identical stamp');return
        self.latest=(message,self.clock() if callback is None else callback)
        self.latest_delivery=delivery
        self.tick()

    def snapshot(self):
        if self.latest is None:raise ObservationPending('task hand controller state unavailable')
        message,received=self.latest
        now=self.clock();ros=self.node.get_clock().now().nanoseconds
        stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        if stamp>ros and now-received<=.5:
            if self.last_valid_message is None:raise ObservationPending('task hand controller clock alignment pending')
            message,received=self.last_valid_message
        row=observe.sample(message,ros,now-received,now)
        self.last_valid_message=(message,received)
        return row

    def wire_snapshot(self,row):
        from rosidl_runtime_py.convert import message_to_ordereddict
        message=self.last_valid_message[0]
        stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        if stamp!=row['stamp_ns']:raise ValueError('controller raw message/snapshot ownership differs')
        result=dict(raw_message=deepcopy(message_to_ordereddict(message)),snapshot=deepcopy(row))
        if self.latest_delivery is not None and self.latest[0] is message:
            result['delivery']=deepcopy(self.latest_delivery)
        return result

    def prepare(self,done,failed):
        from controller_manager_msgs.srv import ListControllers
        if self.finished or self.finalizing or self.mode in ('FAILED','COMMAND','VERIFY'):
            failed('task hand effort admission is not available');return
        self.operation_failed=failed
        def ready(_=None):
            if not getattr(self.node,'active',False):return
            self.mode='HOLD';self.operation_failed=None
            self.configuration.owner_failed=self.fault
            done()
        try:
            if self.configuration.state=='NEW':
                self.inputs=self.input_loader()
                self.configuration.configure(ready,self.fault,wait_for_initial_list=True)
            elif self.configuration.state=='READY':
                self.configuration.failure=self.fault
                def active(response):
                    controller_identity(response)
                    self.configuration.read_parameters(True,ready)
                self.configuration.rpc('active_controller',self.configuration.list,ListControllers.Request(),active)
            else:raise ValueError('controller configuration lacks verified ownership')
        except (ValueError,RuntimeError,TypeError,AttributeError,OSError) as error:self.fault(str(error))

    def phase_owner(self):
        owner=self.node.payload_contact_session
        if owner is None or owner.busy or not owner.events:raise ValueError('hand effort lacks a settled owned contact phase')
        return dict(phase=owner.phase,sequence=owner.events[-1]['sequence'],expected=deepcopy(owner.expected))

    def reference(self,measured,target,*,release=False):
        if self.configuration.state!='READY' or self.mode!='HOLD':raise ValueError('hand effort controller not admitted')
        row=self.snapshot()
        if (any(abs(v-self.held_ff)>1e-6 for v in row['reconstructed_feedforward_n'])
                or any(abs(v)>1e-8 for v in row['reference_velocities_m_s'])):
            raise ValueError('prior controller reference/effort is not stationary and acknowledged')
        reference=row['reference_positions_m']
        command=effort.command(measured['positions'][-2:],target,self.held_ff,previous_reference=reference,
                               quintic_release=release and self.held_ff==-3. and self.release_waveform==effort.QUINTIC_RELEASE)
        samples=effort.audit_reference_samples(measured['positions'],reference,target)
        admission=self.event('command_admission',target_m=target,previous_feedforward_n=self.held_ff,
            controller=self.wire_snapshot(row),measured_feedback=deepcopy(measured),owner=self.phase_owner(),
            command=deepcopy(command),reference_audit_policy=effort.REFERENCE_AUDIT_POLICY,samples=deepcopy(samples),
            dispatched=False)
        return command,samples,admission

    def before_dispatch(self,admission):
        if self.mode!='HOLD' or admission['dispatched'] is not False:raise ValueError('hand effort command ownership changed')
        if admission['owner']!=self.phase_owner():raise ValueError('contact phase changed during hand reference audit')
        row=self.snapshot();old=admission['controller']['snapshot']
        if (row['reference_positions_m']!=old['reference_positions_m']
                or any(abs(v-admission['previous_feedforward_n'])>1e-6 for v in row['reconstructed_feedforward_n'])
                or any(abs(v)>1e-8 for v in row['reference_velocities_m_s'])):
            raise ValueError('controller reference/effort changed during collision audit')
        admission.update(dispatch_readback=self.wire_snapshot(row),dispatch_monotonic_s=self.clock(),dispatched=True)
        self.mode='COMMAND'

    def begin_close_gc(self,proof):
        from .late_held_diagnostic import defer_cyclic_gc

        start=self.clock()
        if start>=self.hold['deadline']:
            return
        original=gc.isenabled()
        scope=defer_cyclic_gc()
        scope.__enter__()
        row=dict(policy=CLOSE_GC_POLICY,started_monotonic_s=start,deadline_monotonic_s=self.hold['deadline'],
                 original_enabled=original,enabled_during=gc.isenabled())
        self.close_gc_scope=(scope,row)
        proof['automatic_gc_deferral']=row

    def restore_close_gc(self,reason):
        if self.close_gc_scope is None:
            return
        scope,row=self.close_gc_scope
        self.close_gc_scope=None
        ended=self.clock()
        scope.__exit__(None,None,None)
        row.update(ended_monotonic_s=ended,restored_enabled=gc.isenabled(),exit_reason=reason)
        return row

    def verify_terminal(self,target,terminal_ros_ns,terminal_monotonic_s,done,failed):
        if self.mode!='COMMAND' or self.hold is not None:
            reason='effort holding proof has no unique dispatched command'
            if self.close_gc_scope is not None:self.fault(reason)
            else:failed(reason)
            return
        self.mode='VERIFY';self.operation_failed=failed
        proof=self.event('terminal_hold',target_m=target,terminal_ros_ns=terminal_ros_ns,
            terminal_monotonic_s=terminal_monotonic_s,records=[],verified=False,prehold_samples=0)
        self.hold=dict(proof=proof,done=done,deadline=terminal_monotonic_s+5.)
        if self.defer_close_gc and target==.024:
            self.begin_close_gc(proof)
        self.tick()
        return proof

    def tick(self):
        if self.finished or self.finalizing or self.mode in ('NEW','FAILED') or not getattr(self.node,'active',False):
            self.restore_close_gc('inactive')
            return
        if self.configuration.state!='READY':
            if self.close_gc_scope is not None:self.fault('hand GC window lost its controller configuration')
            return
        try:
            if self.hold is not None and self.clock()>=self.hold['deadline']:
                raise ValueError('task hand post-terminal holding exceeded original five-second endpoint deadline')
            if self.close_gc_scope is not None and gc.isenabled():
                raise ValueError('automatic GC was enabled during the owned closed-hand hold')
            if self.latest is None:return
            message,received=self.latest;now=self.clock();ros=self.node.get_clock().now().nanoseconds
            stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            if stamp>ros and now-received<=.5:return
            row=self.snapshot()
            if self.last_stamp is not None and stamp<self.last_stamp:raise ValueError('task hand controller state reordered')
            if stamp==self.last_stamp:return
            self.last_stamp=stamp;self.samples+=1
            if self.samples>65536:raise ValueError('task hand controller observation capacity exceeded')
            self.maximum_output=max(self.maximum_output,*[abs(v) for v in row['commanded_output_effort_n']])
            if self.mode=='HOLD':
                if (any(abs(v-self.held_ff)>1e-6 for v in row['reconstructed_feedforward_n'])
                        or any(abs(v)>1e-8 for v in row['reference_velocities_m_s'])):
                    raise ValueError('held controller reference/feedforward changed without an owned hand command')
            elif self.mode=='VERIFY':
                proof=self.hold['proof'];target=proof['target_m'];expected=-3. if target==.024 else 0.
                if row['stamp_ns']<proof['terminal_ros_ns'] or now-row['receipt_age_s']<proof['terminal_monotonic_s']:return
                if not proof['records'] and not observe.stationary_hold_sample(row,target,expected):
                    proof['prehold_samples']+=1
                    return
                if len(proof['records'])>=4096:raise ValueError('task hand holding evidence capacity exceeded')
                proof['records'].append(self.wire_snapshot(row))
                if row['stamp_ns']-proof['records'][0]['snapshot']['stamp_ns']>=1000000000:
                    rows=[record['snapshot'] for record in proof['records']]
                    errors=observe.hold_errors(rows,target,expected,terminal_ros_ns=proof['terminal_ros_ns'],
                        terminal_monotonic_s=proof['terminal_monotonic_s'])
                    if errors:raise ValueError('; '.join(errors))
                    verified_at=self.clock()
                    if verified_at>=self.hold['deadline']:
                        raise ValueError('task hand post-terminal holding exceeded original five-second endpoint deadline')
                    gc_exit=self.restore_close_gc('verified')
                    if gc_exit is not None and self.clock()>=self.hold['deadline']:
                        gc_exit['exit_reason']='failure'
                        raise ValueError('task hand post-terminal holding exceeded original five-second endpoint deadline')
                    done=self.hold['done'];self.hold=None;proof.update(verified=True,verified_monotonic_s=verified_at)
                    self.mode='HOLD';self.held_ff=expected;self.operation_failed=None;done()
        except (ValueError,TypeError,AttributeError,KeyError,RuntimeError) as error:self.fault(str(error))

    def finalize(self,final_state,reason,done):
        if final_state not in ('SUCCESS','FAILED'):raise ValueError('hand effort cleanup requires a task terminal state')
        self.restore_close_gc('endpoint_teardown')
        if self.finished:done(final_state,reason);return
        if self.final_outcome is None or final_state=='FAILED' and self.final_outcome[0]!='FAILED':
            self.final_outcome=(final_state,reason)
        if self.finalizing:return
        self.finalizing=True;self.operation_failed=None
        def stopped(state=None,why=None):
            if self.final_outcome[0]=='FAILED' or state is None:state,why=self.final_outcome
            self.configuration.stop('task terminal: '+str(why));self.finished=True;self.mode='STOPPED';self.hold=None
            done(state,why)
        if self.configuration.state=='NEW':stopped();return
        try:
            row=self.snapshot()
            safe=(self.configuration.state=='READY' and self.mode=='HOLD' and self.held_ff==0.
                and not self.configuration.pending and not getattr(self.node,'shared_hand_stop_unconfirmed',False)
                and not getattr(self.node,'shared_hand_cancel_inflight',0))
            if not safe:raise ValueError('held or unresolved effort retained at reserved PID17 until owned SDK stop')
            if getattr(self.node,'arm_motion_cancel_probe',False) and final_state=='FAILED':
                from .arm_stop_feedback import REASON
                if reason=='ompl_to_pre_grasp: '+REASON:
                    self.event('restoration_skipped',reason=ARM_STOP_RESERVATION,reservation_retained=True)
                    stopped()
                    return
            def restored():
                self.event('restored_after_zero');stopped()
            def failed(error):
                self.event('restore_failed',reason=str(error))
                stopped('FAILED',reason or 'hand effort restoration failed: '+str(error))
            self.configuration.restore(row,now_ros_ns=self.node.get_clock().now().nanoseconds,
                now_monotonic_s=self.clock(),actions_terminal=True,done=restored,failed=failed)
        except (ValueError,TypeError,AttributeError,KeyError,RuntimeError) as error:
            self.event('restoration_skipped',reason=str(error),reservation_retained=True)
            stopped('FAILED' if final_state=='SUCCESS' else final_state,reason or str(error))

    def report(self):
        return dict(policy=POLICY,effort_contract=deepcopy(effort.SPEC),mode=self.mode,
            configuration=self.configuration.report(),input_identity=deepcopy(self.inputs),events=deepcopy(self.events),
            sampled_controller_states=self.samples,maximum_observed_command_output_n=self.maximum_output,
            contact_force_measured=False,holding_feedforward_n=self.held_ff,finished=self.finished,
            release_waveform=self.release_waveform,
            **({'close_gc_policy':CLOSE_GC_POLICY} if self.defer_close_gc else {}))
