"""Non-controller wall allowance shared by task search, checks and recovery."""
from copy import deepcopy
from math import isfinite
import time
import weakref

POLICY='shared_task_computation_budget_v1'
LIMIT_S=40.


class BudgetExceeded(RuntimeError):
    pass


class ComputationBudget:
    def __init__(self,clock=time.monotonic):
        self.clock=clock;self.events=[];self.started=False;self.terminal=False
        self.consumed=0.;self.last=None;self.paused=None;self.exhausted=False
    def _tick(self):
        now=self.clock()
        if not isfinite(now) or self.last is not None and now<self.last:
            raise BudgetExceeded('computation budget monotonic clock invalid')
        if self.started and not self.terminal and self.paused is None:self.consumed+=now-self.last
        self.last=now
        return now
    def _record(self,kind,label=''):
        if len(self.events)>=1024:raise BudgetExceeded('computation budget evidence capacity exceeded')
        self.events.append(dict(sequence=len(self.events)+1,kind=kind,label=label,
            monotonic_s=self.last,consumed_s=self.consumed))
    def start(self):
        if self.started or self.terminal:raise BudgetExceeded('computation budget cannot restart')
        self._tick();self.started=True;self._record('start','shared_initial_admission')
    def check(self):
        if not self.started or self.terminal:raise BudgetExceeded('computation budget not running')
        self._tick()
        if self.consumed>=LIMIT_S:
            if not self.exhausted:self.exhausted=True;self._record('exhausted')
            raise BudgetExceeded('shared computation budget exhausted; controller admission closed')
        return LIMIT_S-self.consumed
    def admit(self,label):
        if len(self.events)>=1019:raise BudgetExceeded('computation budget evidence capacity reached')
        remaining=self.check()
        if self.paused is not None:raise BudgetExceeded('work admission during controller wait is forbidden')
        self._record('admission',label)
        return remaining
    def pause_controller(self,label):
        self.admit(label)
        self.paused=label;self._record('controller_wait_begin',label)
    def resume_controller(self,label,completed):
        if self.terminal:return
        if self.paused!=label:raise BudgetExceeded('controller wait identity differs')
        self._tick();self.paused=None;self._record('controller_wait_end',label)
        self.events[-1]['request_completed']=bool(completed)
    def finish(self,success):
        if self.terminal:
            if success and (self.exhausted or self.events[-1]['kind']!='finish_success'):
                raise BudgetExceeded('late success cannot replace a terminal budget failure')
            return
        if success:
            self.check()
            if self.paused is not None:raise BudgetExceeded('success has an unresolved controller wait')
        elif self.started:self._tick()
        self._record('finish_success' if success else 'finish_failed')
        self.terminal=True
    def snapshot(self):
        if self.started and not self.terminal:self._tick();self._record('observation')
        return dict(policy=POLICY,limit_s=LIMIT_S,started=self.started,terminal=self.terminal,
            consumed_s=self.consumed,remaining_s=max(0.,LIMIT_S-self.consumed),exhausted=self.exhausted,
            controller_wait_open=self.paused is not None,events=deepcopy(self.events))


def readback_errors(value,success=True):
    try:
        if any(type(value[k]) not in (int,float) or not isfinite(value[k]) for k in ('limit_s','consumed_s','remaining_s')):
            raise ValueError('budget aggregate is nonfinite')
        if any(type(value[k]) is not bool for k in ('started','terminal','exhausted','controller_wait_open')):
            raise ValueError('budget boolean metadata differs')
        if value['policy']!=POLICY or value['limit_s']!=LIMIT_S or not value['started'] or not value['terminal']:
            raise ValueError('shared computation budget contract/terminal missing')
        events=value['events']
        if not 2<=len(events)<=1024 or events[0]['kind']!='start':raise ValueError('budget start/event coverage missing')
        spent=0.;paused=None;previous=None;finished=False;exhausted=False
        for i,event in enumerate(events):
            stamp=event['monotonic_s']
            if type(event['consumed_s']) not in (int,float) or not isfinite(event['consumed_s']):
                raise ValueError('budget event balance is nonfinite')
            if (event['sequence']!=i+1 or type(stamp) not in (int,float) or not isfinite(stamp)
                    or previous is not None and stamp<previous or finished):raise ValueError('budget event order/clock differs')
            if previous is not None and paused is None:spent+=stamp-previous
            if abs(spent-event['consumed_s'])>1e-8:raise ValueError('budget charged/excluded wall time does not replay')
            kind=event['kind']
            if kind=='controller_wait_begin':
                prior=events[i-1] if i else {}
                if prior.get('kind')!='admission' or prior.get('label')!=event['label'] or prior.get('monotonic_s')!=stamp:
                    raise ValueError('controller exclusion lacks its immediately bound admission')
                if paused is not None or spent>=LIMIT_S:raise ValueError('late or overlapping controller admission')
                paused=event['label']
            elif kind=='controller_wait_end':
                if paused!=event['label'] or type(event['request_completed']) is not bool:raise ValueError('controller wait pairing differs')
                paused=None
            elif kind=='admission':
                if paused is not None or spent>=LIMIT_S:raise ValueError('late work admission')
            elif kind=='exhausted':
                if spent<LIMIT_S:raise ValueError('budget exhaustion not observed')
                exhausted=True
            elif kind in ('finish_success','finish_failed'):finished=True
            elif kind not in ('start','observation'):raise ValueError('unknown budget event')
            if kind=='start' and i:raise ValueError('budget reset within task/recovery')
            previous=stamp
        if (not finished or value['controller_wait_open']!=(paused is not None)
                or abs(value['consumed_s']-spent)>1e-8 or value['exhausted']!=exhausted
                or abs(value['remaining_s']-max(0.,LIMIT_S-spent))>1e-8):raise ValueError('budget terminal aggregate differs')
        if success and (events[-1]['kind']!='finish_success' or paused is not None or exhausted or spent>=LIMIT_S):
            raise ValueError('successful task exceeded computation budget or omitted controller terminal')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['computation budget evidence: '+str(error)]


def result_readback_errors(result,native=False):
    if result.get('computation_budget_policy','none')=='none':return []
    errors=[]
    try:
        if result['computation_budget_policy']!=POLICY:raise ValueError('unknown computation budget policy')
        success=result.get('final_state')=='SUCCESS'
        errors+=readback_errors(result['computation_budget'],success)
        if success:
            begins=[e['label'] for e in result['computation_budget']['events'] if e['kind']=='controller_wait_begin']
            if native:
                if begins!=[e['action_name'] for e in result['controller_client_history']]:
                    raise ValueError('native budget waits do not bind all original/recovery controller dispatches')
            else:
                from collections import Counter
                from .velocity_limited_descent import valid_home_clearance_refusal,valid_retreat_clearance_refusal
                from .transfer_dispatch_guard import valid_refusal as valid_transfer_refusal
                continuous=result.get('enable_continuous_loaded_descent',False)
                arm_count=sum(not (valid_home_clearance_refusal(event,result.get('enable_velocity_limited_descent',False)
                        or continuous) or valid_retreat_clearance_refusal(event,continuous)
                        or valid_transfer_refusal(event,result.get('enable_transfer_duration_guard',False)))
                              for event in result['arm_timing_events'])
                expected=Counter({result['execute_trajectory_action_name']:arm_count})
                expected[result['gripper_action_name']]+=len(result['gripper_command_history'])
                if Counter(begins)!=expected:raise ValueError('Python budget waits do not bind actual arm/hand histories')
        return errors
    except (ValueError,KeyError,TypeError,AttributeError) as error:
        return errors+['task computation budget: '+str(error)]


class ClientProxy:
    def __init__(self,client,node,label,role):
        self.client=client;self.node=weakref.proxy(node);self.label=label;self.role=role
    def __getattr__(self,name):return getattr(self.client,name)
    def _budget(self):return self.node.computation_budget
    def _failure(self,error):
        from rclpy.task import Future
        if self.node.active:self.node.finish_failed(str(error))
        future=Future();future.set_exception(error);future.exception()
        return FutureGuard(future,self.node,refused=True)
    def call_async(self,request):
        try:
            if self._budget().started:self._budget().admit(self.label)
        except BudgetExceeded as error:return self._failure(error)
        return FutureGuard(self.client.call_async(request),self.node)
    def remove_pending_request(self,future):
        return self.client.remove_pending_request(getattr(future,'raw',future))
    def send_goal_async(self,goal,*,pregrasp_probe=None,**kwargs):
        if getattr(self.node,'endpoint_survey_policy','none')!='none':
            self.node.endpoint_survey_action_block_events.append(dict(action_name=self.label,role=self.role,commanded=False))
            return self._failure(ValueError('read-only endpoint survey forbids action: '+self.label))
        budget=self._budget()
        if self.role=='planning':
            trace=None
            if hasattr(self.node,'first_budgeted_plan_transport') and self.node.first_budgeted_plan_transport is None:
                from .plan_action_trace import PlanActionTrace
                trace=PlanActionTrace(self.label)
                self.node.first_budgeted_plan_transport=trace
            if not goal.planning_options.plan_only:
                if trace is not None:trace.mark('budget_admission_refused',reason='not_plan_only')
                raise BudgetExceeded('budgeted MoveGroup goal must be plan-only')
            try:
                from .shared_numeric_limits import PREGRASP_PROBE_LIMIT_S,PREGRASP_PROBE_POLICY,record_python_call
                ready=None
                if pregrasp_probe is not None:
                    if (getattr(self.node,'pregrasp_probe_policy','none')!=PREGRASP_PROBE_POLICY
                            or getattr(self.node,'numeric_limits_policy','none')=='none'):
                        raise ValueError('pre-grasp probe was not enabled')
                    if getattr(self.node,'enable_lazy_pregrasp',False):
                        from .ordered_lazy_pregrasp import ready_sequence
                        ready=ready_sequence(self.node.payload_contact_session)
                    goal.request.allowed_planning_time=min(goal.request.allowed_planning_time,PREGRASP_PROBE_LIMIT_S)
                remaining=budget.admit(self.label)
                goal.request.allowed_planning_time=min(goal.request.allowed_planning_time,remaining)
                record_python_call(self.node,goal.request,budget)
                if pregrasp_probe is not None:
                    self.node.numeric_planning_calls[-1]['pregrasp_probe']=pregrasp_probe
                    if ready is not None:
                        from .ordered_lazy_pregrasp import READY_SEQUENCE
                        self.node.numeric_planning_calls[-1][READY_SEQUENCE]=ready
            except (BudgetExceeded,ValueError) as error:
                if trace is not None:trace.mark('budget_admission_refused',reason=type(error).__name__)
                return self._failure(error)
            if trace is None:return FutureGuard(self.client.send_goal_async(goal,**kwargs),self.node)
            trace.mark('budget_admitted',budget_event_sequence=budget.events[-1]['sequence'],
                       allowed_planning_time_s=goal.request.allowed_planning_time)
            return FutureGuard(trace.submit(self.client,goal,kwargs),self.node,plan_trace=trace)
        if pregrasp_probe is not None:
            raise ValueError('pre-grasp probe cannot dispatch a controller action')
        return self._send_controller_goal(goal,kwargs)

    def send_observed_controller_goal(self,goal,before_transport):
        if (self.role!='controller' or not callable(before_transport)
                or getattr(self.node,'endpoint_survey_policy','none')!='none'):
            raise ValueError('owned controller transport observer not admitted')
        return self._send_controller_goal(goal,{},before_transport)

    def _send_controller_goal(self,goal,kwargs,before_transport=None):
        from rclpy.task import Future
        mapped=Future()
        budget=self._budget()
        try:budget.pause_controller(self.label)
        except BudgetExceeded as error:
            if before_transport is not None:raise
            return self._failure(error)
        if before_transport is not None:
            try:before_transport()
            except Exception:
                budget.resume_controller(self.label,False)
                raise
        try:raw=self.client.send_goal_async(goal,**kwargs)
        except Exception as error:
            budget.resume_controller(self.label,False);mapped.set_exception(error);return mapped
        def received(done):
            try:
                handle=done.result()
                if handle is None or not handle.accepted:
                    budget.resume_controller(self.label,False);mapped.set_result(handle)
                else:mapped.set_result(GoalProxy(handle,budget,self.label))
            except Exception as error:
                if not budget.terminal and budget.paused==self.label:budget.resume_controller(self.label,False)
                mapped.set_exception(error)
        raw.add_done_callback(received)
        return FutureGuard(mapped,self.node)


class FutureGuard:
    """Drop refused/exhausted task work; SDK cleanup callbacks stay on raw futures."""
    def __init__(self,raw,node,*,refused=False,plan_trace=None,terminal_guard=False):
        self.raw=raw;self.node=node if type(node) in weakref.ProxyTypes else weakref.proxy(node);self.refused=refused
        self.plan_trace=plan_trace
        self.terminal_guard=terminal_guard or plan_trace is not None
    def __getattr__(self,name):return getattr(self.raw,name)
    def result(self,*args,**kwargs):
        response=self.raw.result(*args,**kwargs)
        return self.plan_trace.consume_handle(response,self.node) if self.plan_trace is not None else response
    def add_done_callback(self,callback):
        def received(done):
            if self.refused:return
            budget=self.node.computation_budget
            if budget.terminal and (budget.exhausted or self.terminal_guard):return
            callback(self)
        return self.raw.add_done_callback(received)


class GoalProxy:
    def __init__(self,handle,budget,label):
        self.handle=handle;self.budget=budget;self.label=label;self.result=None
    def __getattr__(self,name):return getattr(self.handle,name)
    def get_result_async(self):
        if self.result is None:
            from rclpy.task import Future
            self.result=Future()
            def received(done):
                try:
                    result=done.result();self.budget.resume_controller(self.label,True);self.result.set_result(result)
                except Exception as error:
                    if not self.budget.terminal and self.budget.paused==self.label:self.budget.resume_controller(self.label,False)
                    self.result.set_exception(error)
            self.handle.get_result_async().add_done_callback(received)
        return self.result
