"""Task-owned asynchronous controller configuration; never sends motion goals."""
from copy import deepcopy
import time

from . import bounded_hand_effort as effort,hand_effort_observation as observe
from .hand_effort_sdk_probe import controller_identity

POLICY='task_owned_hand_effort_configuration_v1'


class ControllerConfiguration:
    def __init__(self,node,*,clock=time.monotonic):
        from rcl_interfaces.srv import GetParameters,SetParametersAtomically
        from controller_manager_msgs.srv import ListControllers
        self.node=node;self.clock=clock;self.events=[];self.state='NEW';self.pending=False
        self.reservation_applied=False;self.restoration_applied=False;self.original=None
        self.generation=0;self.failure=None;self.stop_reason=None
        self.owner_failed=None;self.failure_reason=None
        self._abandon_initial_list=None
        self.get=node.create_client(GetParameters,'/panda_hand_controller/get_parameters')
        self.set=node.create_client(SetParametersAtomically,'/panda_hand_controller/set_parameters_atomically')
        self.list=node.create_client(ListControllers,'/controller_manager/list_controllers')

    def fail(self,reason):
        if self._abandon_initial_list is not None:
            self._abandon_initial_list('configuration failed before first controller-list request')
        self.state='FAILED';self.failure_reason=str(reason);self.generation+=1
        callback=self.failure or self.owner_failed;self.failure=None;self.owner_failed=None
        if callback is not None:callback(str(reason))

    def rpc(self,label,client,request,received,*,wait_for_initial_list=False):
        from rosidl_runtime_py.convert import message_to_ordereddict
        if self.state not in ('CONFIGURING','READY','RESTORING') or self.stop_reason is not None:
            raise ValueError('controller configuration work after terminal failure/stop')
        if wait_for_initial_list and (label!='active_controller' or client is not self.list
                or self.state!='CONFIGURING' or self.events):
            raise ValueError('only the initial read-only controller-list RPC may wait for discovery')
        if self.pending:raise ValueError('overlapping hand effort configuration RPC')
        if len(self.events)>=32:raise ValueError('hand effort configuration event capacity exceeded')
        budget=getattr(self.node,'computation_budget',None)
        if budget is not None:budget.admit('hand_effort_'+label)
        event=dict(sequence=len(self.events)+1,kind=label,requested_monotonic_s=self.clock(),
            request=deepcopy(message_to_ordereddict(request)),received_monotonic_s=None,response=None,
            error=None,accepted=False)
        self.events.append(event);self.pending=True;generation=self.generation
        finished=False
        timer=None
        sent=False
        def clear_wait():
            nonlocal timer
            if wait_for_initial_list:self._abandon_initial_list=None
            if timer is not None:
                timer.cancel()
                self.node.destroy_timer(timer)
                timer=None
        def done(response=None,reason=None):
            nonlocal finished
            if finished:
                event['duplicate_callback']=True
                if self.stop_reason is None:self.fail('duplicate hand effort configuration callback')
                return
            clear_wait()
            finished=True;self.pending=False;event['received_monotonic_s']=self.clock()
            if response is not None:
                event['response']=deepcopy(message_to_ordereddict(response))
                if label=='reserve' and response.result.successful:self.reservation_applied=True
                if label=='restore' and response.result.successful:self.restoration_applied=True
            if generation!=self.generation or self.stop_reason is not None:
                event['error']='configuration reply after task stop or invalidation';return
            elapsed=event['received_monotonic_s']-event['requested_monotonic_s']
            if reason is not None or not 0.<=elapsed<=1.:
                event['error']=str(reason or 'configuration RPC exceeded original one-second deadline')
                self.fail(event['error']);return
            try:
                # Completion may publish a terminal snapshot before returning.
                event['accepted']=True
                received(response)
            except (ValueError,TypeError,KeyError,AttributeError,RuntimeError) as error:
                event['accepted']=False;event['error']=str(error);self.fail(event['error'])
        def dispatch(timeout):
            nonlocal sent
            sent=True
            self.node.call_place_precheck_service(client,request,lambda response:done(response),
                lambda reason:done(reason=reason),timeout_s=timeout,remove_pending_on_failure=True)
        if not wait_for_initial_list:
            dispatch(1.)
            return

        def abandon(reason):
            nonlocal finished
            clear_wait()
            finished=True;self.pending=False
            event.update(received_monotonic_s=self.clock(),error=reason)

        def remaining():
            budget_left=budget.check() if budget is not None else 1.
            rpc_left=1.-(self.clock()-event['requested_monotonic_s'])
            if not 0.<rpc_left<=1.:
                raise ValueError('controller list discovery exceeded the original one-second RPC deadline')
            return min(rpc_left,budget_left)

        def observe():
            nonlocal timer
            if finished or sent:return
            if (generation!=self.generation or self.stop_reason is not None
                    or not self.node.active):
                abandon('initial controller-list observation stopped before submission')
                return
            try:
                remaining()
                count=self.node.count_services('/controller_manager/list_controllers')
                if count>1:raise ValueError('controller-list service has multiple providers')
                if count==1 and client.service_is_ready():
                    clear_wait()
                    dispatch(remaining())
                elif timer is None:
                    from rclpy.clock import Clock,ClockType
                    timer=self.node.create_timer(.02,observe,clock=Clock(clock_type=ClockType.STEADY_TIME))
            except (ValueError,RuntimeError,TypeError,AttributeError) as error:
                done(reason=str(error))

        self._abandon_initial_list=abandon
        observe()

    def read_parameters(self,reserved,done):
        from rcl_interfaces.srv import GetParameters
        from rclpy.parameter import parameter_value_to_python
        names=list(effort.controller_requirements(reserved=reserved))
        request=GetParameters.Request(names=names)
        def received(response):
            if len(response.values)!=len(names):raise ValueError('controller parameter response shape differs')
            values={name:parameter_value_to_python(value) for name,value in zip(names,response.values)}
            errors=effort.controller_errors(values,reserved=reserved)
            if errors:raise ValueError('; '.join(errors))
            done(values)
        self.rpc('read_reserved' if reserved else 'read_original',self.get,request,received)

    def write(self,label,values,done):
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter
        request=SetParametersAtomically.Request(parameters=[Parameter(name,value=value).to_parameter_msg()
            for name,value in values.items()])
        def received(response):
            if response.result.successful is not True:raise ValueError('atomic controller '+label+' rejected: '+response.result.reason)
            done()
        self.rpc(label,self.set,request,received)

    def configure(self,done,failed,*,wait_for_initial_list=False):
        from controller_manager_msgs.srv import ListControllers
        if self.state!='NEW' or self.pending or self.stop_reason is not None:
            failed('hand effort controller configuration cannot restart');return
        self.state='CONFIGURING';self.failure=failed;self.owner_failed=failed
        def verified(_):
            self.state='READY';self.failure=None;done()
        def read_original(values):
            self.original=deepcopy(values)
            self.write('reserve',effort.reservation_updates(values),lambda:self.read_parameters(True,verified))
        def active(response):
            controller_identity(response)
            self.read_parameters(False,read_original)
        try:self.rpc('active_controller',self.list,ListControllers.Request(),active,
                     wait_for_initial_list=wait_for_initial_list)
        except (ValueError,RuntimeError,TypeError,AttributeError) as error:self.fail(str(error))

    def restore(self,zero_snapshot,*,now_ros_ns,now_monotonic_s,actions_terminal,done,failed):
        if self.state!='READY' or self.pending or self.stop_reason is not None:
            failed('hand effort restoration lacks a ready owned configuration');return
        try:
            if actions_terminal is not True:raise ValueError('cannot restore PID limit with an unresolved hand action')
            row=zero_snapshot
            derived=observe.reconstruct(row['error_positions_m'],row['error_velocities_m_s'],row['commanded_output_effort_n'])
            arrays=[row[prefix+key] for key in ('positions_m','velocities_m_s')
                for prefix in ('reference_','feedback_','error_')]
            if (not all(observe.vector(v) for v in arrays) or any(abs(e-(r-f))>1e-9
                    for values in (arrays[:3],arrays[3:]) for r,f,e in zip(*values))):
                raise ValueError('zero-effort reference/feedback/error are inconsistent')
            if (row['policy']!=observe.POLICY or row['joint_names']!=effort.JOINTS
                    or row['reference_effort_available'] is not False or row['contact_force_measured'] is not False
                    or not effort.finite(now_monotonic_s) or type(now_ros_ns) is not int
                    or type(row['stamp_ns']) is not int or row['stamp_ns']<=0
                    or not effort.finite(row['observed_monotonic_s']) or not effort.finite(row['receipt_age_s'])
                    or not 0<=row['receipt_age_s']<=.5 or row['observed_monotonic_s']>now_monotonic_s
                    or not 0<=now_ros_ns-row['stamp_ns']<=500000000
                    or not 0<=now_monotonic_s-row['observed_monotonic_s']+row['receipt_age_s']<=.5
                    or any(abs(v)>1e-6 for v in derived['reconstructed_feedforward_n'])
                    or any(abs(v)>1e-8 for v in row['reference_velocities_m_s'])
                    or any(abs(v)>.002 for v in row['feedback_velocities_m_s'])):
                raise ValueError('PID restoration requires fresh stationary zero-feedforward evidence')
        except (ValueError,KeyError,TypeError,AttributeError) as error:
            failed(str(error));return
        self.state='RESTORING';self.failure=failed;self.owner_failed=failed
        def verified(_):
            self.state='RESTORED';self.failure=None;done()
        try:
            values={key:self.original[key] for key in effort.reservation_updates(self.original)}
            self.write('restore',values,lambda:self.read_parameters(False,verified))
        except (ValueError,RuntimeError,TypeError,AttributeError) as error:self.fail(str(error))

    def stop(self,reason):
        if self._abandon_initial_list is not None:
            self._abandon_initial_list('configuration stopped before first controller-list request')
        self.stop_reason=str(reason);self.generation+=1;self.state='STOPPED';self.failure=None;self.owner_failed=None
        self.events.append(dict(sequence=len(self.events)+1,kind='stop',reason=self.stop_reason,
            observed_monotonic_s=self.clock(),pending_rpc=self.pending,
            reservation_retained=self.reservation_applied and not self.restoration_applied))

    def report(self):
        return dict(policy=POLICY,state=self.state,events=deepcopy(self.events),pending_rpc=self.pending,
            reservation_applied=self.reservation_applied,restoration_applied=self.restoration_applied,
            stop_reason=self.stop_reason,failure_reason=self.failure_reason,motion_goals_sent=0)
