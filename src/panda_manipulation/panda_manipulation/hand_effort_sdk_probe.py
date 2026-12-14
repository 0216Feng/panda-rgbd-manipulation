"""Explicit empty-hand Gazebo exercise; no arm goals or object-grasp claims."""
from copy import deepcopy
from collections import deque
from collections.abc import Sequence
from hashlib import sha256
import json
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from . import bounded_hand_effort as effort,hand_effort_observation as observe
from .shared_hand_execution import JOINTS,ARM_JOINTS,measured_feedback,settling_motion_feedback
from .wrist_seed import HOME
from .hand_cancellation import uuid_values

POLICY='empty_hand_bounded_effort_sdk_probe_v1'
TOPIC='/bounded_hand_effort_result'


def json_evidence(value):
    invalid=[]
    def visit(item,path):
        if item is None or type(item) in (bool,int,str):return item
        if type(item) is float:
            if effort.finite(item):return item
            invalid.append(path);return dict(invalid_nonfinite=repr(item))
        if isinstance(item,dict):return {str(key):visit(v,path+'.'+str(key)) for key,v in item.items()}
        if isinstance(item,Sequence) and not isinstance(item,(str,bytes,bytearray)):
            return [visit(v,path+f'[{i}]') for i,v in enumerate(item)]
        invalid.append(path);return dict(invalid_type=type(item).__name__,observed_repr=repr(item))
    return visit(value,'root'),invalid


def arm_home_errors(message):
    try:
        names=list(message.name);p=list(message.position);v=list(message.velocity)
        if (len(names)!=len(p) or len(names)!=len(v) or len(set(names))!=len(names)
                or set(ARM_JOINTS+JOINTS)!=set(names) or not all(effort.finite(x) for x in p+v)):
            raise ValueError('joint data incomplete, duplicate or nonfinite')
        values=dict(zip(names,zip(p,v)))
        if any(abs(values[name][0]-home)>.01 or abs(values[name][1])>.02 for name,home in zip(ARM_JOINTS,HOME)):
            raise ValueError('arm not stationary at original home')
        if any(not 0.<=values[name][0]<=.040001 or abs(values[name][1])>.200001 for name in JOINTS):
            raise ValueError('finger feedback outside original limits')
        return []
    except (TypeError,AttributeError,ValueError) as error:return [str(error)]


def installed_inputs(share,controller_share,pid_share):
    share,controller_share,pid_share=map(Path,(share,controller_share,pid_share))
    versions={name:ET.parse(path/'package.xml').getroot().findtext('version')
        for name,path in [('joint_trajectory_controller',controller_share),('control_toolbox',pid_share)]}
    if versions!={'joint_trajectory_controller':'4.39.0','control_toolbox':'4.10.0'}:
        raise ValueError('unsupported installed controller/PID versions')
    model=share/'urdf/panda_balanced.urdf.xacro';gz=share/'urdf/panda_gz.urdf.xacro'
    root=ET.fromstring(model.read_bytes());hardware=ET.fromstring(gz.read_bytes())
    for index,joint in enumerate(JOINTS):
        source=root.find(f"joint[@name='{joint}']")
        if (source is None or source.get('type')!='prismatic' or
                source.find('axis').get('xyz')!=('0 1 0' if index==0 else '0 -1 0')):
            raise ValueError('finger axes/type differ from effort sign convention')
        limits=source.find('limit')
        if [float(limits.get(k)) for k in ('lower','upper','effort','velocity')]!=[0.,.04,20.,.2]:
            raise ValueError('original finger hardware limits changed')
        interface=hardware.find(f"ros2_control/joint[@name='{joint}']/command_interface[@name='effort']")
        if interface is None or [float(interface.find(f"param[@name='{k}']").text) for k in ('min','max')]!=[-20.,20.]:
            raise ValueError('Gazebo effort interface limits differ')
    libraries={name:path.resolve(strict=True) for name,path in dict(
        controller=controller_share.parents[1]/'lib/libjoint_trajectory_controller.so',
        pid=pid_share.parents[1]/'lib/libcontrol_toolbox.so').items()}
    files=[model,gz,share/'config/gazebo_controllers.yaml',controller_share/'package.xml',pid_share/'package.xml',*libraries.values()]
    return dict(package_versions=versions,library_paths={key:str(path) for key,path in libraries.items()},
        files_sha256={str(path):sha256(path.read_bytes()).hexdigest() for path in files},model_limits_verified=True)


def controller_identity(response):
    matches=[value for value in response.controller if value.name=='panda_hand_controller']
    if (len(matches)!=1 or matches[0].state!='active' or
            matches[0].type!='joint_trajectory_controller/JointTrajectoryController' or
            sorted(matches[0].claimed_interfaces)!=sorted(joint+'/effort' for joint in JOINTS)):
        raise ValueError('active hand controller/claimed effort interfaces not verified')
    return dict(name=matches[0].name,state=matches[0].state,type=matches[0].type,
        claimed_interfaces=list(matches[0].claimed_interfaces))


def main(args=None):
    from .ros_helpers import require_ros2
    rclpy=require_ros2()
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter,parameter_value_to_python
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
    from rcl_interfaces.srv import GetParameters,SetParametersAtomically
    from controller_manager_msgs.srv import ListControllers
    from control_msgs.action import FollowJointTrajectory
    from control_msgs.msg import JointTrajectoryControllerState
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from rosidl_runtime_py.set_message import set_message_fields
    from rosidl_runtime_py.convert import message_to_ordereddict
    from ament_index_python.packages import get_package_share_directory

    class Probe(Node):
        def __init__(self):
            super().__init__('hand_effort_sdk_probe')
            self.declare_parameter('allow_simulated_empty_hand_exercise',False)
            self.declare_parameter('linger_after_result',True)
            self.publisher=self.create_publisher(String,TOPIC,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.latest_joint=None;self.joint_candidates=deque(maxlen=512);self.latest_jtc=None
            self.error=None;self.history=[];self.pending=[];self.invalid_controller_observations=[]
            self.recording=False;self.start_ros_ns=None;self.last_raw=None;self.duplicates=0;self.prefix_ignored=0
            self.phases=[];self.parameter_events=[];self.input_identity=None;self.reserved=False;self.restored=False
            self.initial_controller=None
            self.controller_queries=[];self.next_startup_query=0.
            self.held_ff=0.;self.started=time.monotonic();self.deadline=self.started+50.
            self.initial_zero_index=None;self.current_handle=None;self.pending_send=None
            self.create_subscription(JointState,'/joint_states',self.on_joint,qos_profile_sensor_data)
            self.create_subscription(JointTrajectoryControllerState,'/panda_hand_controller/controller_state',self.on_jtc,10)
            self.get_client=self.create_client(GetParameters,'/panda_hand_controller/get_parameters')
            self.set_client=self.create_client(SetParametersAtomically,'/panda_hand_controller/set_parameters_atomically')
            self.list_client=self.create_client(ListControllers,'/controller_manager/list_controllers')
            self.action=ActionClient(self,FollowJointTrajectory,'/panda_hand_controller/follow_joint_trajectory')
            self.stage='admission';self.final=None

        def on_joint(self,message):
            self.latest_joint=(message,time.monotonic());self.joint_candidates.append(self.latest_joint)
            if self.recording:
                errors=arm_home_errors(message)
                if errors:self.error='empty-hand joint feedback: '+'; '.join(errors)

        def on_jtc(self,message):
            now=time.monotonic();self.latest_jtc=(message,now)
            if not self.recording:return
            raw=deepcopy(message_to_ordereddict(message))
            ns=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            if ns<self.start_ros_ns:self.prefix_ignored+=1;return
            if self.last_raw is not None:
                old_ns,old_raw=self.last_raw
                if ns<old_ns or ns==old_ns and raw!=old_raw:
                    self.error='controller header reordered or changed at identical stamp';return
                if ns==old_ns:self.duplicates+=1;return
            if len(self.pending)+len(self.history)>=4096:self.error='controller observation capacity exceeded';return
            self.last_raw=(ns,raw);self.pending.append((message,raw,now))

        def spin(self):
            if time.monotonic()>self.deadline:raise RuntimeError('empty-hand overall deadline exceeded')
            rclpy.spin_once(self,timeout_sec=.02)
            if self.error:raise RuntimeError(self.error)
            while self.pending:
                message,raw,received=self.pending[0];now=time.monotonic();ros=self.get_clock().now().nanoseconds
                stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
                if stamp>ros:
                    if now-received>.5:raise RuntimeError('controller future header did not align within freshness limit')
                    break
                try:row=observe.sample(message,ros,now-received,now)
                except (ValueError,TypeError,AttributeError) as error:
                    self.invalid_controller_observations.append(dict(raw_message=raw,received_monotonic_s=received,
                        observed_monotonic_s=now,observed_ros_ns=ros,reason=str(error)))
                    raise
                self.history.append(dict(raw_message=raw,snapshot=row));self.pending.pop(0)
            if self.recording:self.feedback(stationary=False)

        def until(self,predicate,timeout,reason):
            deadline=min(self.deadline,time.monotonic()+timeout)
            while time.monotonic()<deadline:
                if predicate():
                    if time.monotonic()>deadline:raise RuntimeError(reason)
                    return
                self.spin()
            raise RuntimeError(reason)

        def future(self,future,timeout,reason):
            self.until(future.done,timeout,reason)
            return future.result()

        def service(self,client,request,name):
            if not client.service_is_ready():raise RuntimeError(name+' service unavailable')
            pending=client.call_async(request)
            try:return self.future(pending,1.,name+' RPC timeout')
            except Exception:
                client.remove_pending_request(pending);raise

        def parameters(self,reserved):
            names=list(effort.controller_requirements(reserved=reserved))
            request=GetParameters.Request(names=names);before=time.monotonic()
            response=self.service(self.get_client,request,'get_parameters')
            if len(response.values)!=len(names):raise RuntimeError('parameter response shape differs')
            values={name:parameter_value_to_python(value) for name,value in zip(names,response.values)}
            errors=effort.controller_errors(values,reserved=reserved)
            self.parameter_events.append(dict(kind='readback',reserved=reserved,requested_monotonic_s=before,
                received_monotonic_s=time.monotonic(),values=values,errors=errors))
            if errors:raise RuntimeError('; '.join(errors))
            return values

        def update(self,values,label):
            request=SetParametersAtomically.Request(parameters=[Parameter(name,value=value).to_parameter_msg() for name,value in values.items()])
            before=time.monotonic();response=self.service(self.set_client,request,label)
            self.parameter_events.append(dict(kind=label,requested_monotonic_s=before,received_monotonic_s=time.monotonic(),
                values=values,successful=response.result.successful,reason=response.result.reason))
            if response.result.successful is not True:raise RuntimeError(label+' rejected: '+response.result.reason)

        def feedback(self,stationary):
            now_ns=self.get_clock().now().nanoseconds
            selected=next(((message,received) for message,received in reversed(self.joint_candidates)
                if 0<message.header.stamp.sec*1000000000+message.header.stamp.nanosec<=now_ns),None)
            if selected is None:raise ValueError('clock-aligned joint feedback missing')
            message,received=selected
            errors=arm_home_errors(message)
            if errors:raise ValueError('; '.join(errors))
            method=measured_feedback if stationary else settling_motion_feedback
            return method(message,now_ns*1e-9,time.monotonic()-received)

        def active(self):
            sent=time.monotonic();response=self.service(self.list_client,ListControllers.Request(),'controller identity')
            if len(self.controller_queries)>=200:raise RuntimeError('controller startup query capacity exceeded')
            self.controller_queries.append(dict(requested_monotonic_s=sent,received_monotonic_s=time.monotonic(),
                raw_response=message_to_ordereddict(response)))
            identity=controller_identity(response)
            return dict(identity=identity,requested_monotonic_s=sent,received_monotonic_s=time.monotonic())

        def action_phase(self,target,name):
            self.stage=name;self.parameters(True);parameter_index=len(self.parameter_events)-1
            identity=self.active();start=self.feedback(stationary=True);start_observed=time.monotonic()
            if time.monotonic()-identity['received_monotonic_s']>.5:raise RuntimeError('active-controller admission became stale')
            if not self.history:raise RuntimeError('prior effort observation missing')
            prior=self.history[-1]['snapshot'];prior_index=len(self.history)-1
            if (time.monotonic()-prior['observed_monotonic_s']+prior['receipt_age_s']>.5
                    or not 0<=self.get_clock().now().nanoseconds-prior['stamp_ns']<=500000000
                    or any(abs(value-self.held_ff)>1e-6 for value in prior['reconstructed_feedforward_n'])):
                raise RuntimeError('previous feedforward lacks fresh acknowledged history')
            if any(abs(value)>1e-8 for value in prior['reference_velocities_m_s']):
                raise RuntimeError('previous controller reference is not at rest')
            data=effort.command(start['positions'][-2:],target,self.held_ff,previous_reference=prior['reference_positions_m'])
            goal=FollowJointTrajectory.Goal();set_message_fields(goal.trajectory,deepcopy(dict(joint_names=data['joint_names'],points=[
                dict(positions=p['positions'],velocities=p['velocities'],accelerations=p['accelerations'],effort=p['effort'],
                    time_from_start=dict(sec=int(p['time_from_start_s']),nanosec=0)) for p in data['points']])))
            goal.goal_time_tolerance.sec=4
            set_message_fields(goal,deepcopy(dict(path_tolerance=data['path_tolerance'],goal_tolerance=data['goal_tolerance'])))
            phase=dict(stage=name,target_m=target,goal=data,active_controller=identity,start_feedback=start,
                start_feedback_observed_monotonic_s=start_observed,
                actual_goal=message_to_ordereddict(goal),action_name='/panda_hand_controller/follow_joint_trajectory',
                configuration_readback_index=parameter_index,
                previous_effort_observation_index=prior_index,sent_ros_ns=self.get_clock().now().nanoseconds,
                sent_monotonic_s=time.monotonic(),accepted=None,holding_verified=False)
            self.phases.append(phase)
            self.pending_send=self.action.send_goal_async(goal)
            handle=self.future(self.pending_send,5.,'hand action acceptance timeout');self.pending_send=None
            self.current_handle=handle if handle.accepted else None
            phase.update(accepted=handle.accepted,accepted_monotonic_s=time.monotonic(),goal_uuid=uuid_values(handle.goal_id))
            if not handle.accepted:raise RuntimeError('hand action rejected')
            response=self.future(handle.get_result_async(),15.,'hand action result timeout')
            self.current_handle=None
            phase.update(action_status=response.status,error_code=response.result.error_code,error_string=response.result.error_string,
                terminal_monotonic_s=time.monotonic(),terminal_ros_ns=self.get_clock().now().nanoseconds)
            if response.status!=4 or response.result.error_code!=0:raise RuntimeError('hand action terminal failed')
            expected=-3. if target==.024 else 0.;window=[];indices=[];cursor=0;end=time.monotonic()+5.
            while time.monotonic()<end:
                while cursor<len(self.history):
                    record=self.history[cursor];cursor+=1;row=record['snapshot']
                    if (row['observed_monotonic_s']-row['receipt_age_s']<phase['terminal_monotonic_s']
                            or row['stamp_ns']<phase['terminal_ros_ns']):continue
                    stationary=(all(abs(v-target)<=.004 for v in row['feedback_positions_m'])
                        and all(abs(v)<=.002 for v in row['feedback_velocities_m_s']))
                    aligned=(all(abs(v-target)<=1e-9 for v in row['reference_positions_m'])
                        and all(abs(v-expected)<=1e-6 for v in row['reconstructed_feedforward_n']))
                    if not window and not (stationary and aligned):continue
                    window.append(row);indices.append(cursor-1)
                    if row['stamp_ns']-window[0]['stamp_ns']>=1000000000:
                        errors=observe.hold_errors(window,target,expected,terminal_ros_ns=phase['terminal_ros_ns'],
                            terminal_monotonic_s=phase['terminal_monotonic_s'])
                        if errors:raise RuntimeError('; '.join(errors))
                        phase.update(holding_verified=True,hold_samples=window,hold_sample_indices=indices,
                            verified_monotonic_s=time.monotonic())
                        self.held_ff=expected;return
                self.spin()
            phase.update(hold_samples=window,hold_sample_indices=indices)
            raise RuntimeError('one-second post-success holding proof not established')

        def run(self):
            if (self.get_parameter('allow_simulated_empty_hand_exercise').value is not True
                    or self.get_parameter('use_sim_time').value is not True):
                raise RuntimeError('explicit simulation-only empty-hand admission required')
            if (os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST'
                    or not os.environ.get('GZ_PARTITION','').startswith('panda_benchmark_')):
                raise RuntimeError('dedicated loopback-only owned Gazebo environment required')
            self.input_identity=installed_inputs(get_package_share_directory('panda_manipulation'),
                get_package_share_directory('joint_trajectory_controller'),get_package_share_directory('control_toolbox'))
            def ready():
                if not (all(c.service_is_ready() for c in (self.get_client,self.set_client,self.list_client))
                        and self.action.server_is_ready()):return False
                names=self.get_node_names_and_namespaces()
                required=('controller_manager','panda_hand_controller')
                counts=[sum(name==wanted and namespace=='/' for name,namespace in names) for wanted in required]
                if any(count>1 for count in counts):raise RuntimeError('duplicate controller graph identity')
                if counts!=[1,1]:return False
                if len(self.get_publishers_info_by_topic('/panda_hand_controller/controller_state'))!=1:return False
                try:self.feedback(stationary=True)
                except ValueError:return False
                if time.monotonic()<self.next_startup_query:return False
                self.next_startup_query=time.monotonic()+.2
                try:self.initial_controller=self.active();return True
                except ValueError:return False
            self.until(ready,max(0.,self.started+30.-time.monotonic()),'original startup deadline exceeded')
            original=self.parameters(False)
            self.update(effort.reservation_updates(original),'reserve_effort_profile');self.reserved=True
            self.parameters(True);self.start_ros_ns=self.get_clock().now().nanoseconds;self.recording=True
            self.until(lambda:bool(self.history),2.,'fresh post-configuration controller sample unavailable')
            if any(abs(v)>1e-6 for v in self.history[-1]['snapshot']['reconstructed_feedforward_n']):
                raise RuntimeError('initial zero-feedforward command not observed')
            self.initial_zero_index=len(self.history)-1
            self.action_phase(.024,'close_hold');self.action_phase(.035,'open_release')
            self.recording=False
            self.stage='restore_parameters'
            self.update({name:original[name] for name in effort.reservation_updates(original)},'restore_effort_profile')
            self.parameters(False);self.restored=True;self.recording=False
            if any(sha256(Path(path).read_bytes()).hexdigest()!=value for path,value in self.input_identity['files_sha256'].items()):
                raise RuntimeError('installed model/controller inputs changed')

        def finish(self,error):
            self.recording=False
            cancel=dict(requested=False,acknowledged=False)
            if error and self.current_handle is not None:
                try:
                    pending=self.current_handle.cancel_goal_async();cancel['requested']=True;end=time.monotonic()+1.
                    while not pending.done() and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.02)
                    cancel['acknowledged']=pending.done() and pending.result().return_code==0
                except (RuntimeError,AttributeError):pass
            if error and self.pending_send is not None:
                def cancel_late(future):
                    try:
                        handle=future.result()
                        if handle.accepted:handle.cancel_goal_async()
                    except (RuntimeError,AttributeError):pass
                self.pending_send.add_done_callback(cancel_late)
            self.final=dict(policy=POLICY,effort_contract=deepcopy(effort.SPEC),observation_contract=deepcopy(observe.SPEC),
                final_state='FAILED' if error else 'SUCCESS',failure_reason=error,stage=self.stage,phases=self.phases,
                parameter_events=self.parameter_events,controller_observations=self.history,input_identity=self.input_identity,
                initial_controller=self.initial_controller,
                controller_queries=self.controller_queries,
                invalid_controller_observations=self.invalid_controller_observations,initial_zero_observation_index=self.initial_zero_index,
                pending_controller_samples_at_stop=len(self.pending),
                parameters_reserved=self.reserved,parameters_restored=self.restored,duplicate_samples=self.duplicates,
                preconfiguration_samples_ignored=self.prefix_ignored,linger_after_result=self.get_parameter('linger_after_result').value is True,
                arm_actions_sent=0,object_grasp_claimed=False,contact_force_measured=False,qualification=False,
                failure_cancel=cancel,pending_acceptance_at_failure=error is not None and self.pending_send is not None,
                runtime_environment={key:os.environ.get(key) for key in ('ROS_DOMAIN_ID','GZ_PARTITION','ROS_LOCALHOST_ONLY','ROS_AUTOMATIC_DISCOVERY_RANGE')},
                started_monotonic_s=self.started,completed_monotonic_s=time.monotonic())
            self.final,invalid=json_evidence(self.final)
            if invalid:
                self.final.update(final_state='FAILED',failure_reason=error or 'nonfinite/invalid observation evidence',
                    invalid_evidence_paths=invalid)
            self.message=String(data=json.dumps(self.final,allow_nan=False));self.publisher.publish(self.message)
            self.get_logger().info(json.dumps(dict(final_state=self.final['final_state'],stage=self.stage,
                failure_reason=self.final['failure_reason'])))
            self.timer=self.create_timer(.5,lambda:self.publisher.publish(self.message))

    rclpy.init(args=args);node=Probe()
    try:
        try:node.run();node.finish(None)
        except (ValueError,RuntimeError,TypeError,AttributeError,KeyError,OSError) as error:node.finish(str(error))
        if node.get_parameter('linger_after_result').value:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()
