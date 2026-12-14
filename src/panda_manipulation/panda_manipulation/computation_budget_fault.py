"""Independent finite-grid observation of real pre-command budget exhaustion."""
from copy import deepcopy
import json
from math import acos,dist,isfinite
import time
from .computation_budget import POLICY,readback_errors
from .shared_hand_execution import measured_feedback,ARM_JOINTS,JOINTS
from .execution_scene_readback import _pose
from .home_feedback import HOME

PROFILE='pre_command_delay_41s_v1'
AUDIT='independent_pre_command_budget_refusal'
SPEC=dict(profile=PROFILE,delay_s=41.,budget_limit_s=40.,sample_period_s=.1,
    maximum_sample_gap_s=.5,maximum_age_s=.5,minimum_preterminal_span_s=39.,
    postterminal_window_s=1.3,maximum_postterminal_s=2.5,minimum_samples=300,
    maximum_arm_delta_rad=.001,maximum_finger_delta_m=.0001,maximum_object_delta_m=.002,
    maximum_object_rotation_rad=.01,continuous_stationarity_claimed=False,
    pose_message_has_header=False,pose_frame_assumption='world',execution_modified=False)


def feedback_errors(sample):
    try:
        feedback=sample['feedback'];at=sample['observed_monotonic_s'];received=sample['joint_received_monotonic_s']
        if any(type(v) not in (int,float) or not isfinite(v) for v in (
                at,received,sample['object_received_monotonic_s'],feedback['header_age_s'],feedback['receipt_age_s'])):
            raise ValueError('sensor receipt/age is nonfinite')
        if type(sample['object_sequence']) is not int or sample['object_sequence']<1:raise ValueError('pose receipt identity invalid')
        if (feedback['joint_names']!=ARM_JOINTS+JOINTS or len(feedback['positions'])!=9 or len(feedback['velocities'])!=9
                or any(type(v) not in (int,float) or not isfinite(v) for v in feedback['positions']+feedback['velocities'])
                or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
                or type(sample['ros_now_ns']) is not int or type(feedback['stamp_ns']) is not int or feedback['stamp_ns']<=0
                or not 0<=sample['ros_now_ns']-feedback['stamp_ns']<=500000000
                or not 0<=at-received<=.5
                or abs(feedback['header_age_s']-(sample['ros_now_ns']-feedback['stamp_ns'])*1e-9)>1e-9
                or abs(feedback['receipt_age_s']-(at-received))>1e-9):
            raise ValueError('original stationary joint clocks/values differ')
        if sample['object_pose']['frame_id']!='world' or not 0<=at-sample['object_received_monotonic_s']<=.5:
            raise ValueError('original simulator pose receipt/frame differs')
        _pose(sample['object_pose'])
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:return [str(error)]


def report_errors(report):
    try:
        if (report['audit']!=AUDIT or report['spec']!=SPEC or report['invalid_inputs']!=0
                or type(report['invalid_inputs']) is not int
                or any(type(report['spec'][k]) is not type(v) for k,v in SPEC.items())):
            raise ValueError('independent refusal scope or inputs differ')
        checkpoint=report['checkpoint'];terminal=report['task_terminal']
        if (checkpoint['profile']!=PROFILE or checkpoint['stage']!='admitted_before_first_work'
                or checkpoint['budget']['policy']!=POLICY or checkpoint['budget']['terminal']
                or terminal['final_state']!='FAILED' or terminal['computation_budget_fault_profile']!=PROFILE):
            raise ValueError('declared checkpoint/failed task missing')
        budget=terminal['computation_budget']
        if (readback_errors(budget,False) or not budget['exhausted'] or budget['consumed_s']<40.
                or budget['events'][-1]['kind']!='finish_failed'):
            raise ValueError('real unmodified 40 s allowance did not exhaust')
        prefix=checkpoint['budget']['events']
        if (not prefix or prefix!=budget['events'][:len(prefix)] or not checkpoint['budget']['started']
                or checkpoint['budget']['limit_s']!=40. or checkpoint['budget']['exhausted']):
            raise ValueError('checkpoint and terminal budget do not share one original timeline')
        if (any(e['kind'] in ('admission','controller_wait_begin','controller_wait_end') for e in budget['events'])
                or terminal.get('controller_client_history') or terminal.get('arm_timing_events') or terminal.get('gripper_command_history')):
            raise ValueError('work/controller dispatch occurred before refusal')
        start=report['checkpoint_received_monotonic_s'];end=report['terminal_received_monotonic_s'];done=report['observed_monotonic_s']
        if any(type(v) not in (int,float) or not isfinite(v) for v in (start,end,done)):raise ValueError('observer clock nonfinite')
        if (not 0<=start-prefix[-1]['monotonic_s']<=.5
                or not 0<=end-budget['events'][-1]['monotonic_s']<=.5):
            raise ValueError('same-host checkpoint/terminal delivery or original clocks differ')
        if (not 39.<=end-start<=50. or not 1.3<=done-end<=2.5):raise ValueError('independent refusal wall window incomplete')
        samples=report['samples']
        if len(samples)<SPEC['minimum_samples'] or not 0<=samples[0]['observed_monotonic_s']-start<=.5:
            raise ValueError('independent pre-command coverage missing')
        if not 0<=done-samples[-1]['observed_monotonic_s']<=.5:raise ValueError('final stopped feedback stale')
        baseline=samples[0];positions=baseline['feedback']['positions'];obj=_pose(baseline['object_pose'])
        if (any(abs(a-b)>.03 for a,b in zip(positions[:7],HOME)) or any(abs(v-.04)>.004 for v in positions[7:])
                or dist(tuple(obj.position.as_dict().values()),(.52,0.,.76))>.002):
            raise ValueError('measured baseline not the admitted home/open-hand/table target')
        previous=None;pre=[];post=[]
        for sample in samples:
            errors=feedback_errors(sample)
            if errors:raise ValueError('; '.join(errors))
            at=sample['observed_monotonic_s']
            if not start<=at<=done:raise ValueError('sample outside independent observation window')
            if previous is not None and (not 0<at-previous['observed_monotonic_s']<=.5
                    or sample['feedback']['stamp_ns']<=previous['feedback']['stamp_ns']
                    or sample['object_sequence']<=previous['object_sequence']):
                raise ValueError('sampling gap or reused sensor receipt/stamp')
            if any(abs(a-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(positions,sample['feedback']['positions']))):
                raise ValueError('robot moved during pre-command refusal')
            pose=_pose(sample['object_pose'])
            if dist(tuple(obj.position.as_dict().values()),tuple(pose.position.as_dict().values()))>.002:
                raise ValueError('target moved during pre-command refusal')
            a=obj.orientation.normalized().as_dict();b=pose.orientation.normalized().as_dict()
            if 2*acos(min(1.,abs(sum(a[k]*b[k] for k in a))))>.01:raise ValueError('target rotated during refusal')
            (pre if at<=end else post).append(sample);previous=sample
        if (not pre or not post or pre[-1]['observed_monotonic_s']-pre[0]['observed_monotonic_s']<39.
                or post[-1]['observed_monotonic_s']-end<1.):raise ValueError('pre/post refusal coverage incomplete')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['independent budget refusal: '+str(error)]


class RefusalObserver:
    def __init__(self):
        self.checkpoint=None;self.start=None;self.terminal=None;self.end=None
        self.joint=None;self.joint_received=None;self.pose=None;self.pose_received=None;self.pose_sequence=0
        self.samples=[];self.invalid_inputs=0
        self.pending=None
    def on_checkpoint(self,value,now):
        if self.checkpoint is None and value.get('profile')==PROFILE:
            self.checkpoint=deepcopy(value);self.start=now
    def on_result(self,value,now):
        if self.terminal is None and value.get('final_state') in ('SUCCESS','FAILED'):
            self.terminal=deepcopy(value);self.end=now
    def on_joint(self,message,now):
        self.joint=deepcopy(message);self.joint_received=now
        if (len(message.name)!=len(message.position) or len(message.name)!=len(message.velocity)
                or any(not isfinite(v) for v in list(message.position)+list(message.velocity))):self.invalid_inputs+=1
    def on_pose(self,message,now):
        value=dict(frame_id='world',position={k:float(getattr(message.position,k)) for k in ('x','y','z')},
            orientation={k:float(getattr(message.orientation,k)) for k in ('x','y','z','w')})
        try:_pose(value)
        except (ValueError,TypeError,KeyError):self.invalid_inputs+=1;return
        self.pose=value;self.pose_received=now;self.pose_sequence+=1
    def tick(self,now,ros_now_ns):
        if self.start is not None and self.joint is not None and self.pose is not None and (
                not self.samples or now-self.samples[-1]['observed_monotonic_s']>=.1):
            if self.pending is None:
                self.pending=(deepcopy(self.joint),self.joint_received,deepcopy(self.pose),self.pose_received,self.pose_sequence)
            joint,joint_received,pose,pose_received,sequence=self.pending
            try:
                feedback=measured_feedback(joint,ros_now_ns*1e-9,now-joint_received)
                sample=dict(observed_monotonic_s=now,ros_now_ns=ros_now_ns,joint_received_monotonic_s=joint_received,
                    feedback=feedback,object_pose=pose,object_received_monotonic_s=pose_received,object_sequence=sequence)
                if not feedback_errors(sample) and len(self.samples)<1024:
                    if not self.samples or (feedback['stamp_ns']>self.samples[-1]['feedback']['stamp_ns']
                            and sequence>self.samples[-1]['object_sequence']):
                        self.samples.append(sample);self.pending=None
            except (ValueError,KeyError,TypeError,AttributeError):pass
            if now-joint_received>.5 or now-pose_received>.5:self.pending=None
        return self.end is not None and now-self.end>=1.3
    def result(self,now):
        value=dict(audit=AUDIT,spec=deepcopy(SPEC),checkpoint=self.checkpoint,task_terminal=self.terminal,
            checkpoint_received_monotonic_s=self.start,terminal_received_monotonic_s=self.end,
            observed_monotonic_s=now,samples=deepcopy(self.samples),invalid_inputs=self.invalid_inputs)
        errors=report_errors(value);value.update(final_state='FAILED' if errors else 'SUCCESS',errors=errors)
        return value


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.clock import Clock,ClockType
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import Pose
    class ObserverNode(Node):
        def __init__(self):
            super().__init__('computation_budget_fault_observer')
            self.audit=RefusalObserver();self.done=False
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.publisher=self.create_publisher(String,'/computation_budget_fault_stop',qos)
            self.create_subscription(String,'/computation_budget_checkpoint',self.checkpoint,qos)
            self.create_subscription(String,'/pick_plan_result',self.terminal,qos)
            self.create_subscription(JointState,'/joint_states',lambda m:self.audit.on_joint(m,time.monotonic()),qos_profile_sensor_data)
            self.create_subscription(Pose,'/gazebo/target_pose',lambda m:self.audit.on_pose(m,time.monotonic()),qos_profile_sensor_data)
            self.timer=self.create_timer(.02,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        def checkpoint(self,message):
            try:self.audit.on_checkpoint(json.loads(message.data),time.monotonic())
            except (ValueError,TypeError):self.audit.invalid_inputs+=1
        def terminal(self,message):
            try:self.audit.on_result(json.loads(message.data),time.monotonic())
            except (ValueError,TypeError):self.audit.invalid_inputs+=1
        def tick(self):
            if self.done:return
            now=time.monotonic()
            if self.audit.tick(now,self.get_clock().now().nanoseconds):
                value=self.audit.result(now);message=String();message.data=json.dumps(value,allow_nan=False)
                self.publisher.publish(message);self.get_logger().info('Budget refusal feedback: '+message.data)
                self.done=True;self.timer.cancel()
    rclpy.init(args=args);node=ObserverNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
