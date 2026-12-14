"""Read-only actual-arm-motion cancellation and post-terminal stationarity evidence."""
from copy import deepcopy
import json
from math import isfinite
from time import monotonic
from .home_feedback import JOINT_NAMES
from .hand_stop_feedback import HandStopFeedback,finite
from .arm_action_deadlines import POLICY as DEADLINE_POLICY,readback_errors as deadline_errors
from .computation_budget import POLICY as BUDGET_POLICY,result_readback_errors
from .shared_arm_timing import python_command_errors
from .shared_hand_execution import readback_errors as hand_errors
from .arm_stop_clock import ClockAlignedStop,check_alignment,subscribe_clock

PROBE_SPEC=dict(trigger='measured_arm_motion_v1',minimum_motion_rad=.01,wall_wait_s=2.,sample_period_s=.02)
STOP_SPEC=dict(audit='independent_arm_cancel_stationarity',execution_modified=False,
    window_s=1.,maximum_window_s=2.,maximum_receipt_age_s=.5,
    arm_speed_limit_rad_s=.02,finger_speed_limit_m_s=.002,
    arm_displacement_limit_rad=.001,finger_displacement_limit_m=.0001)
REASON='development arm motion cancellation probe'


def measured_arm_motion(message,now_s,receipt_age_s,start):
    names=list(message.name);positions=list(message.position);velocities=list(message.velocity)
    stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
    if (not finite(start) or len(names)!=len(positions) or len(names)!=len(velocities) or len(set(names))!=len(names)
            or not set(JOINT_NAMES).issubset(names) or type(now_s) not in (int,float) or not isfinite(now_s)
            or stamp<=0 or not 0<=message.header.stamp.nanosec<1000000000
            or not 0<=now_s-stamp*1e-9<=.5 or type(receipt_age_s) not in (int,float)
            or not isfinite(receipt_age_s) or not 0<=receipt_age_s<=.5):
        raise ValueError('arm motion trigger requires fresh complete feedback')
    values=dict(zip(names,zip(positions,velocities)));p=[values[n][0] for n in JOINT_NAMES];v=[values[n][1] for n in JOINT_NAMES]
    if not finite(p) or not finite(v):raise ValueError('arm motion trigger feedback is nonfinite')
    delta=[abs(p[i]-start[i]) for i in range(7)]
    if max(delta)<.01:raise ValueError('arm has not reached measured motion trigger')
    return dict(positions=p,velocities=v,start_positions=start[:],displacement_rad=delta,stamp_ns=stamp,
        header_age_s=now_s-stamp*1e-9,receipt_age_s=receipt_age_s)


def probe_errors(pipeline):
    try:
        errors=deadline_errors(pipeline)
        errors+=result_readback_errors(pipeline)
        if (pipeline['arm_action_deadline_policy']!=DEADLINE_POLICY
                or pipeline['computation_budget_policy']!=BUDGET_POLICY
                or pipeline['arm_motion_cancel_probe'] is not True or pipeline['arm_motion_cancel_probe_contract']!=PROBE_SPEC
                or pipeline['final_state']!='FAILED' or pipeline['failure_reason']!='ompl_to_pre_grasp: '+REASON
                or pipeline['execute_trajectories'] is not True or pipeline['visualize_only_execution'] is not False):
            raise ValueError('expected failed physical arm probe differs')
        events=pipeline['arm_action_deadline_events'];timings=pipeline['arm_timing_events']
        if (len(events)!=1 or len(timings)!=1 or len(pipeline['gripper_command_history'])!=1 or len(pipeline['gripper_execution_results'])!=1
                or pipeline['payload_recovery_attempts']):raise ValueError('motion continued or retried after arm probe')
        from .hand_effort_runtime import POLICY as effort_policy
        if pipeline.get('gripper_execution_policy')==effort_policy:
            from .hand_effort_readback import python_readback_errors
            errors+=python_readback_errors(pipeline,initial_open_stop=True)
        else:
            errors+=hand_errors(pipeline,scope='initial_open')
        event=events[0];timing=timings[0];trigger=event['motion_probe'];start=event['probe_start']
        ledger=pipeline['computation_budget']['events']
        begins=[e for e in ledger if e['kind']=='controller_wait_begin'];ends=[e for e in ledger if e['kind']=='controller_wait_end']
        if (len(begins)!=2 or len(ends)!=2 or begins[0]['label']!=pipeline['gripper_action_name']
                or ends[0]['label']!=pipeline['gripper_action_name'] or begins[1]['label']!=event['action'] or ends[1]['label']!=event['action']):
            raise ValueError('initial hand then owned arm controller waits required')
        hand=pipeline['gripper_execution_results'][0]
        stamps=[ends[0]['monotonic_s'],hand['completed_monotonic_s'],event['sent_monotonic_s'],begins[1]['monotonic_s'],event['accepted_monotonic_s'],
            event['cancel_requested_monotonic_s'],ends[1]['monotonic_s'],event['completed_monotonic_s'],ledger[-1]['monotonic_s']]
        if any(type(v) not in (int,float) or not isfinite(v) for v in stamps) or stamps!=sorted(stamps):
            raise ValueError('owned send/cancel/terminal does not bind original controller budget wait')
        if ledger[-1]['kind']!='finish_failed' or any(e['request_completed'] is not True for e in ends):
            raise ValueError('original task failure/canceled transport completion missing')
        errors+=python_command_errors(timing)
        if (event['stage']!='ompl_to_pre_grasp' or event['outcome']!='FAILED' or event['original_reason']!=REASON
                or event['stop_unconfirmed'] is not False or event['cancellation']['verified'] is not True
                or timing['phase']!='READY_WORLD' or timing['step']!=event['stage'] or timing['executed'] is not False):
            raise ValueError('canceled arm command, original failure or unexecuted timing differs')
        if (start['joint_names']!=JOINT_NAMES or not finite(start['positions']) or not finite(start['velocities'])
                or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(start['velocities']))
                or any(type(start[k]) not in (int,float) or not 0<=start[k]<=.5 for k in ('header_age_s','receipt_age_s'))):
            raise ValueError('arm probe command start was not fresh and stationary')
        if (not finite(trigger['positions']) or not finite(trigger['velocities']) or trigger['start_positions']!=start['positions']
                or type(trigger['elapsed_s']) not in (int,float) or not 0<=trigger['elapsed_s']<2.
                or any(type(trigger[k]) not in (int,float) or not 0<=trigger[k]<=.5 for k in ('header_age_s','receipt_age_s'))
                or type(trigger['stamp_ns']) is not int or trigger['stamp_ns']<=start['stamp_ns']):
            raise ValueError('fresh advancing arm motion trigger missing')
        delta=[abs(trigger['positions'][i]-start['positions'][i]) for i in range(7)]
        if trigger['displacement_rad']!=delta or max(delta)<.01:raise ValueError('physical arm did not reach trigger')
        if any(s['success'] is True and (s['step'].startswith(('ompl_','cartesian_')) or s['step']=='return_home')
               for s in pipeline['steps']):raise ValueError('task motion continued after cancellation')
        return errors
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['arm motion probe: '+str(error)]


def stop_errors(report):
    try:
        errors=list(report['probe_errors'])
        if any(report[k]!=value or type(report[k]) is not type(value) for k,value in STOP_SPEC.items()) or report['joint_names']!=JOINT_NAMES:
            raise ValueError('arm stop scope/thresholds differ')
        elapsed=report['elapsed_s'];age=report['latest_receipt_age_s'];samples=report['samples']
        if 'clock_alignment' in report:
            if 'clock_entry' in report:raise ValueError('mixed arm-stop clock evidence')
            check_alignment(report)
        clock=report.get('clock_entry')
        if clock is not None:
            entry,first=clock['discarded'],clock['first_valid_elapsed_s']
            if (type(first) not in (int,float) or not 0<=first<=elapsed-1. or first!=samples[0]['elapsed_s']
                    or len(entry)>32):
                raise ValueError('fresh feedback did not support a full observation second within deadline')
            for older,record in zip([None]+entry,entry):
                at,stamp,now_ns=record['elapsed_s'],record['stamp_ns'],record['ros_now_ns']
                if (not 0<=at<first or type(stamp) is not int or type(now_ns) is not int or
                        not 0<now_ns<stamp or stamp-now_ns>500_000_000 or
                        not finite(record['positions']) or not finite(record['velocities']) or
                        (older is not None and not older['elapsed_s']<at)):
                    raise ValueError('invalid or unbounded clock-entry refusal')
            if entry and samples[0]['stamp_ns']<=entry[-1]['stamp_ns']:
                raise ValueError('fresh entry did not use an advancing header')
        if (type(elapsed) not in (int,float) or not isfinite(elapsed) or not 1.<=elapsed<=2.
                or type(age) not in (int,float) or not isfinite(age) or not 0<=age<=.5 or len(samples)<3):
            raise ValueError('post-terminal observation window incomplete or stale')
        for sample in samples:
            if (not finite(sample['positions']) or not finite(sample['velocities'])
                    or type(sample['stamp_ns']) is not int or sample['stamp_ns']<=0
                    or type(sample['elapsed_s']) not in (int,float) or not 0<=sample['elapsed_s']<=elapsed
                    or type(sample['header_age_s']) not in (int,float) or not 0<=sample['header_age_s']<=.5):
                raise ValueError('invalid/stale post-terminal feedback')
            if clock is not None and (type(sample['ros_now_ns']) is not int or sample['ros_now_ns']<=0 or
                    not 0<=sample['ros_now_ns']-sample['stamp_ns']<=500_000_000 or
                    sample['header_age_s']!=(sample['ros_now_ns']-sample['stamp_ns'])/1e9):
                raise ValueError('invalid nanosecond stop feedback evidence')
        if any(not 0<b['elapsed_s']-a['elapsed_s']<=.5 or b['stamp_ns']<=a['stamp_ns'] for a,b in zip(samples,samples[1:])):
            raise ValueError('joint samples not advancing/ordered or gap too large')
        tail=samples[-3:]
        if tail[-1]['elapsed_s']-tail[0]['elapsed_s']<.2:raise ValueError('stationary tail span incomplete')
        for i in range(9):
            if max(abs(s['velocities'][i]) for s in tail)>(.02 if i<7 else .002):raise ValueError('post-cancel speed exceeds limit')
            values=[s['positions'][i] for s in tail]
            if max(values)-min(values)>(.001 if i<7 else .0001):raise ValueError('post-cancel displacement exceeds limit')
        start=report['command_start_positions']
        if not finite(start) or max(abs(tail[-1]['positions'][i]-start[i]) for i in range(7))<.01:
            raise ValueError('arm did not demonstrate actual pre-cancel motion')
        return errors
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['independent arm stop: '+str(error)]


class ArmStopFeedback(HandStopFeedback):
    def __init__(self,*,require_clock_entry=False):
        super().__init__()
        self.require_clock_entry=require_clock_entry
        self.clock_entry=[];self.first_valid=None

    def on_joint_clock(self,message,now,ros_ns):
        if self.started_at is None or now<self.started_at or now-self.started_at>2.:
            return
        stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        names=list(message.name)
        complete=(len(names)==len(set(names))==len(message.position)==len(message.velocity) and
                  set(JOINT_NAMES).issubset(names) and all(map(isfinite,list(message.position)+list(message.velocity))))
        if (not self.samples and complete and type(ros_ns) is int and 0<ros_ns<stamp<=ros_ns+500_000_000
                and 0<=message.header.stamp.nanosec<10**9 and len(self.clock_entry)<32):
            indices=[names.index(n) for n in JOINT_NAMES]
            self.clock_entry.append(dict(elapsed_s=now-self.started_at,stamp_ns=stamp,ros_now_ns=ros_ns,
                positions=[float(message.position[i]) for i in indices],velocities=[float(message.velocity[i]) for i in indices]))
            return
        if not self.samples and self.clock_entry and stamp<=self.clock_entry[-1]['stamp_ns']:
            return
        super().on_joint(message,now,ros_ns/1e9)
        if self.samples and self.latest_at==now:
            age=(ros_ns-stamp)/1e9 if 0<=message.header.stamp.nanosec<10**9 else None
            self.samples[-1].update(header_age_s=age,ros_now_ns=ros_ns)
            if len(self.samples)==1 and complete and age is not None and 0<=age<=.5:
                self.first_valid=self.samples[0]['elapsed_s']

    def ready(self,now):
        if not self.require_clock_entry:return super().ready(now)
        if self.started_at is None:return False
        elapsed=now-self.started_at
        return elapsed>=2. or (self.first_valid is not None and elapsed-self.first_valid>=1.)

    def result(self,now):
        pipeline=self.pipeline or {};events=pipeline.get('arm_action_deadline_events') or []
        event=events[0] if len(events)==1 else {}
        report=dict(STOP_SPEC,joint_names=JOINT_NAMES[:],probe_errors=probe_errors(pipeline),
            pipeline_state=pipeline.get('final_state'),failure_reason=pipeline.get('failure_reason'),
            cancellation_goal_uuid=event.get('goal_uuid'),command_start_positions=event.get('probe_start',{}).get('positions'),
            elapsed_s=None if self.started_at is None else now-self.started_at,
            latest_receipt_age_s=None if self.latest_at is None else now-self.latest_at,samples=deepcopy(self.samples))
        if self.require_clock_entry:
            report['clock_entry']=dict(discarded=deepcopy(self.clock_entry),first_valid_elapsed_s=self.first_valid)
        report['errors']=stop_errors(report);report['final_state']='FAILED' if report['errors'] else 'SUCCESS'
        return report


class AlignedArmStopFeedback(ClockAlignedStop):
    def __init__(self):
        super().__init__()
        self.pipeline=None

    def on_result(self,pipeline,now):
        if self.started_at is None and isinstance(pipeline,dict) and pipeline.get('final_state') in ('SUCCESS','FAILED'):
            self.pipeline=deepcopy(pipeline)
            self.start(now)

    def result(self,now):
        pipeline=self.pipeline or {};events=pipeline.get('arm_action_deadline_events') or []
        event=events[0] if len(events)==1 else {}
        report=dict(STOP_SPEC,joint_names=JOINT_NAMES[:],probe_errors=probe_errors(pipeline),
            pipeline_state=pipeline.get('final_state'),failure_reason=pipeline.get('failure_reason'),
            cancellation_goal_uuid=event.get('goal_uuid'),command_start_positions=event.get('probe_start',{}).get('positions'),
            **self.fields(now))
        report['errors']=stop_errors(report);report['final_state']='FAILED' if report['errors'] else 'SUCCESS'
        return report


def main(args=None):
    from .ros_helpers import require_ros2
    rclpy=require_ros2()
    from rclpy.node import Node
    from rclpy.clock import Clock,ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy,QoSProfile,qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    class Observer(Node):
        def __init__(self):
            super().__init__('arm_stop_feedback_observer');self.audit=AlignedArmStopFeedback();self.finished=False
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.publisher=self.create_publisher(String,'/arm_stop_feedback',qos)
            self.create_subscription(String,'/pick_plan_result',self.on_result,qos)
            self.create_subscription(JointState,'/joint_states',self.on_joint,qos_profile_sensor_data)
            subscribe_clock(self,self.on_clock)
            self.create_timer(.1,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        def on_result(self,message):
            try:self.audit.on_result(json.loads(message.data),monotonic())
            except (ValueError,TypeError):self.get_logger().warning('Malformed terminal ignored; no stop certified')
        def on_joint(self,message):
            if not self.finished:self.audit.on_joint(message,monotonic())
        def on_clock(self,message):
            if not self.finished:self.audit.on_clock(message.clock,monotonic())
        def tick(self):
            if not self.finished and self.audit.ready(monotonic()):
                self.finished=True;message=String(data=json.dumps(self.audit.result(monotonic()),allow_nan=False,sort_keys=True))
                self.publisher.publish(message);self.get_logger().info('Arm stop feedback: '+message.data)
    rclpy.init(args=args);node=Observer()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()
