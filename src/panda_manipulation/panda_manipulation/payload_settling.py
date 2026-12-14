"""Bounded, action-free held-payload settling admission before calibration."""
from copy import deepcopy
from math import dist,isfinite,radians
import time

from .attachment_calibration import rotation_distance
from .execution_scene_readback import _pose

POLICY='shared_payload_settling_v1'
SPEC=dict(policy=POLICY,minimum_hold_s=1.,maximum_wait_s=2.,stable_span_s=.3,
    minimum_distinct_samples=4,translation_reference_tolerance_m=.0005,
    rotation_reference_tolerance_rad=radians(.25),maximum_receipt_age_s=.15,
    maximum_sample_gap_s=.15,
    maximum_observations=128,arm_position_tolerance_rad=.001,finger_position_tolerance_m=.0001)
JOINTS=[f'panda_joint{i}' for i in range(1,8)]+['panda_finger_joint1','panda_finger_joint2']


def contract(policy):
    if policy == POLICY:
        return deepcopy(SPEC)
    from .payload_settling_reset import POLICY as RESET_POLICY, CONTRACT
    if policy == RESET_POLICY:
        return deepcopy(CONTRACT)
    raise ValueError('unknown payload settling policy')


def number(value):
    if type(value) not in (int,float) or not isfinite(value):raise ValueError('settling nonfinite numeric evidence')
    return value


def xyz(pose):return tuple(pose['position'][key] for key in ('x','y','z'))


def held_feedback(feedback):
    if (feedback['joint_names']!=JOINTS or len(feedback['positions'])!=9 or len(feedback['velocities'])!=9
            or any(abs(number(v))>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
            or any(not 0<=number(feedback[key])<=.15 for key in ('header_age_s','receipt_age_s'))
            or any(abs(number(value)-.024)>.004 for value in feedback['positions'][7:])):
        raise ValueError('settling requires fresh stationary held feedback')
    for value in feedback['positions']:number(value)


class SettlingWindow:
    def __init__(self,began):
        self.began=number(began);self.observations=[];self.accepted=False

    def add(self,sample,feedback,observed_at):
        at=number(observed_at);elapsed=at-self.began
        if self.accepted or not 0<=elapsed<=SPEC['maximum_wait_s']:
            raise ValueError('settling observation outside active deadline')
        if len(self.observations)>=SPEC['maximum_observations']:raise ValueError('settling observation capacity exceeded')
        if (type(sample['sequence']) is not int or sample['sequence']<=0 or sample['pose']['frame_id']!='world'
                or not 0<=at-number(sample['received_monotonic_s'])<=SPEC['maximum_receipt_age_s']):
            raise ValueError('settling sample identity/freshness differs')
        _pose(sample['pose'])
        held_feedback(feedback)
        if self.observations:
            previous=self.observations[-1];first=self.observations[0]
            if (at<previous['observed_monotonic_s'] or sample['sequence']<previous['sample']['sequence']
                    or sample['received_monotonic_s']<previous['sample']['received_monotonic_s']
                    or sample['sequence']==previous['sample']['sequence'] and sample!=previous['sample']):
                raise ValueError('settling sample/time is reordered or relabelled')
            if any(abs(a-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(first['feedback']['positions'],feedback['positions']))):
                raise ValueError('settling robot moved while holding')
        self.observations.append(deepcopy(dict(sample=sample,feedback=feedback,observed_monotonic_s=at)))
        if elapsed<SPEC['minimum_hold_s']:return False
        cutoff=sample['received_monotonic_s']-SPEC['stable_span_s']
        anchors=[i for i,row in enumerate(self.observations) if row['sample']['received_monotonic_s']<=cutoff]
        if not anchors:return False
        recent=self.observations[anchors[-1]:]
        if len({row['sample']['sequence'] for row in recent})<SPEC['minimum_distinct_samples']:return False
        if any(b['sample']['received_monotonic_s']-a['sample']['received_monotonic_s']>SPEC['maximum_sample_gap_s']
               for a,b in zip(recent,recent[1:])):return False
        reference=recent[0]['sample']['pose']
        self.accepted=all(dist(xyz(reference),xyz(row['sample']['pose']))<=SPEC['translation_reference_tolerance_m']
            and rotation_distance(reference,row['sample']['pose'])<=SPEC['rotation_reference_tolerance_rad'] for row in recent)
        return self.accepted

    def event(self):
        if not self.accepted:raise ValueError('settling has not been admitted')
        return self.snapshot()

    def snapshot(self):
        return dict(policy=POLICY,contract=deepcopy(SPEC),started_monotonic_s=self.began,
            completed_monotonic_s=self.observations[-1]['observed_monotonic_s'] if self.observations else self.began,
            observations=deepcopy(self.observations),accepted=self.accepted,action_commanded=False,computation_budget_excluded=False)


def event_errors(event):
    from .payload_settling_reset import POLICY as RESET_POLICY, event_errors as reset_errors
    if isinstance(event,dict) and event.get('policy') == RESET_POLICY:
        return reset_errors(event)
    try:
        if (event['policy']!=POLICY or event['contract']!=SPEC or event['accepted'] is not True
                or any(type(event['contract'].get(key)) is not type(value) for key,value in SPEC.items())
                or event['action_commanded'] is not False or event['computation_budget_excluded'] is not False):
            raise ValueError('settling policy/contract differs')
        window=SettlingWindow(event['started_monotonic_s'])
        for row in event['observations']:window.add(row['sample'],row['feedback'],row['observed_monotonic_s'])
        if not window.accepted or window.event()!=event:raise ValueError('settling decision does not replay')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['payload settling: '+str(error)]


def measurement_bridge(event,sample,feedback,at):
    errors=event_errors(event)
    if errors:raise ValueError('; '.join(errors))
    last=event['observations'][-1];previous=last['sample']
    held_feedback(feedback)
    _pose(sample['pose'])
    if (number(at)<event['completed_monotonic_s'] or sample['pose']['frame_id']!='world'
            or type(sample['sequence']) is not int or sample['sequence']<previous['sequence']
            or number(sample['received_monotonic_s'])<previous['received_monotonic_s']
            or not 0<=at-sample['received_monotonic_s']<=SPEC['maximum_receipt_age_s']
            or dist(xyz(previous['pose']),xyz(sample['pose']))>SPEC['translation_reference_tolerance_m']
            or rotation_distance(previous['pose'],sample['pose'])>SPEC['rotation_reference_tolerance_rad']
            or feedback['joint_names']!=JOINTS or len(feedback['positions'])!=9
            or any(abs(number(a)-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(
                feedback['positions'],last['feedback']['positions'])))):
        raise ValueError('settling-to-calibration measurement changed or became stale')


def readback_errors(result,native=False,*,allow_native_refresh=False):
    try:
        expected=contract(result['payload_settling_policy'])
        if (result['payload_settling_contract']!=expected
                or any(type(result['payload_settling_contract'].get(key)) is not type(value) for key,value in expected.items())):
            raise ValueError('settling configuration missing')
        events=result['payload_settling_events']
        calibrations=([result['native_payload_calibration']] if native else
            [item['calibration'] for item in result['payload_contact_events'] if 'calibration' in item])
        if native and result.get('native_calibration_refresh_policy','none')!='none':
            if not allow_native_refresh:raise ValueError('refresh settling requires separate reader admission')
            from .native_calibration_refresh import project
            _,prior=project(result)
            calibrations=prior+calibrations
        if not 1<=len(events)<=3 or len(events)!=len(calibrations):
            raise ValueError('settling/calibration transaction coverage differs')
        from .shared_numeric_limits import balance_at
        for event,calibration in zip(events,calibrations):
            if event['policy']!=result['payload_settling_policy']:
                raise ValueError('settling event policy differs from the selected runtime')
            errors=event_errors(event)
            if errors:raise ValueError('; '.join(errors))
            observation=calibration if native else calibration['observation']
            at=observation['sampled_monotonic_s'] if native else observation['observed_monotonic_s']
            measurement_bridge(event,observation['sample'],observation['feedback'],at)
            before=balance_at(result['computation_budget'],event['started_monotonic_s'])
            after=balance_at(result['computation_budget'],event['completed_monotonic_s'])
            if abs(before-after-(event['completed_monotonic_s']-event['started_monotonic_s']))>1e-8:
                raise ValueError('settling wait was excluded from the computation budget')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['payload settling: '+str(error)]


def observe(node,complete,failed):
    from rclpy.clock import Clock,ClockType
    from .computation_budget import BudgetExceeded
    try:node.computation_budget.admit('payload_settling')
    except BudgetExceeded as error:failed(str(error));return
    from .payload_settling_reset import POLICY as RESET_POLICY, ResetSettlingWindow
    reset=getattr(node,'payload_settling_policy',POLICY)==RESET_POLICY
    began=time.monotonic();window=ResetSettlingWindow(began) if reset else SettlingWindow(began)
    timer=[None];done=[False];last_error=['no fresh sample']
    index=len(node.payload_settling_events);node.payload_settling_events.append(window.snapshot())
    if reset:
        import json
        from std_msgs.msg import String
        marker=String()
        marker.data=json.dumps(dict(step='payload_settling',mode='observing',settling_policy=RESET_POLICY,
            transaction=index+1,started_monotonic_s=began,stamp_ns=node.get_clock().now().nanoseconds))
        node.demo_state_publisher.publish(marker)
    def stop():
        done[0]=True
        if timer[0] is not None:
            timer[0].cancel();node.destroy_timer(timer[0]);timer[0]=None
    def tick():
        if done[0]:return
        if not node.active:stop();return
        at=time.monotonic()
        if at-began>SPEC['maximum_wait_s']:
            if reset:
                window.failed=True;window.failure_reason='payload did not settle within 2 s'
                node.payload_settling_events[index]=window.snapshot()
            stop();failed('payload did not settle within 2 s: '+last_error[0]);return
        try:
            node.computation_budget.check()
            from .shared_hand_execution import measured_feedback,settling_motion_feedback
            message=node.latest_joint_state;now_ns=node.get_clock().now().nanoseconds
            stamp_ns=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            if stamp_ns>now_ns:
                if stamp_ns-now_ns>150000000 or at-node.latest_joint_state_received_monotonic_s>.15:
                    raise ValueError('settling joint clock alignment exceeds freshness bound')
                last_error[0]='waiting for original joint timestamp';return
            now_s=now_ns//1000000000+(now_ns%1000000000)*1e-9
            reader=settling_motion_feedback if reset else measured_feedback
            feedback=reader(message,now_s,
                at-node.latest_joint_state_received_monotonic_s)
            accepted=window.add(node.payload_recovery_measurements.samples[-1],feedback,at)
            node.payload_settling_events[index]=window.snapshot()
        except BudgetExceeded as error:
            if reset:
                window.failed=True;window.failure_reason=str(error)
                node.payload_settling_events[index]=window.snapshot()
            stop();failed(str(error));return
        except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
            last_error[0]=str(error)
            if reset:
                window.failed=True;window.failure_reason=str(error)
                node.payload_settling_events[index]=window.snapshot()
            if reset or window.observations:stop();failed(str(error))
            return
        if accepted:
            event=window.event();stop();complete(event)
    timer[0]=node.create_timer(.02,tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    tick()
