"""Measured admission and evidence for the opt-in velocity-limited descent."""
from copy import deepcopy
from math import dist, isfinite
from types import SimpleNamespace
import time

from .carry_time_law import ARM, time_ns
from .shared_hand_execution import JOINTS

SERVICE = '/evaluate_velocity_limited_descent'
CONTINUOUS_SERVICE = '/evaluate_continuous_loaded_descent'
RESPONSE = 'velocity-limited descent prediction validated; not executed'
POLICY = 'measured_velocity_limited_descent_v1'
PREFIX = 'cartesian_place_descent_stage_'
SUFFIX = {'cartesian_retreat', 'ompl_retreat_fallback', 'return_home'}
MAX_AGE = .15
MIN_SUFFIX_CLEARANCE = .005
HOME_REFUSAL = 'velocity_limited_home_clearance_refusal_v1'
RETREAT_REFUSAL = 'continuous_descent_retreat_clearance_refusal_v1'


def active(node):
    return (getattr(node,'enable_velocity_limited_descent',False)
            or getattr(node,'enable_continuous_loaded_descent',False))


def service_name(node):
    return CONTINUOUS_SERVICE if getattr(node,'enable_continuous_loaded_descent',False) else SERVICE


class HomeClearanceRefusal(ValueError):
    """Valid, uncommanded return-home candidate below the experiment floor."""


class RetreatClearanceRefusal(ValueError):
    """Valid, uncommanded Cartesian retreat below the same clearance floor."""


class ExpiredHandoffFeedback(ValueError):
    def __init__(self,feedback):
        super().__init__('velocity-limited descent requires fresh stationary nine-joint feedback')
        self.feedback=feedback


def check_feedback(feedback):
    if (feedback['names'] != ARM + JOINTS or len(feedback['positions']) != 9 or len(feedback['velocities']) != 9
            or any(not isfinite(v) for v in feedback['positions'] + feedback['velocities'])
            or any(abs(v) > limit for v, limit in zip(feedback['velocities'], [.02] * 7 + [.002] * 2))
            or feedback['stamp_ns'] <= 0 or not 0. <= feedback['header_age_s'] <= MAX_AGE
            or not 0. <= feedback['receipt_age_s'] <= MAX_AGE or feedback['positions_rewritten'] is not False
            or feedback['timestamps_rewritten'] is not False):
        raise ValueError('velocity-limited descent requires fresh stationary nine-joint feedback')


def measured_state(node, *, report_expired=False):
    from moveit_msgs.msg import RobotState
    from .start_scene_admission import joint_record
    message = node.latest_joint_state
    steady = time.monotonic()
    now_ns = node.get_clock().now().nanoseconds
    feedback = joint_record(message, now_ns / 1e9,
                            steady - node.latest_joint_state_received_monotonic_s,
                            check_home=False, steady_now_s=steady, now_ns=now_ns)
    # joint_record already rejected motion, future/malformed input and age beyond 0.5 s.
    if (report_expired or getattr(node,'fresh_handoff_entry',False)) and max(
            feedback['header_age_s'],feedback['receipt_age_s'])>MAX_AGE:
        raise ExpiredHandoffFeedback(feedback)
    check_feedback(feedback)
    state = RobotState(is_diff=True)
    state.joint_state.header = deepcopy(message.header)
    state.joint_state.name = feedback['names']
    state.joint_state.position = feedback['positions']
    return state, feedback


def verify_start(feedback, positions):
    check_feedback(feedback)
    if len(positions) != 7 or any(not isfinite(v) for v in positions):
        raise ValueError('velocity-limited descent requires a finite seven-joint path start')
    if max(abs(a - b) for a, b in zip(feedback['positions'], positions)) > .005:
        raise ValueError('velocity-limited descent path start drift exceeds 0.005 rad')


def await_dispatch_feedback(node, event, trajectory, ready, failed, *, now=time.monotonic):
    """Wait for a fresh sample; the approved trajectory and its start never change."""
    from rclpy.clock import Clock, ClockType
    from .computation_budget import BudgetExceeded
    began=now()
    timer=None
    finished=False
    path=trajectory.joint_trajectory
    if list(path.joint_names)!=ARM or len(path.points)<2:
        failed('retimed continuous descent has no canonical path')
        return

    def stop():
        nonlocal finished
        finished=True
        if timer is not None:
            timer.cancel()
            node.destroy_timer(timer)

    def attempt():
        nonlocal timer
        if finished:return
        if not node.active:
            stop()
            return
        try:
            node.computation_budget.check()
            session=node.payload_contact_session
            if (session is None or session.busy or session.phase!='ATTACHED_DESCENT'
                    or session.expected!=event['source_expected']):
                raise ValueError('continuous descent contact phase changed before dispatch')
        except (ValueError, KeyError, TypeError, AttributeError, BudgetExceeded) as error:
            stop()
            failed(str(error))
            return
        try:
            _,feedback=measured_state(node)
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            if now()-began>=MAX_AGE:
                stop()
                failed(str(error))
            elif timer is None:
                timer=node.create_timer(.005,attempt,clock=Clock(clock_type=ClockType.STEADY_TIME))
            return
        try:
            elapsed=now()-began
            if not 0.<=elapsed<=MAX_AGE:
                raise ValueError('continuous descent dispatch feedback exceeded 150 ms')
            verify_start(feedback,list(path.points[0].positions))
            event.update(velocity_limited_dispatch_feedback=feedback,continuous_dispatch_wait_s=elapsed,
                         retimed_duration_ns=time_ns(path.points[-1]))
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            stop()
            failed(str(error))
            return
        stop()
        ready(trajectory)

    attempt()


def plan(node, cartesian, step, completed, failed, *, following=()):
    from moveit_msgs.msg import CollisionObject
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
    from rclpy.clock import Clock, ClockType
    from rosidl_runtime_py.set_message import set_message_fields
    from .payload_contact_session import ros_scene_fields
    from .payload_prediction import prediction_request, call_prediction
    from .shared_arm_timing import trajectory_digest
    from .shared_payload_contact import phase_errors

    row = dict(step=step, success=False, policy=POLICY)
    node.velocity_limited_descent_calls.append(row)
    began = time.monotonic()
    timer = None

    def cancel():
        if timer is not None:
            timer.cancel()
            node.destroy_timer(timer)

    def reject(reason):
        row.update(success=False, reason=str(reason))
        failed(str(reason))

    def attempt():
        nonlocal timer
        if not node.active:
            cancel()
            return
        try:
            state, feedback = measured_state(node)
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            if time.monotonic() - began >= MAX_AGE:
                cancel()
                reject(str(error))
            elif timer is None:
                timer = node.create_timer(.005, attempt, clock=Clock(clock_type=ClockType.STEADY_TIME))
            return
        cancel()
        if time.monotonic() - began > MAX_AGE:
            reject('descent joint admission exceeded 150 ms')
            return
        try:
            session = node.payload_contact_session
            if (session is None or session.busy or session.phase != 'ATTACHED_DESCENT'
                    or phase_errors(session.expected, session.phase)):
                raise ValueError('verified ATTACHED_DESCENT payload scene unavailable')
            fields = ros_scene_fields(session.expected)
            attached, = fields['robot_state']['attached_collision_objects']
            payload = CollisionObject()
            set_message_fields(payload, attached['object'])
            request = prediction_request(node, state, payload, session.phase,
                                         EvaluatePayloadPrediction.Request.CARTESIAN, cartesian=cartesian)
            if following:
                if len(following)>2 or len(request.waypoints)!=1 or any(
                        pose['frame_id']!=request.header.frame_id for pose in following):
                    raise ValueError('continuous measured descent horizon frame differs')
                request.waypoints.extend(node.to_pose(pose) for pose in following)
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            reject(str(error))
            return
        row['measured_feedback'] = feedback

        def accepted(response):
            try:
                path = response.trajectory.joint_trajectory
                if response.fraction != 1. or list(path.joint_names) != ARM or len(path.points) < 2:
                    raise ValueError('velocity-limited descent trajectory incomplete')
                if dist(list(path.points[0].positions), feedback['positions'][:7]) > 1e-8:
                    raise ValueError('velocity-limited descent did not start from admitted feedback')
                row.update(success=True, trajectory_sha256=trajectory_digest(response.trajectory))
            except (ValueError, TypeError, AttributeError) as error:
                reject(str(error))
                return
            completed(SimpleNamespace(fraction=response.fraction, error_code=response.error_code,
                                      solution=response.trajectory, start_state=state))

        call_prediction(node, request, row, accepted, reject, velocity_limited=True)

    attempt()


def suffix_clearance_error(step, clearance):
    if step in SUFFIX and (type(clearance) not in (int, float) or not isfinite(clearance)
                           or clearance < MIN_SUFFIX_CLEARANCE):
        return 'velocity-limited descent retreat/home requires at least 5 mm sampled clearance'
    return None


def retiming_evidence(node, event, trajectory):
    step = event['step']
    if step.startswith(PREFIX):
        feedback = measured_state(node)[1]
        path = trajectory.joint_trajectory
        if list(path.joint_names) != ARM or len(path.points) < 2:
            raise ValueError('retimed velocity-limited descent has no canonical path')
        verify_start(feedback, list(path.points[0].positions))
        event['velocity_limited_dispatch_feedback'] = feedback
    error = suffix_clearance_error(step, event.get('clearance', {}).get('minimum_world_clearance_m'))
    if error:
        clearance = event.get('clearance', {}).get('minimum_world_clearance_m')
        typed = None
        if step == 'return_home':
            typed = ('home_clearance_refusal',HOME_REFUSAL,HomeClearanceRefusal)
        elif step == 'cartesian_retreat' and getattr(node,'enable_continuous_loaded_descent',False):
            typed = ('retreat_clearance_refusal',RETREAT_REFUSAL,RetreatClearanceRefusal)
        if typed and type(clearance) in (int, float) and 0. <= clearance < MIN_SUFFIX_CLEARANCE:
            from .shared_arm_timing import trajectory_digest
            field,tag,exception=typed
            event[field]=tag
            event.update(retimed_trajectory_sha256=trajectory_digest(trajectory),
                         retimed_duration_ns=time_ns(trajectory.joint_trajectory.points[-1]))
            raise exception(error)
        raise ValueError(error)
    if step.startswith(PREFIX) or step in SUFFIX:
        event['retimed_duration_ns'] = time_ns(trajectory.joint_trajectory.points[-1])


def valid_home_clearance_refusal(event, enabled):
    return _valid_clearance_refusal(event,enabled,'return_home','FINISHED_WORLD',
        'home_clearance_refusal',HOME_REFUSAL)


def valid_retreat_clearance_refusal(event, enabled):
    return _valid_clearance_refusal(event,enabled,'cartesian_retreat','RELEASED_CLEARANCE',
        'retreat_clearance_refusal',RETREAT_REFUSAL)


def _valid_clearance_refusal(event, enabled, step, phase, field, tag):
    """Check a narrowly typed planning refusal without treating it as a command."""
    from .command_clearance import metric_errors
    from .execution_scene_readback import snapshot_errors
    from .shared_arm_timing import _report_errors
    from .shared_payload_contact import phase_errors
    try:
        clearance = event['clearance']
        distance = clearance['minimum_world_clearance_m']
        if (enabled is not True or event[field] != tag or event['step'] != step
                or event['phase'] != phase or event['executed'] is not False
                or event['controller_commanded'] is not False or 'execution_trajectory_sha256' in event
                or 'action_status' in event or not 0. <= distance < MIN_SUFFIX_CLEARANCE
                or event['errors'] != [suffix_clearance_error(step, distance)]
                or metric_errors(clearance, event['validated_samples']) or not 0. <= event['wall_time_s'] <= 6.15
                or type(event['retimed_duration_ns']) is not int or event['retimed_duration_ns'] <= 0
                or snapshot_errors(event['source_expected'], event['source_observed'])
                or phase_errors(event['source_observed'], phase)):
            return False
        _report_errors(event['timing'], phase)
        return all(isinstance(event[key], str) and len(event[key]) == 64
                   and set(event[key]) <= set('0123456789abcdef')
                   for key in ('input_trajectory_sha256', 'retimed_trajectory_sha256'))
    except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
        return False


def readback_errors(task, enabled, *, continuous=False):
    try:
        if task.get('enable_velocity_limited_descent', False) is not enabled:
            raise ValueError('actual velocity-limited descent option differs')
        if task.get('enable_continuous_loaded_descent', False) is not continuous or enabled and continuous:
            raise ValueError('actual continuous descent option differs')
        horizon=task.get('continuous_descent_horizon',1)
        if type(horizon) is not int or horizon not in (1,2,3) or horizon!=1 and not continuous:
            raise ValueError('continuous descent horizon differs')
        calls = task.get('velocity_limited_descent_calls', [])
        events = task.get('private_prediction_events', [])
        expected_service = CONTINUOUS_SERVICE if continuous else SERVICE
        scoped = {row['sequence']: row for row in events if row.get('service') == expected_service}
        if any(row.get('service') in (SERVICE,CONTINUOUS_SERVICE) and row.get('service')!=expected_service for row in events):
            raise ValueError('descent service from another policy was used')
        if not enabled and not continuous:
            if calls or scoped:
                raise ValueError('unrequested velocity-limited descent activity')
            return []
        starts = set()
        approved = set()
        for call in calls:
            if not call['step'].startswith(PREFIX) or call['policy'] != POLICY:
                raise ValueError('velocity-limited measured call scope differs')
            sequence = call.get('private_prediction_sequence')
            if sequence is None and not call['success']:
                continue
            row = scoped[sequence]
            feedback = call['measured_feedback']
            check_feedback(feedback)
            request = row['request']
            joints = request['start_state']['joint_state']
            header = joints['header']['stamp']
            counts={f'{PREFIX}{i}_of_6':min(horizon,7-i) for i in range(1,7)}
            count=counts.get(call['step'],1)
            if (sequence in starts or request['phase'] != 'ATTACHED_DESCENT' or request['source_phase'] != 'ATTACHED_DESCENT'
                    or request['mode'] != 1 or row['executed'] is not False or len(request['waypoints']) != count
                    or joints['name'] != feedback['names'] or joints['position'] != feedback['positions']
                    or header['sec'] * 1000000000 + header['nanosec'] != feedback['stamp_ns']):
                raise ValueError('velocity-limited descent request did not use its measured seed')
            starts.add(sequence)
            if call['success']:
                if row['errors'] or row['fraction'] != 1. or row['service_reason'] != RESPONSE:
                    raise ValueError('rejected velocity-limited descent was promoted')
                approved.add((call['step'], call['trajectory_sha256']))
        if continuous:
            for sequence,row in scoped.items():
                if sequence not in starts and (row['request']['source_phase']!='APPROACH_WORLD'
                        or row['phase']!='ATTACHED_DESCENT' or row['request']['phase']!=row['phase']
                        or row['request']['mode']!=1 or not 1<=len(row['request']['waypoints'])<=horizon
                        or row['executed'] is not False):
                    raise ValueError('continuous descent nominal request scope differs')
        commanded = [row for row in task.get('arm_timing_events', []) if row['controller_commanded']]
        stages = []
        for row in commanded:
            step = row['step']
            if step.startswith(PREFIX):
                if (step, row['input_trajectory_sha256']) not in approved:
                    raise ValueError('descent command has no measured service approval')
                check_feedback(row['velocity_limited_dispatch_feedback'])
                if 'continuous_dispatch_wait_s' in row and (not continuous or
                        not 0.<=row['continuous_dispatch_wait_s']<=MAX_AGE):
                    raise ValueError('continuous descent dispatch wait exceeds the guarded window')
                stages.append(step)
            if step.startswith(PREFIX) or step in SUFFIX:
                if type(row['retimed_duration_ns']) is not int or row['retimed_duration_ns'] <= 0:
                    raise ValueError('velocity-limited timing evidence is missing')
            error = suffix_clearance_error(step, row.get('clearance', {}).get('minimum_world_clearance_m'))
            if error:
                raise ValueError(error)
        if task.get('final_state') == 'SUCCESS':
            if (stages != [f'{PREFIX}{index}_of_6' for index in range(1, 7)]
                    or 'return_home' not in [row['step'] for row in commanded]):
                raise ValueError('velocity-limited task lacks all six stages and return home')
            if continuous:
                branch, = [row for row in task['grasp_candidate_prevalidation_results']
                           if row.get('candidate_id')==task['selected_grasp_candidate_id'] and row.get('feasible') is True]
                predicted = {row['stage']: row for row in branch['loaded_path_checks']}
                source_phase = 'APPROACH_WORLD'
            else:
                audit, = task['loaded_reverse_execution_audits']
                branch, = [row for row in audit['branches'] if row['passed']]
                predicted = {row['stage']: row for row in branch['checks']}
                source_phase = 'ATTACHED_TRANSFER'
            for index in range(1, 7):
                report = predicted[f'descent_{index}']
                row = scoped[report['private_prediction_sequence']]
                if (report['success'] is not True or row['sequence'] in starts or row['service_reason'] != RESPONSE
                        or row['errors'] or row['fraction'] != 1. or row['request']['source_phase'] != source_phase
                        or len(row['request']['waypoints'])!=min(horizon,7-index)):
                    raise ValueError('selected transfer lacks its predicted velocity-limited descent')
            if any(predicted[step]['success'] is not True for step in ('retreat', 'home')):
                raise ValueError('selected transfer lacks release and home predictions')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as error:
        return ['velocity-limited descent: ' + str(error)]
