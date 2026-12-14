"""Independent post-cancel stationarity window; never commands a stop or a home."""
from copy import deepcopy
import json
from math import isfinite
from time import monotonic

from .hand_cancellation import cancellation_errors
from .home_feedback import JOINT_NAMES
from .shared_hand_execution import POLICY, SPEC, command, audit_samples

PROBE_SPEC = dict(trigger='measured_motion_v1', minimum_motion_m=.0005, wall_wait_s=2., sample_period_s=.02)


def probe_motion_feedback(message, now_s, receipt_age_s, start):
    names = list(message.name)
    positions, velocities = list(message.position), list(message.velocity)
    if (not isinstance(start, list) or len(start) != 2
            or any(type(v) not in (int, float) or not isfinite(v) for v in positions + velocities + start)):
        raise ValueError('motion trigger feedback is nonfinite or malformed')
    stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    if (len(names) != len(positions) or len(names) != len(velocities) or len(set(names)) != len(names)
            or not set(JOINT_NAMES).issubset(names) or stamp_s <= 0.
            or not 0 <= message.header.stamp.nanosec < 1000000000
            or type(now_s) not in (int, float) or not 0 <= now_s - stamp_s <= .5
            or type(receipt_age_s) not in (int, float) or not 0 <= receipt_age_s <= .5):
        raise ValueError('motion trigger requires fresh complete feedback')
    by_name = dict(zip(names, zip(positions, velocities)))
    selected = [[float(v) for v in by_name[n]] for n in JOINT_NAMES]
    if any(not isfinite(v) for pair in selected for v in pair):
        raise ValueError('motion trigger feedback is nonfinite')
    displacement = [start[i] - selected[7 + i][0] for i in range(2)]
    if any(d < PROBE_SPEC['minimum_motion_m'] for d in displacement):
        raise ValueError('both fingers have not reached motion trigger')
    return dict(start_fingers=start[:], positions=[p for p, _ in selected],
                velocities=[v for _, v in selected], displacement_m=displacement,
                header_age_s=now_s - stamp_s, receipt_age_s=receipt_age_s)


def finite(values):
    return isinstance(values, list) and len(values) == 9 and all(
        type(v) in (int, float) and isfinite(v) for v in values)


def probe_errors(pipeline):
    if not isinstance(pipeline, dict):
        return ['pipeline cancellation evidence missing']
    errors = []
    if pipeline.get('shared_hand_cancel_probe_contract') != PROBE_SPEC:
        errors.append('measured-motion cancellation probe contract missing')
    trigger = pipeline.get('shared_hand_cancel_probe_observation')
    if (not isinstance(trigger, dict) or not finite(trigger.get('positions')) or not finite(trigger.get('velocities'))
            or type(trigger.get('elapsed_s')) not in (int, float) or not 0 <= trigger['elapsed_s'] <= 2.
            or any(type(trigger.get(k)) not in (int, float) or not 0 <= trigger[k] <= .5
                   for k in ('header_age_s', 'receipt_age_s'))):
        errors.append('fresh measured-motion cancellation trigger missing')
    if (pipeline.get('final_state') != 'FAILED' or pipeline.get('shared_hand_cancel_probe') is not True
            or pipeline.get('execute_trajectories') is not True
            or pipeline.get('visualize_only_execution') is not False
            or pipeline.get('failure_reason') != 'gripper_open: development hand cancellation probe'
            or pipeline.get('shared_hand_stop_unconfirmed') is not False):
        errors.append('expected physical cancellation probe failure missing')
    records = pipeline.get('shared_hand_cancellations', [])
    if not isinstance(records, list) or len(records) != 1 or not isinstance(records[0], dict):
        errors.append('one owned-goal cancellation record required')
    else:
        errors.extend(cancellation_errors(records[0]))
        if (records[0].get('stage') != 'gripper_open' or records[0].get('verified') is not True
                or records[0].get('original_reason') != 'development hand cancellation probe'):
            errors.append('probe cancellation stage or original reason differs')
    commands = pipeline.get('gripper_command_history', [])
    if (not isinstance(commands, list) or len(commands) != 1 or not isinstance(commands[0], dict)
            or commands[0].get('stage') != 'gripper_open'):
        errors.append('motion continued after cancellation probe')
    else:
        try:
            entry, audit = commands[0], commands[0]['path_audit']
            feedback = audit['measured_feedback']
            if (pipeline['gripper_execution_policy'] != POLICY
                    or pipeline['shared_hand_execution_contract'] != SPEC
                    or entry['execution_policy'] != POLICY or not finite(feedback['positions'])
                    or not finite(feedback['velocities']) or feedback['joint_names'] != JOINT_NAMES):
                raise ValueError('shared physical hand contract or measured start differs')
            if any(abs(v) > (.02 if i < 7 else .002) for i, v in enumerate(feedback['velocities'])):
                raise ValueError('command start was not stationary')
            for key in ('header_age_s', 'receipt_age_s'):
                if type(feedback.get(key)) not in (int, float) or not 0 <= feedback[key] <= .5:
                    raise ValueError('command start was not fresh')
            expected = command(feedback['positions'][-2:], .035)
            if any(entry[key] != value for key, value in expected.items()):
                raise ValueError('hand waveform or tolerance changed for cancellation')
            if isinstance(trigger, dict):
                displacement = [feedback['positions'][7+i] - trigger['positions'][7+i] for i in range(2)]
                if (trigger.get('start_fingers') != feedback['positions'][-2:]
                        or trigger.get('displacement_m') != displacement
                        or any(d < PROBE_SPEC['minimum_motion_m'] for d in displacement)):
                    raise ValueError('trigger did not observe both moving fingers from command start')
            samples = audit_samples(feedback['positions'], .035)
            if (audit['samples'] != samples or type(audit['validated_samples']) is not int
                    or audit['validated_samples'] != len(samples) or audit['success'] is not True
                    or audit['collision_policy_modified'] is not False):
                raise ValueError('whole-robot hand sweep was not fully audited')
            results = pipeline['gripper_execution_results']
            if (len(results) != 1 or results[0]['stage'] != 'gripper_open'
                    or results[0]['success'] is not False or results[0]['action_failure_promoted'] is not False):
                raise ValueError('canceled hand failure was promoted or retried')
        except (KeyError, ValueError, TypeError, AttributeError, IndexError) as error:
            errors.append('canceled hand command evidence: ' + str(error))
    steps = pipeline.get('steps', [])
    if not isinstance(steps, list) or any(not isinstance(s, dict) or not isinstance(s.get('step'), str) for s in steps):
        errors.append('pipeline steps malformed')
    elif any(s.get('success') is True and (s['step'].startswith(('ompl_', 'cartesian_'))
            or s['step'] == 'return_home') for s in steps):
        errors.append('arm motion occurred in initial-hand-only probe')
    return errors


def stop_errors(report):
    if not isinstance(report, dict):
        return ['stationarity evidence missing']
    declared_errors = report.get('probe_errors')
    errors = (list(declared_errors) if isinstance(declared_errors, list)
              and all(isinstance(e, str) for e in declared_errors) else ['probe verification missing'])
    if (report.get('audit') != 'independent_hand_cancel_stationarity'
            or report.get('execution_modified') is not False
            or report.get('joint_names') != JOINT_NAMES
            or report.get('window_s') != 1. or report.get('maximum_window_s') != 2.
            or report.get('maximum_receipt_age_s') != .5
            or report.get('arm_speed_limit_rad_s') != .02 or report.get('finger_speed_limit_m_s') != .002
            or report.get('arm_displacement_limit_rad') != .001
            or report.get('finger_displacement_limit_m') != .0001):
        errors.append('stationarity scope or thresholds differ')
    elapsed, age = report.get('elapsed_s'), report.get('latest_receipt_age_s')
    if type(elapsed) not in (int, float) or not isfinite(elapsed) or not 1. <= elapsed <= 2.:
        return errors + ['post-cancel observation window incomplete or timed out']
    if type(age) not in (int, float) or not isfinite(age) or not 0. <= age <= .5:
        errors.append('post-cancel feedback stale or missing')
    samples = report.get('samples', [])
    if not isinstance(samples, list) or len(samples) < 3:
        return errors + ['three post-cancel joint samples required']
    for sample in samples:
        if (not isinstance(sample, dict) or not finite(sample.get('positions')) or not finite(sample.get('velocities'))
                or type(sample.get('header_age_s')) not in (int, float) or not 0. <= sample['header_age_s'] <= .5
                or type(sample.get('elapsed_s')) not in (int, float) or not 0. <= sample['elapsed_s'] <= elapsed
                or type(sample.get('stamp_ns')) is not int or sample['stamp_ns'] <= 0):
            return errors + ['invalid, stale or pre-terminal joint feedback']
    if any(a['elapsed_s'] >= b['elapsed_s'] or a['stamp_ns'] >= b['stamp_ns'] for a, b in zip(samples, samples[1:])):
        errors.append('post-cancel feedback is not ordered or advancing')
    tail = samples[-3:]
    if (tail[-1]['elapsed_s'] - tail[0]['elapsed_s'] < .2
            or not tail[0]['stamp_ns'] < tail[1]['stamp_ns'] < tail[2]['stamp_ns']):
        errors.append('post-cancel sample span or advancing stamps missing')
    for index in range(9):
        if max(abs(s['velocities'][index]) for s in tail) > (.02 if index < 7 else .002):
            errors.append('post-cancel measured speed exceeds stationary limit')
            break
        positions = [s['positions'][index] for s in tail]
        if max(positions) - min(positions) > (.001 if index < 7 else .0001):
            errors.append('post-cancel measured displacement exceeds stationary limit')
            break
    start = report.get('command_start_fingers')
    if (not isinstance(start, list) or len(start) != 2
            or any(type(v) not in (int, float) or not isfinite(v) for v in start)
            or any(start[i] - tail[-1]['positions'][7 + i] < .0001 for i in range(2))):
        errors.append('both physical fingers did not demonstrate pre-cancel motion')
    return errors


class HandStopFeedback:
    def __init__(self):
        self.started_at, self.latest_at, self.pipeline, self.samples = None, None, None, []

    def on_result(self, pipeline, now):
        if self.started_at is None and isinstance(pipeline, dict) and pipeline.get('final_state') in ('SUCCESS', 'FAILED'):
            self.started_at, self.pipeline = now, deepcopy(pipeline)

    def on_joint(self, message, now, ros_now_s):
        if self.started_at is None or now < self.started_at or self.latest_at is not None and now - self.latest_at < .1:
            return
        self.latest_at = now
        names, positions, velocities = list(message.name), list(message.position), list(message.velocity)
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        complete = len(names) == len(positions) == len(velocities) and len(set(names)) == len(names) and set(JOINT_NAMES).issubset(names)
        by_name = dict(zip(names, zip(positions, velocities)))
        def number(value):
            return float(value) if type(value) in (int, float) and isfinite(value) else None
        self.samples.append(dict(elapsed_s=now - self.started_at, stamp_ns=stamp,
                                 header_age_s=number(ros_now_s - stamp * 1e-9),
                                 positions=[number(by_name[n][0]) for n in JOINT_NAMES] if complete else [],
                                 velocities=[number(by_name[n][1]) for n in JOINT_NAMES] if complete else []))

    def ready(self, now):
        return self.started_at is not None and now - self.started_at >= 1.

    def result(self, now):
        pipeline = self.pipeline or {}
        commands = pipeline.get('gripper_command_history', [])
        try:
            start = commands[0]['points'][0]['positions']
        except (TypeError, KeyError, IndexError):
            start = []
        records = pipeline.get('shared_hand_cancellations')
        goal_uuid = records[0].get('goal_uuid') if isinstance(records, list) and records and isinstance(records[0], dict) else None
        report = dict(audit='independent_hand_cancel_stationarity', execution_modified=False,
                      pipeline_state=pipeline.get('final_state'), failure_reason=pipeline.get('failure_reason'),
                      cancellation_goal_uuid=goal_uuid,
                      joint_names=JOINT_NAMES[:], probe_errors=probe_errors(pipeline), command_start_fingers=start,
                      window_s=1., maximum_window_s=2., maximum_receipt_age_s=.5,
                      arm_speed_limit_rad_s=.02, finger_speed_limit_m_s=.002,
                      arm_displacement_limit_rad=.001, finger_displacement_limit_m=.0001,
                      elapsed_s=None if self.started_at is None else now - self.started_at,
                      latest_receipt_age_s=None if self.latest_at is None else now - self.latest_at,
                      samples=deepcopy(self.samples))
        report['errors'] = stop_errors(report)
        report['final_state'] = 'FAILED' if report['errors'] else 'SUCCESS'
        return report


def main(args=None):
    from .ros_helpers import require_ros2
    rclpy = require_ros2()
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    class Observer(Node):
        def __init__(self):
            super().__init__('hand_stop_feedback_observer')
            self.audit, self.finished = HandStopFeedback(), False
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.publisher = self.create_publisher(String, '/hand_stop_feedback', qos)
            self.create_subscription(String, '/pick_plan_result', self.on_result, qos)
            self.create_subscription(JointState, '/joint_states', self.on_joint, qos_profile_sensor_data)
            self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def on_result(self, message):
            try:
                self.audit.on_result(json.loads(message.data), monotonic())
            except (ValueError, TypeError):
                self.get_logger().warning('Malformed pipeline status ignored; no stop certified')

        def on_joint(self, message):
            if not self.finished:
                self.audit.on_joint(message, monotonic(), self.get_clock().now().nanoseconds * 1e-9)

        def tick(self):
            if not self.finished and self.audit.ready(monotonic()):
                self.finished = True
                message = String(data=json.dumps(self.audit.result(monotonic()), allow_nan=False, sort_keys=True))
                self.publisher.publish(message)
                self.get_logger().info('Hand stop feedback: ' + message.data)

    rclpy.init(args=args)
    node = Observer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
