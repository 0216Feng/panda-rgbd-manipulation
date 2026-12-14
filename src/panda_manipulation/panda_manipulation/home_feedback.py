"""Independent post-terminal measured home observation; never a home command."""

from copy import deepcopy
import json
from math import isfinite
from time import monotonic


JOINT_NAMES = [f"panda_joint{i}" for i in range(1, 8)] + [
    "panda_finger_joint1", "panda_finger_joint2"]
HOME = [0., -.785, 0., -2.356, 0., 1.571, .785]
HOME_TOLERANCE_RAD = .03
MAX_RECEIPT_AGE_S = .5
OBSERVATION_WINDOW_S = 1.
MAXIMUM_OBSERVATION_S = 2.
MINIMUM_SAMPLES = 3
MINIMUM_SPAN_S = .2


def home_feedback_errors(report):
    """Recompute the measured-home gate from captured post-terminal samples."""
    errors = []
    if not isinstance(report, dict):
        return ['invalid home observation report']
    elapsed = report.get('observation_elapsed_s')
    valid_elapsed = type(elapsed) in (int, float) and isfinite(elapsed)
    if not valid_elapsed or not OBSERVATION_WINDOW_S <= elapsed <= MAXIMUM_OBSERVATION_S:
        errors.append('home observation window incomplete or timed out')
    if report.get('pipeline_state') != 'SUCCESS' or report.get('physical_execution_requested') is not True:
        errors.append('physical pipeline did not succeed')
    samples = report.get('samples', [])
    if not isinstance(samples, list) or not all(isinstance(s, dict) for s in samples):
        return errors + ['invalid post-terminal joint samples']
    valid = [s for s in samples if s.get('valid') is True]
    if len(valid) < MINIMUM_SAMPLES:
        errors.append('complete post-terminal joint samples missing')
        return errors
    last = valid[-MINIMUM_SAMPLES:]
    valid_times = valid_elapsed and all(
        type(s.get('elapsed_s')) in (int, float) and isfinite(s['elapsed_s'])
        and 0. <= s['elapsed_s'] <= elapsed for s in last)
    if not valid_times:
        errors.append('feedback precedes terminal result')
    if valid_times and last[-1]['elapsed_s'] - last[0]['elapsed_s'] < MINIMUM_SPAN_S:
        errors.append('post-terminal sample span too short')
    if (not all(type(s.get('stamp_ns')) is int and s['stamp_ns'] >= 0 for s in last)
            or not all(last[i]['stamp_ns'] < last[i + 1]['stamp_ns'] for i in range(len(last) - 1))):
        errors.append('joint header stamps did not advance')
    age = report.get('latest_receipt_age_s')
    if type(age) not in (int, float) or not isfinite(age) or not 0. <= age <= MAX_RECEIPT_AGE_S:
        errors.append('final joint feedback missing or stale')
    for sample in last:
        positions = sample.get('positions', [])
        if (not isinstance(positions, list) or len(positions) != 9
                or not all(type(p) in (int, float) and isfinite(p) for p in positions)):
            errors.append('invalid measured arm/finger positions')
            break
        if any(abs(p - h) > HOME_TOLERANCE_RAD for p, h in zip(positions[:7], HOME)):
            errors.append('independently measured final home pose failed')
            break
    if any(s.get('valid') is not True for s in samples):
        errors.append('invalid post-terminal joint feedback observed')
    return errors


def verify_home_feedback(report, pipeline):
    """Bind raw home evidence to the physical terminal and frozen shared gates."""
    expected = dict(audit='independent_post_terminal_home', pipeline_state=pipeline['final_state'],
                    physical_execution_requested=(pipeline.get('execute_trajectories') is True
                                                  and pipeline.get('visualize_only_execution') is False),
                    joint_names=JOINT_NAMES, expected_home=HOME, home_tolerance_rad=HOME_TOLERANCE_RAD,
                    maximum_receipt_age_s=MAX_RECEIPT_AGE_S, observation_window_s=OBSERVATION_WINDOW_S,
                    maximum_observation_s=MAXIMUM_OBSERVATION_S, minimum_samples=MINIMUM_SAMPLES,
                    minimum_span_s=MINIMUM_SPAN_S, execution_modified=False, initial_home_substituted=False)
    if (not isinstance(report, dict) or any(
            type(report.get(k)) is not type(v) or report[k] != v for k, v in expected.items())):
        raise ValueError('independent home scope or numeric gates differ')
    errors = home_feedback_errors(report)
    if report.get('errors') != errors or report.get('final_state') != ('FAILED' if errors else 'SUCCESS'):
        raise ValueError('independent home measurements were reclassified')
    return report


class HomeFeedback:
    def __init__(self):
        self.started_at = None
        self.pipeline_state = None
        self.physical_execution_requested = False
        self.samples = []
        self.latest_received_at = None

    def on_result(self, payload, now):
        if self.started_at is not None or payload.get('final_state') not in ('SUCCESS', 'FAILED'):
            return
        self.started_at = now
        self.pipeline_state = payload['final_state']
        self.physical_execution_requested = (payload.get('execute_trajectories') is True
                                             and payload.get('visualize_only_execution') is False)

    def on_joint(self, message, now):
        if self.started_at is None or now < self.started_at:
            return
        if self.samples and now - self.latest_received_at < .1:
            return
        self.latest_received_at = now
        names, positions = list(message.name), list(message.position)
        complete = (len(names) == len(positions) and len(set(names)) == len(names)
                    and set(JOINT_NAMES).issubset(names)
                    and all(isfinite(p) for p in positions))
        values = dict(zip(names, positions))
        self.samples.append(dict(
            elapsed_s=now - self.started_at, valid=complete,
            stamp_ns=int(message.header.stamp.sec) * 1000000000 + int(message.header.stamp.nanosec),
            positions=[float(values[name]) for name in JOINT_NAMES] if complete else [],
            received_joint_names=names))

    def ready(self, now):
        return self.started_at is not None and now - self.started_at >= OBSERVATION_WINDOW_S

    def result(self, now):
        age = None if self.latest_received_at is None else now - self.latest_received_at
        report = dict(audit='independent_post_terminal_home', pipeline_state=self.pipeline_state,
                      physical_execution_requested=self.physical_execution_requested,
                      joint_names=JOINT_NAMES[:], expected_home=HOME[:],
                      latest_receipt_age_s=age, samples=deepcopy(self.samples),
                      home_tolerance_rad=HOME_TOLERANCE_RAD,
                      maximum_receipt_age_s=MAX_RECEIPT_AGE_S,
                      observation_window_s=OBSERVATION_WINDOW_S,
                      maximum_observation_s=MAXIMUM_OBSERVATION_S,
                      observation_elapsed_s=None if self.started_at is None else now - self.started_at,
                      minimum_samples=MINIMUM_SAMPLES, minimum_span_s=MINIMUM_SPAN_S,
                      execution_modified=False, initial_home_substituted=False)
        report['errors'] = home_feedback_errors(report)
        report['final_state'] = 'FAILED' if report['errors'] else 'SUCCESS'
        return report


def main(args=None):
    from .ros_helpers import require_ros2
    rclpy = require_ros2()
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    class Observer(Node):
        def __init__(self):
            super().__init__('home_feedback_observer')
            self.audit = HomeFeedback()
            self.finished = False
            durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.publisher = self.create_publisher(String, '/home_feedback_result', durable)
            self.create_subscription(String, '/pick_plan_result', self.on_result, durable)
            self.create_subscription(JointState, '/joint_states', self.on_joint, qos_profile_sensor_data)
            self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def on_result(self, message):
            try:
                self.audit.on_result(json.loads(message.data), monotonic())
            except (ValueError, TypeError, AttributeError):
                self.get_logger().error('Invalid pipeline result for independent home observation')

        def on_joint(self, message):
            if not self.finished:
                self.audit.on_joint(message, monotonic())

        def tick(self):
            if not self.finished and self.audit.ready(monotonic()):
                self.finished = True
                report = self.audit.result(monotonic())
                message = String(data=json.dumps(report, allow_nan=False, sort_keys=True))
                self.publisher.publish(message)
                self.get_logger().info('Home feedback: ' + message.data)

    rclpy.init(args=args)
    node = Observer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()
