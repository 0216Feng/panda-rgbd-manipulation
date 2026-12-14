"""Verify synchronized dual-finger control in Gazebo."""

from __future__ import annotations

import json
import time
from math import isfinite
from typing import List

from .ros_helpers import require_ros2


FINGER_JOINTS = ["panda_finger_joint1", "panda_finger_joint2"]
EXERCISE_POLICY = 'sdk_hand_exercise_evidence_v1'
STARTUP_POLICY = 'hand_active_controller_startup_v1'
CONTROLLER_QUERY_TIMEOUT_S = 1.0
CONTROLLER_MAX_AGE_S = .5


def controller_observation(response, controller, requested_at, received_at, service_name='/controller_manager/list_controllers'):
    entries = [(value.name, value.state) for value in response.controller]
    if len({name for name, _ in entries}) != len(entries):raise ValueError('duplicate controller state names')
    matches = [state for name, state in entries if name == controller]
    if len(matches) != 1:raise ValueError('required controller state missing')
    return dict(policy=STARTUP_POLICY, controller=controller, state=matches[0],
                service_name=service_name, query_sent_monotonic_s=requested_at, query_received_monotonic_s=received_at)


def controller_admission_errors(observation, controller, now):
    try:
        if observation['policy'] != STARTUP_POLICY or observation['controller'] != controller or observation['state'] != 'active':
            raise ValueError('required controller is not observed active')
        if type(observation['service_name']) is not str or not observation['service_name'].startswith('/'):
            raise ValueError('controller service identity missing')
        sent, received = (observation[key] for key in ('query_sent_monotonic_s', 'query_received_monotonic_s'))
        if any(type(value) not in (int, float) or not isfinite(value) or value < 0 for value in (sent, received, now)):
            raise ValueError('invalid controller query time')
        if not sent <= received <= now or received - sent > CONTROLLER_QUERY_TIMEOUT_S or now - received > CONTROLLER_MAX_AGE_S:
            raise ValueError('controller query is late, stale or reordered')
        return []
    except (KeyError, TypeError, ValueError) as error:return [str(error)]


def startup_feedback_errors(positions, receipt_age, header_age=None):
    if len(positions) != 2 or any(type(value) not in (int, float) or not isfinite(value) or not 0 <= value <= .040001 for value in positions):
        return ['complete finite finger start feedback missing']
    for age in (receipt_age,) if header_age is None else (receipt_age, header_age):
        if type(age) not in (int, float) or not isfinite(age) or not 0 <= age <= .5:
            return ['finger start feedback is stale or reordered']
    return []


def startup_readback_errors(admission, phase):
    try:
        controller = admission['controller_observation']['controller']
        sent = phase['sent_monotonic_s']
        errors = controller_admission_errors(admission['controller_observation'], controller, sent)
        started, timeout, admitted = (admission[key] for key in ('started_monotonic_s', 'startup_timeout_s', 'admitted_monotonic_s'))
        if any(type(value) not in (int, float) or not isfinite(value) for value in (started, timeout, admitted)) or timeout <= 0:
            raise ValueError('invalid startup deadline')
        if not 0 <= started <= admission['controller_observation']['query_sent_monotonic_s'] <= admission['controller_observation']['query_received_monotonic_s'] <= admitted <= sent <= started + timeout:
            raise ValueError('first hand dispatch exceeded original startup deadline')
        if admission['policy'] != STARTUP_POLICY or phase['phase'] != 'close' or phase['start_positions_m'] != admission['start_positions_m']:
            raise ValueError('startup admission not bound to actual first close')
        errors.extend(startup_feedback_errors(admission['start_positions_m'], admission['joint_receipt_age_s'], admission['joint_header_age_s']))
        return errors
    except (KeyError, TypeError, ValueError) as error:return [str(error)]


def terminal_errors(status, error_code):
    return [] if type(status) is int and status == 4 and type(error_code) is int and error_code == 0 else ['hand action terminal did not succeed']


def endpoint_errors(positions, target, receipt_age_s, header_age_s=None, sync_tolerance=.003):
    if (len(positions) != 2 or any(type(value) not in (int, float) or not isfinite(value) for value in positions)
            or type(target) not in (int, float) or not isfinite(target) or not 0 <= target <= .04):
        return ['invalid finite finger feedback/target']
    if (type(receipt_age_s) not in (int, float) or not isfinite(receipt_age_s) or not 0 <= receipt_age_s <= .5
            or header_age_s is not None and (type(header_age_s) not in (int, float) or not isfinite(header_age_s) or not 0 <= header_age_s <= .5)):
        return ['finger feedback missing or stale']
    if type(sync_tolerance) not in (int, float) or not isfinite(sync_tolerance) or sync_tolerance < 0:
        return ['invalid synchronization tolerance']
    if any(abs(position - target) > .004 for position in positions):return ['measured finger endpoint differs from target']
    if abs(positions[0] - positions[1]) > sync_tolerance:return ['dual-finger synchronization failed']
    return []


def main(args: List[str] | None = None) -> None:
    rclpy = require_ros2()
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ListControllers
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from .hand_cancellation import uuid_values
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectoryPoint

    class GazeboGripperSmokeTest(Node):
        def __init__(self) -> None:
            super().__init__("gazebo_gripper_smoke_test")
            self.declare_parameter(
                "action_name",
                "/panda_hand_controller/follow_joint_trajectory",
            )
            self.declare_parameter("closed_position", 0.015)
            self.declare_parameter("open_position", 0.04)
            self.declare_parameter("motion_duration_s", 1.5)
            self.declare_parameter("server_timeout_s", 30.0)
            self.declare_parameter("finger_sync_tolerance", 0.003)
            self.declare_parameter('linger_after_result', False)
            self.declare_parameter('controller_name', 'panda_hand_controller')
            self.declare_parameter('controller_manager_service', '/controller_manager/list_controllers')

            self.done = False
            self.goal_active = False
            self.current_positions = {}
            self.latest_joint_receipt = None
            self.latest_joint_stamp_s = None
            self.history = []
            self.endpoint_timer = None
            self.controller_future = None
            self.controller_requested_at = None
            self.controller_evidence = None
            self.next_controller_query = 0.
            self.controller_query_count = 0
            self.controller_query_errors = []
            self.startup_admission = None
            self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.started_at = time.monotonic()
            action_name = str(self.get_parameter("action_name").value)
            self.client = ActionClient(self, FollowJointTrajectory, action_name)
            self.controller_client = self.create_client(ListControllers, str(self.get_parameter('controller_manager_service').value))
            self.publisher = self.create_publisher(String, "/gazebo_gripper_result", 10)
            from sensor_msgs.msg import JointState

            from rclpy.qos import qos_profile_sensor_data
            self.create_subscription(JointState, "/joint_states", self.on_joint_state, qos_profile_sensor_data)
            self.timer = self.create_timer(.1, self.try_start, clock=self.steady_clock)
            self.pause_timer = None
            self.get_logger().info(f"Waiting for hand controller action {action_name}.")

        def on_joint_state(self, message) -> None:
            if len(message.name) != len(message.position) or any(message.name.count(name) != 1 for name in FINGER_JOINTS):
                self.current_positions = {}; self.latest_joint_receipt = None
                return
            values = dict(zip(message.name, message.position))
            self.current_positions = {name: values[name] for name in FINGER_JOINTS}
            self.latest_joint_receipt = time.monotonic()
            self.latest_joint_stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

        def try_start(self) -> None:
            if self.goal_active or self.done:
                return
            timeout_s = float(self.get_parameter("server_timeout_s").value)
            now = time.monotonic()
            if not isfinite(timeout_s) or timeout_s <= 0 or now - self.started_at > timeout_s:
                self.finish(False, "timed out waiting for active hand controller and fresh feedback")
                return
            controller = str(self.get_parameter('controller_name').value)
            if self.controller_future is not None:
                if self.controller_future.done():
                    try:
                        self.controller_evidence = controller_observation(self.controller_future.result(), controller,
                            self.controller_requested_at, now, str(self.get_parameter('controller_manager_service').value))
                    except (AttributeError, TypeError, ValueError, RuntimeError) as error:
                        self.controller_evidence = None; self.controller_query_errors.append(str(error))
                    self.controller_future = None; self.next_controller_query = now + .2
                elif now - self.controller_requested_at >= CONTROLLER_QUERY_TIMEOUT_S:
                    self.controller_client.remove_pending_request(self.controller_future)
                    self.controller_future = None; self.controller_evidence = None
                    self.controller_query_errors.append('controller query timed out')
                    self.next_controller_query = now + .2
            if (self.controller_future is None and now >= self.next_controller_query and self.controller_client.service_is_ready()
                    and controller_admission_errors(self.controller_evidence, controller, now)):
                self.controller_requested_at = now
                self.controller_future = self.controller_client.call_async(ListControllers.Request())
                self.controller_query_count += 1
            if controller_admission_errors(self.controller_evidence, controller, now):return
            if not self.client.server_is_ready():
                return
            if not all(joint_name in self.current_positions for joint_name in FINGER_JOINTS):
                return
            receipt_age = now - self.latest_joint_receipt if self.latest_joint_receipt is not None else float('inf')
            header_age = (self.get_clock().now().nanoseconds * 1e-9 - self.latest_joint_stamp_s
                          if self.get_parameter('use_sim_time').value and self.latest_joint_stamp_s is not None else None)
            positions = [self.current_positions[name] for name in FINGER_JOINTS]
            if startup_feedback_errors(positions, receipt_age, header_age):return
            self.startup_admission = dict(policy=STARTUP_POLICY, controller_observation=dict(self.controller_evidence),
                started_monotonic_s=self.started_at, startup_timeout_s=timeout_s, admitted_monotonic_s=now,
                start_positions_m=positions, joint_receipt_age_s=receipt_age, joint_header_age_s=header_age)
            self.timer.cancel()
            self.send_position(float(self.get_parameter("closed_position").value), "close")

        def send_position(self, position: float, phase: str) -> None:
            now = time.monotonic()
            positions = [self.current_positions.get(name) for name in FINGER_JOINTS]
            receipt_age = now - self.latest_joint_receipt if self.latest_joint_receipt is not None else float('inf')
            header_age = (self.get_clock().now().nanoseconds * 1e-9 - self.latest_joint_stamp_s
                          if self.get_parameter('use_sim_time').value and self.latest_joint_stamp_s is not None else None)
            errors = startup_feedback_errors(positions, receipt_age, header_age)
            if errors:
                self.finish(False, phase + ' dispatch feedback: ' + '; '.join(errors))
                return
            duration_s = float(self.get_parameter("motion_duration_s").value)
            seconds = int(duration_s)
            start_point = JointTrajectoryPoint()
            start_point.positions = [
                float(self.current_positions[joint_name])
                for joint_name in FINGER_JOINTS
            ]
            start_point.time_from_start = Duration(sec=0, nanosec=100_000_000)

            target_point = JointTrajectoryPoint()
            target_point.positions = [position, position]
            target_point.time_from_start = Duration(
                sec=seconds,
                nanosec=int((duration_s - seconds) * 1_000_000_000),
            )
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(FINGER_JOINTS)
            goal.trajectory.points = [start_point, target_point]
            self.goal_active = True
            self.history.append(dict(phase=phase, target_m=position, sent_monotonic_s=time.monotonic(),
                                     goal_uuid=[], accepted=False, action_status=None, error_code=None,
                                     joint_names=list(FINGER_JOINTS), start_positions_m=list(start_point.positions),
                                     trajectory_points=[dict(positions_m=list(start_point.positions), time_from_start_s=.1),
                                                        dict(positions_m=list(target_point.positions), time_from_start_s=duration_s)]))
            if phase == 'close':
                self.startup_admission['joint_receipt_age_s'] = self.history[-1]['sent_monotonic_s'] - self.latest_joint_receipt
                self.startup_admission['joint_header_age_s'] = (self.get_clock().now().nanoseconds * 1e-9 - self.latest_joint_stamp_s
                    if self.get_parameter('use_sim_time').value else None)
                errors = startup_readback_errors(self.startup_admission, self.history[-1])
                if errors:
                    self.goal_active = False
                    self.finish(False, 'startup admission: ' + '; '.join(errors))
                    return
            self.get_logger().info(f"Sending synchronized gripper {phase} command: {position:.3f} m.")
            self.client.send_goal_async(goal).add_done_callback(
                lambda future: self.on_goal_response(future, phase)
            )

        def on_goal_response(self, future, phase: str) -> None:
            goal_handle = future.result()
            if self.done:
                if goal_handle.accepted:goal_handle.cancel_goal_async()
                return
            if not goal_handle.accepted:
                self.finish(False, f"hand controller rejected {phase} goal")
                return
            self.history[-1].update(accepted=True, goal_uuid=uuid_values(goal_handle.goal_id), accepted_monotonic_s=time.monotonic())
            goal_handle.get_result_async().add_done_callback(
                lambda future: self.on_result(future, phase)
            )

        def on_result(self, future, phase: str) -> None:
            wrapped = future.result()
            result = wrapped.result
            self.goal_active = False
            self.history[-1].update(action_status=wrapped.status, error_code=result.error_code,
                                    terminal_monotonic_s=time.monotonic())
            if terminal_errors(wrapped.status, result.error_code):
                self.finish(
                    False,
                    f"{phase} failed: status={wrapped.status}, code={result.error_code}, message={result.error_string}",
                )
                return
            self.endpoint_deadline = time.monotonic() + 5.
            self.endpoint_timer = self.create_timer(.02, lambda: self.verify_endpoint(phase), clock=self.steady_clock)
            self.verify_endpoint(phase)

        def verify_endpoint(self, phase):
            if self.done:return
            now = time.monotonic()
            positions = [float(self.current_positions[name]) for name in FINGER_JOINTS if name in self.current_positions]
            receipt_age = now - self.latest_joint_receipt if self.latest_joint_receipt is not None else float('inf')
            header_age = (self.get_clock().now().nanoseconds * 1e-9 - self.latest_joint_stamp_s
                          if self.get_parameter('use_sim_time').value and self.latest_joint_stamp_s is not None else None)
            errors = endpoint_errors(positions, self.history[-1]['target_m'], receipt_age, header_age,
                                     float(self.get_parameter('finger_sync_tolerance').value))
            if errors and now < self.endpoint_deadline:return
            self.endpoint_timer.cancel(); self.destroy_timer(self.endpoint_timer); self.endpoint_timer = None
            if errors:
                self.finish(False, phase + ' endpoint: ' + '; '.join(errors))
                return
            self.history[-1].update(endpoint_positions_m=positions, receipt_age_s=receipt_age, header_age_s=header_age,
                                    endpoint_verified_monotonic_s=now)
            if phase == "close":
                self.pause_timer = self.create_timer(1.0, self.send_open_once)
                return
            self.finish(True, "both physical fingers closed and opened synchronously")

        def send_open_once(self) -> None:
            if self.pause_timer is not None:
                self.pause_timer.cancel()
                self.pause_timer = None
            self.send_position(float(self.get_parameter("open_position").value), "open")

        def finish(self, success: bool, reason: str) -> None:
            if self.done:return
            if self.controller_future is not None:
                self.controller_client.remove_pending_request(self.controller_future); self.controller_future = None
            payload = {
                "final_state": "SUCCESS" if success else "FAILED",
                "controller": str(self.get_parameter('controller_name').value),
                "reason": reason,
                'policy': EXERCISE_POLICY, 'phases': self.history,
                'linger_after_result': bool(self.get_parameter('linger_after_result').value),
                'feedback_clock_scope': 'simulation_and_receipt' if self.get_parameter('use_sim_time').value else 'receipt_only',
                'startup_admission': self.startup_admission, 'controller_query_count': self.controller_query_count,
                'controller_query_errors': self.controller_query_errors,
                'ros_clock_now_ns': self.get_clock().now().nanoseconds,
            }
            message = String()
            message.data = json.dumps(payload, allow_nan=False)
            self.publisher.publish(message)
            log = self.get_logger().info if success else self.get_logger().error
            log(message.data)
            self.done = True

    rclpy.init(args=args)
    node = GazeboGripperSmokeTest()
    try:
        while rclpy.ok() and (not node.done or node.get_parameter('linger_after_result').value):
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
