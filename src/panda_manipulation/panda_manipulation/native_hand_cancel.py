"""Raw native cancellation verification and a read-only measured stop observer."""
from copy import deepcopy

from .hand_cancellation import cancellation_errors
from .hand_stop_feedback import HandStopFeedback, PROBE_SPEC, stop_errors
from .shared_hand_execution import POLICY, SPEC, command, audit_samples, finite


REASON = 'open gripper: development hand cancellation probe'


def probe_errors(native):
    if not isinstance(native, dict):
        return ['native cancellation terminal missing']
    errors = []
    expected = dict(final_state='FAILED', native_hand_cancel_probe=True,
                    execute_task_requested=True, execution_performed=True,
                    physical_execution_verified=False, controller_stop_unconfirmed=False,
                    cancellation_acknowledged=True, cancellation_terminal_confirmed=True,
                    gripper_execution_policy=POLICY, start_state_source='joint_states',
                    gripper_command_policy='shared_hand_goals_v1', grasp_candidate_policy='shared_palm_v1',
                    gripper_goal_positions_m=[.035, .024, .035],
                    execution_backend='moveit_arm_dual_finger_controller_adapter',
                    measured_start_verified=True, detected_center_verified=True,
                    trajectory_validation_passed=True, geometry_validation_passed=True,
                    target_pose_source='detected_object_pose', scene_profile='gazebo_world',
                    execution_stage='open gripper', executed_stage_names=[],
                    execution_validated_arm_stages=0, executed_home_verified=False,
                    failure_reason=REASON, reason=REASON)
    if any(native.get(k) != v or type(native.get(k)) is not type(v) for k, v in expected.items()):
        errors.append('native initial-hand-only failure scope differs')
    if (native.get('native_hand_cancel_probe_contract') != PROBE_SPEC
            or native.get('shared_hand_execution_contract') != SPEC):
        errors.append('native motion or hand execution contract differs')
    try:
        records = native['controller_cancellations']
        if not isinstance(records, list) or len(records) != 1 or not isinstance(records[0], dict):
            raise ValueError('one owned native cancellation record required')
        record = records[0]
        errors.extend(cancellation_errors(record))
        if (record.get('terminal_goal_uuid') != record.get('goal_uuid')
                or type(record.get('terminal_error_code')) is not int
                or record.get('stage') != 'open gripper'
                or record.get('action_name') != '/panda_hand_controller/follow_joint_trajectory'
                or record.get('original_reason') != REASON
                or record.get('verified') is not True or record.get('physical_stop_verified') is not False
                or record.get('errors') != [] or record.get('transport_errors') != []):
            raise ValueError('native cancellation UUID, original reason or verification differs')
        events = native['execution_events']
        if not isinstance(events, list) or any(not isinstance(e, dict) for e in events):
            raise ValueError('native execution events malformed')
        commands = [e for e in events if e.get('event') == 'controller_command']
        audits = [e for e in events if e.get('event') == 'hand_path_audit']
        results = [e for e in events if e.get('event') == 'hand_controller_result']
        if (len(commands) != 1 or len(audits) != 1 or len(results) != 1
                or any(e.get('stage') != 'open gripper' for e in commands + audits + results)
                or any(e.get('event') in ('motion_completed', 'measured_endpoint') for e in events)
                or any(e.get('event') == 'scene_applied' and e.get('payload_attached') is not False for e in events)
                or not any(e.get('event') == 'controllers_active_verified' for e in events)):
            raise ValueError('native motion continued, attachment occurred or ordered hand evidence missing')
        entry, audit, result = commands[0], audits[0], results[0]
        if (not events.index(audit) < events.index(entry) < events.index(result)
                or not any(e.get('event') == 'controllers_active_verified' for e in events[:events.index(entry)])):
            raise ValueError('native audit, command and terminal ordering differs')
        start = entry['measured_positions']
        velocities = entry['measured_velocities']
        if (not finite(start, 9) or not finite(velocities, 9)
                or any(abs(v) > (.02 if i < 7 else .002) for i, v in enumerate(velocities))
                or any(type(entry.get(k)) not in (int, float) or not 0 <= entry[k] <= .5
                       for k in ('header_age_s', 'receipt_age_s'))):
            raise ValueError('native command start was not fresh stationary measured feedback')
        expected_command = command(start[-2:], .035)
        if (entry.get('execution_policy') != POLICY
                or any(entry.get(k) != v for k, v in expected_command.items())):
            raise ValueError('native hand waveform or tolerance changed for probe')
        samples = audit['samples']
        expected_samples = audit_samples(start, .035)
        if (audit.get('measured_positions') != start or audit.get('target') != .035
                or audit.get('collision_policy_modified') is not False
                or type(audit.get('validated_samples')) is not int
                or audit['validated_samples'] != len(expected_samples)
                or not isinstance(samples, list) or len(samples) != len(expected_samples)
                or any(not finite(a, 9) or any(abs(x-y) > 1e-12 for x, y in zip(a, b))
                       for a, b in zip(samples, expected_samples))):
            raise ValueError('native raw whole-robot hand sweep differs')
        trigger = native['native_hand_cancel_probe_observation']
        if (not isinstance(trigger, dict) or not finite(trigger.get('positions'), 9)
                or not finite(trigger.get('velocities'), 9)
                or type(trigger.get('elapsed_s')) not in (int, float) or not 0 <= trigger['elapsed_s'] <= 2.
                or any(type(trigger.get(k)) not in (int, float) or not 0 <= trigger[k] <= .5
                       for k in ('header_age_s', 'receipt_age_s'))):
            raise ValueError('native fresh measured-motion trigger missing')
        displacement = [start[7+i] - trigger['positions'][7+i] for i in range(2)]
        if (trigger.get('start_fingers') != start[-2:] or trigger.get('displacement_m') != displacement
                or any(d < PROBE_SPEC['minimum_motion_m'] for d in displacement)):
            raise ValueError('native trigger did not bind both moving fingers to command start')
        if (result.get('action_status') != record['terminal_status']
                or type(result.get('action_status')) is not int
                or result.get('error_code') != record['terminal_error_code']
                or type(result.get('error_code')) is not int or result.get('success') is not False
                or result.get('action_failure_promoted') is not False):
            raise ValueError('native canceled action was promoted, retried or not bound to terminal')
    except (KeyError, ValueError, TypeError, AttributeError, IndexError) as error:
        errors.append('native canceled command evidence: ' + str(error))
    return errors


class NativeHandStopObserver:
    """Shares physical gates, but verifies native raw events rather than invented Python commands."""
    def __init__(self):
        self.audit, self.native, self.report = HandStopFeedback(), None, None

    def on_result(self, native, now):
        if self.native is not None or not isinstance(native, dict) or native.get('final_state') not in ('SUCCESS', 'FAILED'):
            return
        self.native = deepcopy(native)
        events = native.get('execution_events', [])
        commands = [e for e in events if isinstance(e, dict) and e.get('event') == 'controller_command'] if isinstance(events, list) else []
        # Only bind the original UUID/start/reason into the shared sampling core.
        # Native waveform/audit/failure grading remains on the unmodified native evidence.
        self.audit.on_result(dict(final_state=native['final_state'], failure_reason=native.get('failure_reason'),
                                 gripper_command_history=commands,
                                 shared_hand_cancellations=native.get('controller_cancellations')), now)

    def on_joint(self, message, now, ros_now_s):
        if self.report is None:
            self.audit.on_joint(message, now, ros_now_s)

    def tick(self, now):
        if self.report is None and self.audit.ready(now):
            self.report = self.finish(now)
        return self.report

    def finish(self, now):
        if self.report is not None:
            return self.report
        report = self.audit.result(now)
        report['observer_source'] = 'native_ros_read_only'
        report['probe_errors'] = probe_errors(self.native)
        report['errors'] = stop_errors(report)
        report['final_state'] = 'FAILED' if report['errors'] else 'SUCCESS'
        return report


def capture_errors(native, stop, physical):
    errors = probe_errors(native) + stop_errors(stop)
    try:
        record = native['controller_cancellations'][0]
        commands = [e for e in native['execution_events'] if e.get('event') == 'controller_command']
        if (stop['observer_source'] != 'native_ros_read_only' or stop['pipeline_state'] != native['final_state']
                or stop['failure_reason'] != native['failure_reason']
                or stop['command_start_fingers'] != commands[0]['points'][0]['positions']
                or stop['cancellation_goal_uuid'] != record['goal_uuid']
                or stop['probe_errors'] != probe_errors(native)
                or stop['errors'] != stop_errors(stop)
                or stop['final_state'] != ('FAILED' if stop['errors'] else 'SUCCESS')):
            errors.append('native independent stop evidence not bound to original terminal')
    except (KeyError, TypeError, IndexError, AttributeError):
        errors.append('native cancellation or independent stop binding missing')
    if (not isinstance(physical, dict) or physical.get('final_state') != 'FAILED'
            or physical.get('pipeline_state') != 'FAILED'
            or physical.get('reason') != 'pick pipeline failed: ' + REASON):
        errors.append('original physical task failure was missing or promoted')
    return errors
