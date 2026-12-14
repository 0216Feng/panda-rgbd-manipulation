"""Explicit hand goals and release ordering, not equivalent controller dynamics."""

from math import isfinite


POLICY = 'shared_hand_goals_v1'
GOALS_M = (0.035, 0.024, 0.035)


def validate_goals(policy, open_position, closed_position):
    if policy == 'legacy':
        return
    if policy != POLICY or any(type(value) not in (int, float) or not isfinite(value)
                               for value in (open_position, closed_position)):
        raise ValueError('unsupported or nonfinite hand goal policy')
    if (open_position, closed_position) != GOALS_M[:2]:
        raise ValueError('shared hand goals require 0.035 m open and 0.024 m closed')


def native_parameters():
    return {'gripper_command_policy': POLICY, 'shared_hand_goal_positions': list(GOALS_M)}


def native_readback_errors(result):
    values = result.get('gripper_goal_positions_m')
    if (result.get('gripper_command_policy') != POLICY or not isinstance(values, list) or len(values) != 3 or
            any(type(value) not in (int, float) or not isfinite(value) for value in values) or
            tuple(values) != GOALS_M):
        return ['native shared hand goals differ from the declared input']
    if result.get('execution_performed') is True:
        from .native_lift_probe import hand_stages
        stages = hand_stages(result)
        commands = [event for event in result.get('execution_events', [])
                    if isinstance(event, dict) and event.get('event') == 'controller_command' and
                    event.get('stage') in stages]
        if [event['stage'] for event in commands] != stages:
            return ['native shared hand command ordering is incomplete']
        for event, target in zip(commands, GOALS_M):
            points = event.get('points')
            if (event.get('joint_names') != ['panda_finger_joint1', 'panda_finger_joint2'] or
                    not isinstance(points, list) or len(points) < 2 or not isinstance(points[-1], dict)):
                return ['native shared hand physical command is malformed']
            positions = points[-1].get('positions')
            if (not isinstance(positions, list) or len(positions) != 2 or
                    any(type(value) not in (int, float) or not isfinite(value) or abs(value - target) > 1e-6
                        for value in positions)):
                return ['native shared hand command endpoint differs from its declared goal']
    return []


def python_readback_errors(result):
    try:
        validate_goals(result['gripper_command_policy'], result['gripper_open_position'], result['gripper_closed_position'])
        if result['gripper_command_policy'] != POLICY:
            raise ValueError('shared hand policy readback missing')
        commands = result['gripper_command_history']
        recovery = result.get('payload_recovery_policy', 'none') != 'none'
        if recovery:
            from .shared_hand_execution import recovery_stages
            if [entry['stage'] for entry in commands] != recovery_stages(result):
                raise ValueError('declared nominal/recovery hand ordering differs')
        stages = [entry['stage'] for entry in commands]
        if not stages or stages[0] != 'gripper_open' or stages[-1] != 'gripper_open' or 'gripper_closed' not in stages:
            raise ValueError('open/close/release ordering missing')
        for entry in commands:
            allowed = ('gripper_open', 'gripper_closed', 'gripper_recovery_open') if recovery else ('gripper_open', 'gripper_closed')
            if entry['stage'] not in allowed or entry['policy'] != POLICY:
                raise ValueError('undeclared staged release or command policy')
            if (entry['action'] != '/panda_hand_controller/follow_joint_trajectory' or
                    entry['joint_names'] != ['panda_finger_joint1', 'panda_finger_joint2']):
                raise ValueError('physical hand backend differs')
            points = entry['points']
            if len(points) != 2:
                raise ValueError('Python physical hand command shape differs')
            for point in points:
                if (len(point['positions']) != 2 or any(type(value) not in (int, float) or not isfinite(value)
                        or not 0 <= value <= .040001 for value in point['positions']) or
                        type(point['time_from_start_s']) not in (int, float) or not isfinite(point['time_from_start_s'])):
                    raise ValueError('physical hand command is nonfinite or out of bounds')
            target = .024 if entry['stage'] == 'gripper_closed' else .035
            from .hand_effort_runtime import POLICY as EFFORT_EXECUTION
            effort_task=result.get('gripper_execution_policy')==EFFORT_EXECUTION
            effort_command=entry.get('execution_policy')==EFFORT_EXECUTION
            timing_ok=(points[0]['time_from_start_s']==0. and points[-1]['time_from_start_s']==2.) if effort_task and effort_command else (
                not effort_task and not effort_command and 0<points[0]['time_from_start_s']<points[-1]['time_from_start_s'])
            if points[-1]['positions'] != [target, target] or not timing_ok:
                raise ValueError('physical hand endpoint or timing differs')
    except (KeyError, TypeError, AttributeError, ValueError, IndexError) as error:
        return ['Python shared hand evidence: ' + str(error)]
    return []
