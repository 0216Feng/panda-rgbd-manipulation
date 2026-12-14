"""Nominal finger goals/order are shared; controller and recovery differences remain."""

from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import sys

import pytest

from panda_manipulation.shared_hand_policy import (
    POLICY, GOALS_M, native_parameters, native_readback_errors, python_readback_errors, validate_goals,
)
from test_virtual_gripper_state import method


def test_explicit_goals_and_legacy_are_not_interchangeable():
    validate_goals(POLICY, .035, .024)
    validate_goals('legacy', .04, .022)
    assert native_parameters() == dict(gripper_command_policy=POLICY, shared_hand_goal_positions=list(GOALS_M))


@pytest.mark.parametrize('policy,opened,closed', [
    ('unknown', .035, .024), (POLICY, .04, .024), (POLICY, .035, .022),
    (POLICY, True, .024), (POLICY, .035, False), (POLICY, float('nan'), .024),
    (POLICY, .035, float('inf')), (POLICY, '0.035', .024),
])
def test_different_or_invalid_goals_fail_closed(policy, opened, closed):
    with pytest.raises(ValueError):
        validate_goals(policy, opened, closed)


@pytest.mark.parametrize('policy', ['legacy', POLICY])
def test_actual_release_callback_preserves_legacy_and_uses_one_shared_open(policy):
    calls = []
    node = NS(gripper_command_policy=policy, latest_physical_target_pose='observed',
              gripper_open_position=.035, gripper_release_position=.028,
              after_release_gripper_open='direct_callback', after_gripper_release_stage='staged_callback',
              run_gripper_step=lambda *args: calls.append(args))
    function = method('finish_success')
    function.__globals__['SHARED_HAND_POLICY'] = POLICY
    function(node)
    assert node.release_reference_target_pose == 'observed'
    assert node.tactile_release_verified is False and node.tactile_release_retry_count == 0
    assert calls == ([('gripper_open', .035, 'place_pose', 'direct_callback')] if policy == POLICY else
                     [('gripper_release', .028, 'place_pose', 'staged_callback')])


def native_result():
    return dict(gripper_command_policy=POLICY, gripper_goal_positions_m=list(GOALS_M),
                execution_performed=True, execution_events=[
                    dict(event='controller_command', stage=stage,
                         joint_names=['panda_finger_joint1', 'panda_finger_joint2'],
                         points=[dict(positions=[.04, .04]), dict(positions=[target, target])])
                    for stage, target in zip(('open gripper', 'close gripper', 'release gripper'), GOALS_M)])


@pytest.mark.parametrize('executed', [False, True])
def test_native_goals_and_real_commands_are_checked_separately(executed):
    result = native_result()
    result['execution_performed'] = executed
    if not executed:
        result['execution_events'] = []
    assert native_readback_errors(result) == []


@pytest.mark.parametrize('change', [
    'policy', 'goals', 'bool', 'nan', 'missing', 'reordered', 'duplicate',
    'joint', 'empty_points', 'wrong_endpoint', 'asymmetric_endpoint', 'nonfinite_endpoint',
])
def test_native_report_cannot_hide_different_or_missing_commands(change):
    result = native_result()
    if change == 'policy':
        result['gripper_command_policy'] = 'legacy'
    elif change == 'goals':
        result['gripper_goal_positions_m'][0] = .04
    elif change == 'bool':
        result['gripper_goal_positions_m'][0] = True
    elif change == 'nan':
        result['gripper_goal_positions_m'][0] = float('nan')
    elif change == 'missing':
        result['execution_events'].pop()
    elif change == 'reordered':
        result['execution_events'].reverse()
    elif change == 'duplicate':
        result['execution_events'].append(deepcopy(result['execution_events'][0]))
    elif change == 'joint':
        result['execution_events'][0]['joint_names'] = ['panda_finger_joint1']
    elif change == 'empty_points':
        result['execution_events'][0]['points'] = []
    else:
        endpoint = result['execution_events'][0]['points'][-1]['positions']
        endpoint[0] = float('inf') if change == 'nonfinite_endpoint' else .04
        if change == 'wrong_endpoint':
            endpoint[1] = .04
    assert native_readback_errors(result)


def test_actual_python_hand_goal_telemetry_is_the_sent_command():
    sent = []
    def point():
        return NS(positions=[], time_from_start=None)
    def goal():
        return NS(trajectory=NS(joint_names=[], points=[]), goal_time_tolerance=NS(sec=0, nanosec=0))
    function = method('run_gripper_trajectory_step')
    function.__globals__.update(JointTrajectoryPoint=point, Duration=lambda **kwargs: NS(**kwargs),
                               FollowJointTrajectory=NS(Goal=goal))
    node = NS(latest_joint_state=NS(name=['panda_finger_joint1', 'panda_finger_joint2'], position=[.035, .034]),
              gripper_motion_duration_s=2., gripper_command_policy=POLICY, gripper_command_history=[],
              gripper_action_name='/panda_hand_controller/follow_joint_trajectory',
              get_logger=lambda: NS(info=lambda *_: None),
              gripper_trajectory_client=NS(send_goal_async=lambda value: (
                  sent.append(value) or NS(add_done_callback=lambda callback: None))))
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: None)
    assert len(sent) == len(node.gripper_command_history) == 1
    assert node.gripper_command_history[0] == dict(
        stage='gripper_closed', action=node.gripper_action_name, policy=POLICY,
        joint_names=['panda_finger_joint1', 'panda_finger_joint2'],
        points=[dict(positions=[.035, .034], time_from_start_s=.1),
                dict(positions=[.024, .024], time_from_start_s=2.)], goal_time_tolerance_s=0.)
    assert sent[0].trajectory.points[-1].positions == [.024, .024]


@pytest.mark.parametrize('execution_policy',['shared_hand_execution_v1','shared_hand_effort_execution_v2'])
def test_strict_execution_variants_route_to_the_owned_hand_path(execution_policy):
    calls=[];continuation=lambda:None
    node=NS(gripper_execution_policy=execution_policy,
        run_shared_hand_trajectory_step=lambda *args:calls.append(args))
    method('run_gripper_trajectory_step')(node,'gripper_closed',.024,'grasp_pose',continuation)
    assert calls==[('gripper_closed',.024,'grasp_pose',continuation)]


def test_opt_in_mtc_runner_passes_both_shared_policies_without_changing_legacy_command():
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    from run_mtc_gazebo_smoke import launch_command
    legacy = launch_command(Path('capture'))
    command = launch_command(Path('capture'), candidate_policy='shared_palm_v1', hand_policy=POLICY)
    assert command == legacy + ['grasp_candidate_policy:=shared_palm_v1', f'gripper_command_policy:={POLICY}']


def python_result():
    return dict(gripper_command_policy=POLICY, gripper_open_position=.035, gripper_closed_position=.024,
                gripper_command_history=[
                    dict(stage=stage, policy=POLICY, action='/panda_hand_controller/follow_joint_trajectory',
                         joint_names=['panda_finger_joint1', 'panda_finger_joint2'],
                         points=[dict(positions=[.035, .035], time_from_start_s=.1),
                                 dict(positions=[target, target], time_from_start_s=2.)])
                    for stage, target in zip(('gripper_open', 'gripper_closed', 'gripper_open'), GOALS_M)])


@pytest.mark.parametrize('damage',[None,'task_policy','command_policy','positive_start','late_end'])
def test_zero_time_reference_is_admitted_only_for_explicit_effort_task_and_commands(damage):
    from panda_manipulation.hand_effort_runtime import POLICY as EFFORT_EXECUTION
    result=python_result();result['gripper_execution_policy']=EFFORT_EXECUTION
    for command in result['gripper_command_history']:
        command['execution_policy']=EFFORT_EXECUTION
        command['points'][0]['time_from_start_s']=0.
    if damage=='task_policy':result['gripper_execution_policy']='shared_hand_execution_v1'
    elif damage=='command_policy':result['gripper_command_history'][0]['execution_policy']='shared_hand_execution_v1'
    elif damage=='positive_start':result['gripper_command_history'][0]['points'][0]['time_from_start_s']=.1
    elif damage=='late_end':result['gripper_command_history'][0]['points'][-1]['time_from_start_s']=2.1
    assert bool(python_readback_errors(result)) is (damage is not None)


def test_python_readback_keeps_bounded_retries_visible_without_claiming_matched_recovery():
    result = python_result()
    assert python_readback_errors(result) == []
    result['gripper_command_history'].insert(2, deepcopy(result['gripper_command_history'][1]))
    assert python_readback_errors(result) == []
    assert len(result['gripper_command_history']) == 4


@pytest.mark.parametrize('change', [
    'missing', 'policy', 'staged_release', 'ordering', 'action', 'joint', 'point_count',
    'position', 'bool', 'nan', 'target', 'time',
])
def test_python_hand_command_tampering_fails(change):
    result = python_result()
    command = result['gripper_command_history'][0]
    if change == 'missing':
        result['gripper_command_history'] = []
    elif change == 'policy':
        result['gripper_command_policy'] = 'legacy'
    elif change == 'staged_release':
        command['stage'] = 'gripper_release'
    elif change == 'ordering':
        result['gripper_command_history'].pop(1)
    elif change == 'action':
        command['action'] = '/other/action'
    elif change == 'joint':
        command['joint_names'].pop()
    elif change == 'point_count':
        command['points'].pop()
    elif change == 'target':
        command['points'][-1]['positions'] = [.04, .04]
    elif change == 'time':
        command['points'][-1]['time_from_start_s'] = 0.
    else:
        command['points'][0]['positions'][0] = {'position': -.01, 'bool': True, 'nan': float('nan')}[change]
    assert python_readback_errors(result)


@pytest.mark.parametrize('kwargs', [
    dict(grasp_candidate_policy='unknown'), dict(gripper_command_policy='unknown'),
    dict(grasp_candidate_policy='shared_palm_v1'),
    dict(grasp_candidate_policy='shared_palm_v1', loaded_path_precheck=True, grasp_pitch_offset_deg=-20),
    dict(gripper_command_policy=POLICY),
])
def test_python_trial_rejects_incompatible_policy_before_process_start(kwargs, tmp_path):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    from run_gazebo_physics_benchmark import run_trial
    with pytest.raises(ValueError):
        run_trial(1, 300, tmp_path, **kwargs)
