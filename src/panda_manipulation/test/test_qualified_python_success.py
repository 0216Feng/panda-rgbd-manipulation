from hashlib import sha256
import json
from pathlib import Path
import sys

import pytest

from panda_manipulation import qualified_python_success as policy
from panda_manipulation import bounded_obstacle_qualification as bounded, regression_scene
from panda_manipulation.authoritative_candidate_clearance import FIELD as AUTHORITY_RECEIPTS
from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE
from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY, ORDERED_EXIT, ORDERED_RGBD_EXIT
from panda_manipulation.reverse_approach_schedule import EVALUATION
from panda_manipulation.terminal_quiescence import ACCEPTED, READY, REQUEST_FILENAME, POLICY as EXIT_POLICY
from test_authoritative_candidate_clearance import evidence as authority_evidence
from test_home_feedback import measured
from test_reverse_approach_schedule import node_and_rows, task as schedule_payload

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from python_execution_lifecycle import verify_qualified_success_path
from run_gazebo_physics_benchmark import merge_perception_validation, run_trial, validation_to_row


SCENE = 'fixed.nominal.01'
COMMIT = 'a'*40


def qualified_config():
    registry = bounded.pad_qualification_registry
    plan = registry.plan(COMMIT, 'fixed', 'qualification', '7'*32)
    binding = registry.source_capture_binding(plan, SCENE)
    snapshot = {'body': {'source_commit': COMMIT, 'acquisition_binding': binding}}
    return {policy.FIELD: policy.POLICY, 'regression_scene': {'scene_id': SCENE},
            'controlled_target_snapshot': snapshot}


@pytest.mark.parametrize('wrong', [None, 'pacing', 'exit', 'budget'])
def test_runtime_policy_requires_exact_contract_and_original_environment(wrong):
    runtime = {regression_scene.PACING_KEY: regression_scene.PACED_055,
               EXIT_RUNTIME_KEY: dict(policy=ORDERED_RGBD_EXIT, bridge_sha256='a'*64)}
    candidate = policy.bind_runtime(runtime, policy.POLICY)
    assert policy.FIELD not in runtime and policy.runtime_policy(runtime) is None
    if wrong == 'pacing':
        candidate.pop(regression_scene.PACING_KEY)
    elif wrong == 'exit':
        candidate[EXIT_RUNTIME_KEY] = dict(policy=ORDERED_EXIT, bridge_sha256='a'*64)
    elif wrong == 'budget':
        candidate[policy.FIELD]['computation_budget_limit_s'] += 1.
    if wrong:
        with pytest.raises(ValueError, match='exact contract'):
            policy.runtime_policy(candidate)
    else:
        assert policy.task_args(candidate, 'python') == [policy.OPTION, policy.POLICY]
        assert policy.task_args(candidate, 'native') == []


def test_qualification_requires_a_full_pick_input_and_refuses_unscoped_launch(tmp_path):
    snapshot = qualified_config()['controlled_target_snapshot']
    policy.require_input(SCENE, snapshot)
    for changed in ('mode', 'policy', 'family'):
        config = qualified_config()
        candidate = config['controlled_target_snapshot']
        candidate['body']['acquisition_binding'][changed] = 'stop'
        with pytest.raises(ValueError, match='sealed full-pick'):
            policy.require_input(SCENE, candidate)
    with pytest.raises(ValueError, match='guarded full pick'):
        run_trial(1, 240., tmp_path, qualified_python_success_path=policy.POLICY)
    assert not list(tmp_path.iterdir())


def qualified_terminal(*, complete):
    node, _, _, _ = node_and_rows()
    if complete:
        node.select_prevalidated_grasp_candidate(finish_forward_schedule=True)
    task = schedule_payload(node)
    schedule = task.pop('reverse_approach_scheduling_diagnostic')
    task[policy.FIELD] = dict(policy=policy.POLICY, schedule=schedule)
    task.update(final_state='SUCCESS' if complete else 'FAILED', execute_trajectories=True,
                visualize_only_execution=False)
    if complete:
        authority = authority_evidence()
        authority[AUTHORITY_RECEIPTS][0]['candidate_id'] = 'middle'
        task.update(authority)
        task.update(grasp_selection_policy=OUTSIDE_SCORE, outside_branch_proposals=True,
                    selected_grasp_candidate_id='middle', grasp_selection_audit=dict(
                        policy=OUTSIDE_SCORE, eligible_candidates=[dict(candidate_id='middle', geometric_score=1.)],
                        selected_candidate_id='middle'))
    return task


@pytest.mark.parametrize('unexpected', [None, 'success', 'arm', 'hand', 'selection'])
def test_partial_schedule_is_evidence_only_for_an_uncommanded_failure(unexpected):
    task = qualified_terminal(complete=False)
    if unexpected == 'success':
        task['final_state'] = 'SUCCESS'
    elif unexpected == 'arm':
        task['arm_action_deadline_events'] = [{'transport_attempted': True}]
    elif unexpected == 'hand':
        task['gripper_command_history'] = [{}]
    elif unexpected == 'selection':
        task['selected_grasp_candidate_id'] = 'middle'
    if unexpected:
        with pytest.raises(ValueError, match='motion or success'):
            policy.schedule_receipt(task)
    else:
        assert policy.schedule_receipt(task) is None


def test_untagged_reverse_recovery_or_replaced_ranking_cannot_qualify():
    task = qualified_terminal(complete=True)
    assert policy.schedule_receipt(task)['forward_eligible_ids'] == ['middle']
    authority = task.pop(AUTHORITY_RECEIPTS)
    with pytest.raises(ValueError, match='lacks bounded authoritative candidate clearance evidence'):
        policy.schedule_receipt(task)
    task[AUTHORITY_RECEIPTS] = authority
    row=task['grasp_candidate_prevalidation_results'][0]
    tag=row.pop(EVALUATION)
    with pytest.raises(ValueError, match='untracked reverse'):
        policy.schedule_receipt(task)
    row[EVALUATION]=tag
    task['selected_grasp_candidate_id']='first'
    with pytest.raises(ValueError, match='original ranking'):
        policy.schedule_receipt(task)


def capture(tmp_path, *, late_home=False, extra_request=False):
    config=qualified_config()
    task=qualified_terminal(complete=True)
    home=measured().result(11.)
    measured_pose=dict(final_state='SUCCESS', pipeline_state='SUCCESS', initial_pose=[.5,0.,.76], max_z=.88,
                       lift_delta_m=.12, place_error_m=.002, final_pose=[.5,-.3,.76], final_tilt_deg=.2)
    perception=dict(final_state='SUCCESS', mean_error_m=.003, max_error_m=.005, samples=10)
    row=validation_to_row(1,merge_perception_validation(measured_pose,perception,'rgbd'),20.)
    row['home_feedback']=None if late_home else home
    if late_home:
        row['final_state']='FAILED'
    payload=json.dumps(task,allow_nan=False)
    digest=sha256(payload.encode()).hexdigest()
    label='pick_plan_pipeline-22'
    task_prefix=f'[{label}] [INFO] [11.0] [gazebo_pick_pipeline]: '
    log=[f'[INFO] [{label}]: process started with pid [77]',task_prefix+payload,
         task_prefix+READY+digest,
         '[INFO] [gazebo_pick_validator-23]: process started with pid [78]',
         '[INFO] [aruco_perception_validator-24]: process started with pid [79]',
         '[INFO] [home_feedback_observer-26]: process started with pid [80]',
         '[gazebo_pick_validator-23] [INFO] [11.5] [gazebo_pick_validator]: '+json.dumps(measured_pose),
         '[aruco_perception_validator-24] [INFO] [11.5] [gazebo_rgbd_perception_validator]: '+json.dumps(perception)]
    home_line='[home_feedback_observer-26] [INFO] [11.9] [home_feedback_observer]: Home feedback: '+json.dumps(home)
    log.extend([policy.OBSERVATIONS_END,home_line] if late_home else [home_line,policy.OBSERVATIONS_END])
    requested=not late_home or extra_request
    report=dict(policy=EXIT_POLICY, requested=requested, verified=requested, sdk_stop_started_monotonic_s=12.7)
    if requested:
        request=json.dumps(dict(policy=EXIT_POLICY,terminal_sha256=digest)).encode()
        (tmp_path/REQUEST_FILENAME).write_bytes(request)
        ack=task_prefix+ACCEPTED+digest
        clean=f'[INFO] [{label}]: process has finished cleanly [pid 77]'
        log.extend([ack,clean])
        report.update(identity=dict(label=label,pid=77,terminal_sha256=digest),request_file=REQUEST_FILENAME,
                      request_sha256=sha256(request).hexdigest(),requested_monotonic_s=12.,
                      acknowledged_monotonic_s=12.1,exit_observed_monotonic_s=12.5,
                      acknowledgement=ack,terminal=clean)
    else:
        report['error']='independent successful terminal observers not verified'
    return config,task,row,dict(terminal_quiescence=report),dict(terminal_quiescence_verified=requested),'\n'.join(log)+'\n'


@pytest.mark.parametrize('defect',[None,'late_home','request_on_late_home','foreign_home','wrong_metrics','no_boundary','unregistered'])
def test_request_is_replayed_from_independent_observers_before_cleanup(tmp_path,defect):
    config,task,row,cleanup,health,log=capture(tmp_path,
        late_home=defect in ('late_home','request_on_late_home'),extra_request=defect=='request_on_late_home')
    expected=policy.POLICY
    if defect=='wrong_metrics':
        row['lift_delta_m']+=.001
    elif defect=='foreign_home':
        log=log.replace('[home_feedback_observer-26] [INFO]', '[home_feedback_observer-27] [INFO]')
    elif defect=='no_boundary':
        log=log.replace(policy.OBSERVATIONS_END,'')
    elif defect=='unregistered':
        expected=None
    args=(tmp_path,config,task,row,cleanup,health,log)
    if defect in (None,'late_home'):
        verify_qualified_success_path(*args,policy=expected)
    else:
        with pytest.raises(ValueError):
            verify_qualified_success_path(*args,policy=expected)
