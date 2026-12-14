"""Isolated attempt-ledger tests; these fixtures are not physical trial results."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
import yaml

import panda_manipulation.native_recovery as recovery
from panda_manipulation.native_lift_probe import readback_errors as probe_errors
from panda_manipulation.payload_recovery import admitted_scene_pose
from test_native_lift_probe import evidence

ROOT = Path(__file__).resolve().parents[3]


def test_source_rpc_transport_is_the_runtime_readonly_rollback_boundary():
    source = (ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    rollback = source.split('planning_scene::PlanningScenePtr rollback_failed_native_probe', 1)[1]
    assert rollback.index('verify_motion_end(expected->getCurrentState())') < rollback.index('acquire_recovery_source(')
    assert rollback.index('acquire_recovery_source(') < rollback.index('payload_prediction_scene(source,')
    assert rollback.index('payload_prediction_scene(source,') < rollback.index('apply_controller_scene(*world)')
    header = (ROOT/'src/panda_manipulation_cpp/include/panda_manipulation_cpp/recovery_source_rpc.hpp').read_text()
    assert 'query->components.components = prediction_source_components()' in header
    assert 'std::chrono::seconds(2)' in header and 'wall > 2.05' in header
    assert 'client->remove_pending_request(response)' in header
    assert 'prediction_source_scene(model, reply->scene)' in header
    assert 'execution_scene_scope(expected), execution_scene_scope(reply->scene)' in header
    assert 'ApplyPlanningScene' not in header and 'FollowJointTrajectory' not in header


@pytest.mark.parametrize('case', ['force8', 'force16'])
def test_received_partial_contexts_verify_without_promoting_failed_capture(case):
    root = ROOT/'artifacts/baselines/native_recovery_continuation_20261005/captures'/case
    capture = json.loads((root/'result.json').read_text())
    checkpoint = json.loads((root/'recovery_checkpoint.json').read_text())
    stationary = json.loads((root/'recovery_stationarity.json').read_text())
    retreat = capture['native_result']['native_recovery_retreat']
    assert capture['final_state'] == 'FAILED'
    assert not recovery.probe_errors(checkpoint, failed=True, pending=True)
    assert not recovery.hand_errors(checkpoint, native=True)
    assert not recovery.preclose_errors(checkpoint)
    assert not recovery.scene_errors(checkpoint)
    assert not recovery.stationarity_errors(stationary, checkpoint)
    assert not recovery.scene_errors(retreat)
    assert recovery.readback_errors(capture['native_result'], checkpoint, stationary, disturbed=True)
    # The old whole-task checker remains strict, rather than implicitly regrading history.
    from panda_manipulation.execution_scene_readback import readback_errors
    assert readback_errors(checkpoint)
    assert readback_errors(retreat)
    invalid = deepcopy(retreat)
    invalid['execution_events'] = [e for e in invalid['execution_events']
                                   if e.get('checkpoint') != 'before_command']
    assert recovery.scene_errors(invalid)


def ledger(monkeypatch):
    # Exercise ledger invariants separately from the already-tested component checkers.
    for name in ('probe_errors', 'hand_errors', 'preclose_errors', 'scene_errors', 'stationarity_errors'):
        monkeypatch.setattr(recovery, name, lambda *args, **kwargs: [])
    original_admission = evidence()
    fresh = deepcopy(original_admission)
    fresh['admitted_monotonic_s'] = 102.
    fresh['released_contacts']['received_monotonic_s'] = 101.99
    for index, sample in enumerate(fresh['samples']):
        sample['received_monotonic_s'] = 101.7+index*.03
    canonical = admitted_scene_pose(fresh)
    monkeypatch.setattr(recovery, 'projected_world_pose', lambda admission: admitted_scene_pose(admission))
    base = dict(native_recovery_original=None, native_recovery_retreat=None,
                collision_model_input_sha256='a'*64, shared_grasp_ids=['fixture'], shared_grasp_pose_values=[1.])
    original = dict(deepcopy(base), failure_reason=recovery.PENDING, execution_scene_readback_count=14,
                    native_recovery_rollback=dict(admission=original_admission),
                    execution_events=[dict(event='controller_command', stage='fixture', native_recovery_attempt=0,
                                           commanded_monotonic_s=100.1)])
    ready = yaml.safe_load(json.loads((ROOT/'artifacts/baselines/native_probe_repair_20261005/force8/result.json').read_text())[
        'native_result']['native_recovery_rollback']['expected_yaml'])
    ready['world']['collision_objects'][0]['pose'] = {k: canonical[k] for k in ('position', 'orientation')}
    raw = yaml.safe_dump(ready)
    guard = dict(event='execution_scene_readback', stage=recovery.RETREAT, checkpoint='before_command',
                 payload_contact_phase='READY_WORLD', expected_yaml=raw, observed_yaml=raw)
    seed = [0.]*7+[.035, .035]
    retreat = dict(deepcopy(base), native_recovery_attempt=1, executed_stage_names=[recovery.RETREAT],
                   stage_names=[recovery.RETREAT], trajectory_validation_passed=True, executed_home_verified=False,
                   controller_stop_unconfirmed=False, controller_cancellations=[], attached_payload_motion_stage_count=0,
                   cartesian_motion_stage_count=1, gripper_motion_stage_count=0, validated_sample_count=10,
                   execution_scene_readback_count=3, execution_events=[guard,
                       dict(event='arm_controller_result', stage=recovery.RETREAT, action_status=4, error_code=1),
                       dict(event='measured_endpoint', stage=recovery.RETREAT, positions=list(seed)),
                       dict(event='controller_command', stage=recovery.RETREAT, native_recovery_attempt=1,
                            commanded_monotonic_s=102.1)])
    refresh_guard = dict(guard, stage='native recovery refresh', checkpoint='after_apply', match=True, errors=[])
    data = dict(deepcopy(base), native_recovery_policy=recovery.POLICY, native_recovery_attempt=1,
                native_recovery_maximum_attempts=1, native_runtime_recovery_completed=True, final_state='SUCCESS',
                native_recovery_original=original, native_recovery_retreat=retreat,
                native_recovery_refresh=dict(admission=fresh, canonical_pose=canonical, projected_pose=canonical,
                                             readback=refresh_guard), native_recovery_stationarity_acknowledged=True,
                target_effective_source='supported_world_recovery_admission', detected_center_verified=False,
                native_preclose_drift=dict(reference=deepcopy(canonical)), measured_joint_positions=seed,
                native_recovery_stopped_at=100.4, native_recovery_planned_at=102.2,
                native_recovery_plan_completed_at=103., execution_scene_readback_count=27,
                total_execution_scene_readback_count=45, execution_events=[dict(event='controller_command',
                    stage='fixture', native_recovery_attempt=1, commanded_monotonic_s=103.1)])
    return data


@pytest.mark.parametrize('damage', [None, 'attempt', 'maximum', 'missing_checkpoint', 'task', 'provenance',
    'merged', 'model', 'candidates', 'retreat_terminal', 'masked', 'seed', 'stopped', 'planned', 'command_attempt',
    'budget', 'reference', 'ack', 'refresh', 'admission'])
def test_recovery_requires_a_bounded_fresh_source_bound_attempt_ledger(monkeypatch, damage):
    data = ledger(monkeypatch)
    checkpoint = deepcopy(data['native_recovery_original'])
    if damage == 'attempt': data['native_recovery_attempt'] = 2
    elif damage == 'maximum': data['native_recovery_maximum_attempts'] = True
    elif damage == 'missing_checkpoint': checkpoint = None
    elif damage == 'task': data['final_state'] = 'FAILED'
    elif damage == 'provenance': data['detected_center_verified'] = True
    elif damage == 'merged': data['native_recovery_retreat']['native_recovery_original'] = {}
    elif damage == 'model': data['collision_model_input_sha256'] = 'b'*64
    elif damage == 'candidates': data['shared_grasp_ids'] = ['different']
    elif damage == 'retreat_terminal': data['native_recovery_retreat']['execution_events'][1]['action_status'] = 6
    elif damage == 'masked': data['native_recovery_retreat']['execution_events'][0]['payload_contact_phase'] = 'APPROACH_WORLD'
    elif damage == 'seed': data['measured_joint_positions'][0] = .002
    elif damage == 'stopped': data['native_recovery_stopped_at'] = 102.
    elif damage == 'planned': data['native_recovery_plan_completed_at'] = 104.
    elif damage == 'command_attempt': data['execution_events'][0]['native_recovery_attempt'] = True
    elif damage == 'budget': data['total_execution_scene_readback_count'] = 44
    elif damage == 'reference': data['native_preclose_drift']['reference']['position']['x'] += .0001
    elif damage == 'ack': data['native_recovery_stationarity_acknowledged'] = False
    elif damage == 'refresh': data['native_recovery_refresh']['readback']['match'] = False
    elif damage == 'admission': data['native_recovery_refresh']['admission']['open_result']['action_status'] = 6
    assert bool(recovery.readback_errors(data, checkpoint, {}, disturbed=True)) is (damage is not None)


def test_normal_opt_in_does_not_fabricate_recovery():
    native = json.loads((ROOT/'artifacts/baselines/native_probe_repair_20261005/normal/result.json').read_text())['native_result']
    native.update(native_recovery_policy=recovery.POLICY, native_recovery_maximum_attempts=1,
                  native_recovery_attempt=0, native_recovery_original=None, native_recovery_retreat=None,
                  native_runtime_recovery_completed=False)
    assert recovery.readback_errors(native) == []
    native['native_recovery_attempt'] = 1
    assert recovery.readback_errors(native)


def test_pending_checkpoint_never_regrades_the_old_failed_trial():
    native = json.loads((ROOT/'artifacts/baselines/native_probe_repair_20261005/force8/result.json').read_text())['native_result']
    assert probe_errors(native, failed=True) == []
    native.update(native_recovery_policy=recovery.POLICY, native_recovery_attempt=0, failure_reason=recovery.PENDING)
    assert probe_errors(native, failed=True)
    assert probe_errors(native, failed=True, pending=True) == []
    native['native_recovery_attempt'] = 1
    assert probe_errors(native, failed=True, pending=True)


def test_stationarity_relay_requires_a_verified_failed_probe_and_fresh_task_creation():
    source = (ROOT/'scripts/run_mtc_gazebo_smoke.py').read_text()
    checkpoint = source[source.index('    def checkpoint(message):'):source.index("    node.create_subscription(String, '/native_recovery_checkpoint'")]
    assert 'isinstance(payload, dict)' in checkpoint
    assert 'not lift_probe_errors(payload, failed=True, pending=True)' in checkpoint
    assert checkpoint.index('lift_probe_errors') < checkpoint.index('recovery_observer.on_result')
    native = (ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    recovery_path = native[native.index('  void execute_native_recovery('):native.index('  void wait_for_active_controllers(')]
    assert recovery_path.index('require(recovery_acknowledged_') < recovery_path.index('retreat.plan(1)')
    assert 'retry.setRobotModel(refreshed->getRobotModel())' in recovery_path
    assert 'reset_recovery_attempt(*refreshed)' in recovery_path
    assert recovery_path.index('retry.plan(1)') < recovery_path.index('execute_solution(*retry.solutions().front()')
