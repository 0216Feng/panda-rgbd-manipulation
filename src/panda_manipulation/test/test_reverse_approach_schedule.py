from copy import deepcopy
from math import isfinite
import json
from pathlib import Path
import sys
from types import MethodType, SimpleNamespace as NS

import pytest

from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE
from panda_manipulation.pick_plan_pipeline import grasp_candidate_prevalidation_feasible
from panda_manipulation.preclose_approach import ARM, FINGERS, GOALS_M, SPEC
from panda_manipulation.reverse_approach_schedule import (
    DEFERRED, EVALUATED, EVALUATION, FIELD, POLICY, SKIPPED, ReverseApproachSchedule, readback,
)
from test_placement_precheck import method


def rejection(identifier):
    return dict(candidate_id=identifier, feasible=False, place_endpoint_valid=True, loaded_path_valid=False,
                approach_rejection_reason='joint-limit margin rejected')


def checked_suffix(row, events):
    def event(phase, mode):
        item = dict(sequence=len(events)+1, phase=phase, mode=mode, executed=False, fraction=1.,
                    request=dict(phase=phase, mode=mode), source_acquisition_report=dict(valid=True),
                    errors=[], source_validation_errors=[], diagnostic_validation_errors=[],
                    goal_clearance_validation_errors=[])
        events.append(item)
        return item

    names = list(ARM + FINGERS)
    positions = [0.]*7 + [GOALS_M[0]]*2
    approach = event('READY_WORLD', 1)
    approach['request'].update(waypoints=[{}, {}], start_state=dict(
        is_diff=True, attached_collision_objects=[], multi_dof_joint_state=dict(joint_names=[]),
        joint_state=dict(name=names, position=positions)))
    checks = []
    for stage, phase, mode in (
        ('lift', 'ATTACHED_LIFT', 1), ('transfer', 'ATTACHED_TRANSFER', 1),
        *((f'descent_{i}', 'ATTACHED_DESCENT', 1) for i in range(1, 7)),
        ('release_state', None, None), ('retreat', 'RELEASED_CLEARANCE', 2),
        ('home', 'FINISHED_WORLD', 2),
    ):
        check = dict(stage=stage, success=True, executed=False)
        if phase is not None:
            check['private_prediction_sequence'] = event(phase, mode)['sequence']
        checks.append(check)
    row.update(feasible=True, score=1., preclose_approach_valid=True, place_endpoint_valid=True,
               loaded_path_valid=True, minimum_obstacle_clearance_m=.04, scene_clearance_available=True,
               loaded_path_checks=checks, preclose_approach_check=dict(
                   SPEC, executed=False, success=True, fraction=1., private_prediction_sequence=approach['sequence'],
                   endpoint_joint_names=names, endpoint_joint_positions=positions,
                   trajectory_end_names=list(ARM), trajectory_end_positions=positions[:7]))
    return row


def task(node):
    schedule = node.reverse_approach_schedule
    return {FIELD: schedule.report(), 'outside_branch_receipt': {'candidate_ids': schedule.inventory},
            'private_prediction_events': node.private_prediction_events,
            'grasp_candidate_prevalidation_results': node.grasp_candidate_prevalidation_results,
            'grasp_candidate_min_obstacle_clearance_m': node.grasp_candidate_min_obstacle_clearance_m}


def node_and_rows():
    ids = ['first', 'middle', 'last']
    rows = [rejection(identifier) for identifier in ids]
    events = []
    checked_suffix(rows[1], events)
    schedule = ReverseApproachSchedule(ids)
    schedule.defer(0, ids[0], rows[0])
    schedule.defer(2, ids[2], rows[2])
    failures, restored = [], []
    node = NS(active=True, reverse_approach_schedule=schedule, grasp_selection_policy=OUTSIDE_SCORE,
              grasp_candidate_prevalidation_results=rows, grasp_candidate_min_obstacle_clearance_m=.02,
              private_prediction_events=events, get_parameter=lambda _: NS(value=True),
              finish_failed=failures.append, restore_grasp_candidate_prevalidation=lambda: restored.append(True),
              grasp_candidate_cartesian_prevalidation=[
                  (0., dict(candidate_id=identifier), row, None) for identifier, row in zip(ids, rows, strict=True)],
              grasp_candidate_prevalidation_start_state=object())
    for name in ('select_prevalidated_grasp_candidate', 'complete_grasp_cartesian_candidate',
                 'continue_deferred_reverse_approaches'):
        setattr(node, name, MethodType(method(name), node))
    return node, rows, failures, restored


def test_full_forward_inventory_precedes_skip_and_original_score_selection():
    node, rows, failures, restored = node_and_rows()
    node.probe_grasp_reverse_approach = lambda *args: pytest.fail('reverse probe sent despite complete suffix')
    node.select_prevalidated_grasp_candidate(finish_forward_schedule=True)
    audit = readback(task(node))
    assert audit['forward_eligible_ids'] == ['middle']
    assert audit['deferred_ids'] == ['first', 'last'] and audit['evaluated_reverse_ids'] == []
    assert all(row[EVALUATION] == SKIPPED and row['feasible'] is False for row in (rows[0], rows[2]))
    assert not failures and restored == [True]


@pytest.mark.parametrize('defect', ['partial_approach', 'low_joint_margin', 'low_clearance', 'no_home', 'no_endpoint'])
def test_no_forward_winner_keeps_original_reverse_order_and_forward_recheck(defect):
    node, rows, failures, restored = node_and_rows()
    bad = rows[1]
    if defect == 'partial_approach':
        bad['preclose_approach_check']['fraction'] = .98
    elif defect == 'low_joint_margin':
        bad['feasible'] = grasp_candidate_prevalidation_feasible(1, 1., 1., .007, .01)
    elif defect == 'low_clearance':
        bad['minimum_obstacle_clearance_m'] = .019
    elif defect == 'no_home':
        bad['loaded_path_checks'].pop()
    else:
        bad['place_endpoint_valid'] = False
    calls, connections = [], []

    class Probe:
        def __init__(self, owner, candidate, seed, margin, callback, collect_all=False):
            assert collect_all and owner is node and seed is node.grasp_candidate_prevalidation_start_state
            self.identifier, self.callback = candidate['candidate_id'], callback

        def start(self):
            calls.append(self.identifier)
            self.callback([dict(seed_index=index, executed=False,
                                reverse_valid=self.identifier == 'last' and index == 1) for index in range(3)])

    def connect(candidate, result, branches, index):
        connections.append((candidate['candidate_id'], [branch['seed_index'] for branch in branches], index))
        assert result is rows[2] and result['feasible'] is False
        checked_suffix(result, node.private_prediction_events)
        node.complete_grasp_cartesian_candidate(result)

    node.connect_prevalidated_reverse_branch = connect
    node.probe_grasp_reverse_approach = MethodType(method(
        'probe_grasp_reverse_approach', ReverseApproachProbe=Probe, normalized_joint_limit_margin=object()), node)
    node.select_prevalidated_grasp_candidate(finish_forward_schedule=True)
    audit = readback(task(node))
    assert calls == audit['evaluated_reverse_ids'] == ['first', 'last']
    assert not audit['forward_eligible_ids']
    assert connections == [('last', [1], 0)] and rows[2]['feasible'] is True
    assert rows[0][EVALUATION] == rows[2][EVALUATION] == EVALUATED
    assert node.grasp_candidate_prevalidation_results == rows and len(rows) == 3
    assert not failures and restored == [True]


@pytest.mark.parametrize('schedule_enabled', [False, True])
def test_only_the_initial_reverse_probe_is_deferred_after_original_endpoint_checks(schedule_enabled):
    candidate = dict(candidate_id='one', grasp_pitch_offset_deg=40.)
    result = rejection('one')
    result.pop('place_endpoint_valid')
    result.pop('loaded_path_valid')
    node = NS(grasp_candidate_prevalidation_start_state=NS(), precheck_target_dimensions=[.05]*3,
              group_name='panda_arm', end_effector_link='panda_hand', gripper_closed_position=.024,
              place_object_clearance_m=.008, diagnostic_ik_client='ik', diagnostic_validity_client='validity',
              get_parameter=lambda _: NS(value=True), grasp_candidate_cartesian_prevalidation_index=0)
    if schedule_enabled:
        node.reverse_approach_schedule = ReverseApproachSchedule(['one'])
    calls = []

    def service(client, request, ok, _):
        calls.append(client)
        ok(NS(error_code=NS(val=1), solution=NS()) if client == 'ik' else NS(valid=True, contacts=[]))

    node.call_place_precheck_service = service
    node.complete_grasp_cartesian_candidate = lambda row: calls.append(('completed', row))
    node.probe_grasp_reverse_approach = lambda item, row: calls.append(('reverse', row))
    request = NS(ik_request=NS(robot_state=NS(attached_collision_objects=[])))
    method('precheck_grasp_place_endpoint', isfinite=isfinite, deepcopy=deepcopy,
           placement_precheck_request=lambda *args, **kwargs: request,
           GetStateValidity=NS(Request=NS))(node, candidate, result)
    assert calls[:2] == ['ik', 'validity']
    assert calls[2] == ('completed' if schedule_enabled else 'reverse', result)
    assert result['place_endpoint_valid'] is True and result['loaded_path_valid'] is False
    assert result.get(EVALUATION) == (DEFERRED if schedule_enabled else None)


def test_incomplete_forward_inventory_or_foreign_recovery_cannot_advance():
    node, rows, failures, restored = node_and_rows()
    schedule = node.reverse_approach_schedule
    with pytest.raises(ValueError, match='not fully checked'):
        schedule.finish_forward(rows[:2], rows[1:2])
    schedule.finish_forward(rows, [])
    with pytest.raises(ValueError, match='order differs'):
        schedule.require_next(2, 'last', rows[2])
    with pytest.raises(ValueError, match='identity differs'):
        schedule.require_next(0, 'first', deepcopy(rows[0]))
    with pytest.raises(ValueError, match='seed inventory'):
        schedule.finish_reverse(0, rows[0])
    node.active = False
    node.probe_grasp_reverse_approach = lambda *args: pytest.fail('inactive task invoked reverse recovery')
    node.continue_deferred_reverse_approaches()
    assert not failures and not restored and not schedule.evaluated


def test_readback_refuses_probe_data_in_a_skipped_row():
    node, rows, _, _ = node_and_rows()
    node.select_prevalidated_grasp_candidate(finish_forward_schedule=True)
    rows[0]['reverse_approach_probe'] = [dict(seed_index=0)]
    with pytest.raises(ValueError, match='do not match'):
        readback(task(node))


@pytest.mark.parametrize('owner', ['config', 'task'])
def test_original_acceptance_never_counts_a_diagnostic(tmp_path, owner):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    from run_fixed_regression import grade_capture
    from run_gazebo_physics_benchmark import run_trial

    with pytest.raises(ValueError, match='guarded negative-Y .02'):
        run_trial(1, 240., tmp_path, reverse_approach_scheduling_diagnostic=True)
    assert not list(tmp_path.iterdir())
    binding = {FIELD: POLICY}
    (tmp_path / 'result.json').write_text(json.dumps({'pipeline_result': binding} if owner == 'task' else {}))
    (tmp_path / 'experiment_config.json').write_text(json.dumps(binding if owner == 'config' else {}))
    verdict = grade_capture(tmp_path, 'python', '0'*40, None)
    assert not verdict['passed'] and not verdict['integrity_verified']
    assert any('diagnostic cannot fill qualification or formal slots' in error for error in verdict['errors'])
