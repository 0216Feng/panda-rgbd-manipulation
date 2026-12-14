from copy import deepcopy
from types import SimpleNamespace

import pytest

from panda_manipulation.execution_profiles import readback_errors as formal_errors
from panda_manipulation.grasp_selection_bias import NOT_EVALUATED
from panda_manipulation.ordered_lazy_pregrasp import POLICY, READY_SEQUENCE, readback_errors, ready_sequence
from panda_manipulation.ordered_lazy_pregrasp import prior_selection, restrict_to_prior
from panda_manipulation.shared_grasp_candidates import object_frame_candidates
from panda_manipulation.shared_numeric_limits import PREGRASP_PROBE_POLICY, pregrasp_readback_errors
from test_grip_compare_prior import fixture as prior_fixture
from test_shared_payload_contact import scene


def event(sequence, phase):
    current = scene(phase)
    return dict(sequence=sequence, phase=phase, expected=current,
                observed=deepcopy(current), apply_acknowledged=True, errors=[])


def task():
    ids = [row[0] for row in object_frame_candidates()]
    scenes = [event(1, 'READY_WORLD'), event(2, 'APPROACH_WORLD'),
              event(3, 'READY_WORLD'), event(4, 'APPROACH_WORLD'), event(5, 'READY_WORLD')]
    calls = [dict(pregrasp_probe=dict(round=1, candidate_id=ids[i]), **{READY_SEQUENCE: seq})
             for i, seq in enumerate((1, 3))]
    rows = [dict(candidate_id=identifier, feasible=False, evaluation=NOT_EVALUATED)
            for identifier in ids]
    rows[0] = dict(candidate_id=ids[0], feasible=False, preclose_approach_check=dict(private_prediction_sequence=1))
    rows[1] = dict(candidate_id=ids[1], feasible=True, preclose_approach_check=dict(private_prediction_sequence=2))
    return dict(enable_lazy_pregrasp=True, enable_neutral_pre_place=True, final_state='SUCCESS',
                numeric_planning_calls=calls, grasp_candidate_prevalidation_results=rows,
                payload_contact_events=scenes, private_prediction_events=[
                    dict(source_phase='APPROACH_WORLD', source_scene_event_sequence=s,
                         source_expected=scenes[s-1]['expected']) for s in (2, 4)],
                first_complete_suffix_stop=dict(policy=POLICY, inventory=ids, candidate_id=ids[1],
                                               completed_index=1, not_evaluated=ids[2:]))


@pytest.mark.parametrize('damage', [None, 'probe_order', 'unprobed_dispatch', 'wrong_phase', 'source', 'late_suffix',
                                   'skip_labels', 'owner', 'missing_stop', 'ready_rollback'])
def test_audit_binds_ordered_prefix_to_verified_contact_phases(damage):
    value = task()
    calls = value['numeric_planning_calls']
    if damage == 'probe_order':
        calls.reverse()
    elif damage == 'unprobed_dispatch':
        calls.append(dict(pregrasp_probe=dict(round=1, candidate_id=value['first_complete_suffix_stop']['inventory'][2]),
                          **{READY_SEQUENCE: 5}))
    elif damage == 'wrong_phase':
        calls[1][READY_SEQUENCE] = 2
    elif damage == 'source':
        value['payload_contact_events'][0]['apply_acknowledged'] = False
    elif damage == 'late_suffix':
        value['private_prediction_events'][0]['source_scene_event_sequence'] = 4
    elif damage == 'skip_labels':
        value['grasp_candidate_prevalidation_results'][-1].pop('evaluation')
    elif damage == 'owner':
        value['private_prediction_events'][1]['source_expected'] = {}
    elif damage == 'missing_stop':
        value['first_complete_suffix_stop'] = None
    elif damage == 'ready_rollback':
        calls[0][READY_SEQUENCE], calls[1][READY_SEQUENCE] = 3, 1
    assert bool(readback_errors(value, True)) is (damage is not None)
    assert 'ordered lazy pre-grasp' in formal_errors({}, value, 'python')[0]


def test_budget_refusal_retains_only_the_dispatched_prefix():
    value = task()
    value['final_state'] = 'FAILED'
    value['first_complete_suffix_stop'] = None
    value['grasp_candidate_prevalidation_results'] = value['grasp_candidate_prevalidation_results'][:1]
    assert readback_errors(value, True) == []
    assert readback_errors({}, False) == []


def test_live_probe_rejects_a_pending_or_unmatched_ready_scene():
    current = event(1, 'READY_WORLD')
    session = SimpleNamespace(busy=False, phase='READY_WORLD', events=[current], expected=current['expected'])
    assert ready_sequence(session) == 1
    session.busy = True
    with pytest.raises(ValueError, match='settled'):
        ready_sequence(session)
    session.busy = False
    session.expected = {}
    with pytest.raises(ValueError, match='ownership'):
        ready_sequence(session)


def test_fixed_seed_limits_the_queue_only_after_live_pose_admission():
    candidate, prior = prior_fixture()
    queue = [(yaw, candidate if identifier == candidate['candidate_id'] else dict(candidate_id=identifier))
             for identifier, yaw, *_ in object_frame_candidates()]
    selected, receipt = restrict_to_prior(queue, prior)
    assert [row[1] for row in selected] == [candidate]
    assert len(queue) == 24 and len(receipt['not_probed']) == 23
    assert candidate['candidate_id'] not in receipt['not_probed']
    with pytest.raises(ValueError, match='unmodified shared candidate inventory'):
        restrict_to_prior(queue[1:], prior)
    candidate['grasp_pose']['position']['y'] += .003
    assert receipt['grasp_pose']['position']['y'] == 0.
    with pytest.raises(ValueError, match='pose envelope'):
        restrict_to_prior(queue, prior)


@pytest.mark.parametrize('fault', [None, 'other_probe', 'missing_receipt', 'hidden_skip', 'drift',
                                   'reverse_mismatch', 'no_prefix', 'disabled', 'second_probe'])
def test_fixed_seed_keeps_scene_and_probe_guards_and_cannot_qualify(fault):
    candidate, prior = prior_fixture()
    value = task()
    key = candidate['candidate_id']
    value.update(grip_compare_seed_only=True, grip_compare_ik_prior=prior, grip_compare_prefix={'fixture': True},
                 grip_compare_candidate_admission=prior_selection(prior, candidate),
                 pregrasp_probe_policy=PREGRASP_PROBE_POLICY,
                 open_reverse_branch_audits=[dict(candidate=deepcopy(candidate))])
    value['numeric_planning_calls'] = [dict(pregrasp_probe=dict(round=1, candidate_id=key),
        context='arm_move_group', effective_timeout_s=1., **{READY_SEQUENCE: 1})]
    value['grasp_candidate_prevalidation_results'] = [dict(candidate_id=key, feasible=True,
        preclose_approach_check=dict(private_prediction_sequence=1))]
    value['first_complete_suffix_stop'] = dict(policy=POLICY, inventory=[key], candidate_id=key,
                                              completed_index=0, not_evaluated=[])
    receipt = value['grip_compare_candidate_admission']
    if fault == 'other_probe':
        value['numeric_planning_calls'][0]['pregrasp_probe']['candidate_id'] = receipt['not_probed'][0]
    if fault == 'missing_receipt':
        del value['grip_compare_candidate_admission']
    if fault == 'hidden_skip':
        receipt['not_probed'].pop()
    if fault == 'drift':
        receipt['grasp_pose']['position']['x'] += .003
    if fault == 'reverse_mismatch':
        value['open_reverse_branch_audits'][0]['candidate']['grasp_pose']['position']['x'] += .001
    if fault == 'no_prefix':
        value['grip_compare_prefix'] = None
    if fault == 'disabled':
        value['grip_compare_seed_only'] = False
    if fault == 'second_probe':
        value['numeric_planning_calls'].append(deepcopy(value['numeric_planning_calls'][0]))
    assert bool(readback_errors(value, True)) is (fault is not None)
    assert bool(pregrasp_readback_errors(value, PREGRASP_PROBE_POLICY)) is (fault is not None)
    assert 'grip comparison' in formal_errors({}, value, 'python')[0]
