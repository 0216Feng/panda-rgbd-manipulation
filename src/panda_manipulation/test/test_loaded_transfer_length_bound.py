from copy import deepcopy

import pytest
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest

from panda_manipulation import loaded_transfer_length_bound as bound, payload_prediction
from panda_manipulation import private_loaded_reverse as loaded
from panda_manipulation.loaded_path_precheck import LoadedPathPrecheck
from panda_manipulation.pick_plan_pipeline import normalized_joint_limit_margin, rank_reverse_joint_branches
from test_nominal_branch_rejection import fixture as nominal_fixture
from test_private_loaded_reverse import fixture as measured_fixture


FAR = [-2.5, 1.5, 2.5, -.3, 2.5, 3., -2.5]


def joint_request(target, start, planner, tolerance):
    joints = [JointConstraint(joint_name=name, position=float(q), tolerance_above=tolerance,
                              tolerance_below=tolerance, weight=1.) for name, q in zip(loaded.ARM, target)]
    return MotionPlanRequest(group_name='panda_arm', start_state=start, planner_id=planner,
                             goal_constraints=[Constraints(joint_constraints=joints)])


@pytest.mark.parametrize('target,expected', [(0., 0.), (.001, 0.), (-.002, 0.), (.5, .498), (-.5, .498)])
def test_distance_to_goal_interval_ignores_fingers_and_joint_order(target, expected):
    names = loaded.FINGERS + loaded.ARM[::-1]
    proof = bound.witness(names, [.02, .024] + [0.] * 7, [target] + [0.] * 6, 4.5)
    assert proof['lower_bound_rad'] == pytest.approx(expected)


def test_strict_limit_with_rounding_guard():
    names = loaded.ARM + loaded.FINGERS
    assert not bound.exceeds(bound.witness(names, [0.] * 9, [4.502] + [0.] * 6, 4.5))
    assert bound.exceeds(bound.witness(names, [0.] * 9, [4.503] + [0.] * 6, 4.5))


@pytest.mark.parametrize('case', ['over_limit', 'possible', 'changed_tolerance', 'expired'])
def test_dispatch_prunes_only_proven_branch_before_prediction(monkeypatch, case):
    node, state, _, _ = measured_fixture(monkeypatch)
    original = deepcopy(state)
    node.grasp_prevalidation_planner_id = lambda: 'RRTConnectkConfigDefault'
    node.make_joint_motion_plan_request = joint_request
    if case == 'changed_tolerance':
        node.make_joint_motion_plan_request = lambda q, s, p, t: joint_request(q, s, p, t + .01)
    if case == 'expired':
        from panda_manipulation.computation_budget import BudgetExceeded
        def expired():
            raise BudgetExceeded('expired fixture budget')
        node.computation_budget.check = expired
    calls = []
    monkeypatch.setattr(payload_prediction, 'call_prediction', lambda *args: calls.append(args))
    outcomes = []
    trial = LoadedPathPrecheck(node, {}, state, lambda *args: outcomes.append(args))
    trial.state = state
    trial.plan('transfer', None, lambda: pytest.fail('unverified continuation'), 4.5,
               joint_target=list(state.joint_state.position[:7]) if case == 'possible' else FAR)
    assert state == original
    if case == 'over_limit':
        assert not calls and not node.failures and outcomes[0][0] is False
        assert bound.FIELD in trial.checks[0] and 'private_prediction_sequence' not in trial.checks[0]
    elif case == 'possible':
        assert len(calls) == 1 and not node.failures and not outcomes
        assert bound.FIELD not in trial.checks[0]
    else:
        assert not calls and node.failures and not outcomes
        assert bound.FIELD not in trial.checks[0]


def test_over_limit_branch_does_not_mask_unverified_source(monkeypatch):
    node, state, _, _ = measured_fixture(monkeypatch)
    node.grasp_prevalidation_planner_id = lambda: 'RRTConnectkConfigDefault'
    node.make_joint_motion_plan_request = joint_request
    node.payload_contact_session.busy = True
    monkeypatch.setattr(payload_prediction, 'call_prediction', lambda *args: pytest.fail('invalid source dispatched'))
    trial = LoadedPathPrecheck(node, {}, state, lambda *args: pytest.fail('invalid source promoted to a typed skip'))
    trial.state = state
    with pytest.raises(ValueError, match='verified source contact phase'):
        trial.plan('transfer', None, lambda: None, 4.5, joint_target=FAR)
    assert bound.FIELD not in trial.checks[0]


def nominal_rejection():
    from moveit_msgs.msg import RobotState

    node, aggregate, candidate = nominal_fixture()
    probe = node.loaded_reverse_probe_audits[0]
    branch = probe['reports'][2]
    margin = normalized_joint_limit_margin(loaded.ARM, FAR)
    branch.update(pre_grasp_joint_positions=FAR[:], joint_limit_margin=margin)
    branch['reverse'].update(joint_positions=[FAR[:], FAR[:]], joint_limit_margin=margin)
    state = RobotState()
    state.joint_state.name = probe['initial_joint_names']
    state.joint_state.position = probe['initial_joint_positions']
    ranked = rank_reverse_joint_branches(state, probe['reports'])
    attempt = aggregate['attempts'][-1]
    attempt['loaded_state_max_joint_delta_rad'] = ranked[-1]['loaded_state_max_joint_delta_rad']
    leaf = dict(stage='transfer', executed=False, success=False, nominal_payload_attached=True)
    leaf[bound.FIELD] = bound.witness(probe['initial_joint_names'], probe['initial_joint_positions'], FAR, 4.5)
    attempt['checks'] = [leaf]
    aggregate['seed_checks'] = deepcopy(probe['reports'])
    node.place_transfer_max_joint_path_length = 4.5
    return node, aggregate, candidate, leaf


@pytest.mark.parametrize('damage', ['none', 'start', 'target', 'value', 'tolerance', 'limit', 'fake_rpc', 'executed', 'seed'])
def test_nominal_skip_requires_exact_owned_start_and_goal(monkeypatch, damage):
    node, report, candidate, leaf = nominal_rejection()
    proof = leaf[bound.FIELD]
    if damage == 'start': proof['start_positions'][0] += .01
    elif damage == 'target': proof['goal_positions'][0] += .01
    elif damage == 'value': proof['lower_bound_rad'] += .01
    elif damage == 'tolerance': proof['goal_tolerance_rad'] = 0.
    elif damage == 'limit': proof['path_limit_rad'] = 3.
    elif damage == 'fake_rpc': leaf['private_prediction_sequence'] = 1
    elif damage == 'executed': leaf['executed'] = True
    elif damage == 'seed': report['attempts'][-1]['seed_index'] = 0
    assert loaded.nominal_branch_geometric_rejection(node, report, candidate) is (damage == 'none')


@pytest.mark.parametrize('scope', ['nominal', 'measured'])
def test_reader_uses_probe_bound_branch_for_each_scope(scope):
    node, report, candidate, leaf = nominal_rejection()
    probes = node.loaded_reverse_probe_audits
    task = dict(place_transfer_max_joint_path_length=4.5)
    measured, executions = [], []
    if scope == 'nominal':
        task['grasp_candidate_prevalidation_results'] = [dict(candidate_id=candidate, loaded_path_checks=[report])]
    else:
        probes[0]['scope'] = 'measured_execution'
        measured = probes[:]
        executions = [dict(branches=[dict(seed_index=2, checks=[leaf], transfer_commanded=False, passed=False)])]
    bound.verify_readback(task, probes, measured, executions)
    leaf[bound.FIELD]['start_positions'][0] += .01
    with pytest.raises(ValueError, match='proven owned rejection'):
        bound.verify_readback(task, probes, measured, executions)
