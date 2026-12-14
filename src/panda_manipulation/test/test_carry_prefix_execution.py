from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from rosidl_runtime_py.convert import message_to_ordereddict

from panda_manipulation import arm_action_deadlines as deadlines
from panda_manipulation import carry_prefix_admission as admission
from panda_manipulation import carry_prefix_execution as execute
from panda_manipulation import carry_time_law as law
from panda_manipulation import loaded_transfer_watch as watch
from panda_manipulation.shared_arm_timing import trajectory_digest
from test_carry_prefix_admission import inputs
from test_carry_time_law import fixture as source_trajectory
from test_hand_cancellation import Future, acknowledge
from test_loaded_transfer_watch import evidence


def frozen():
    source = source_trajectory()
    reference, slower, _ = law.build_pair(source)
    fixture = dict(retimed_trajectory_sha256=trajectory_digest(source), geometry_sha256=law.geometry_digest(source),
                   reference_time_law_sha256=trajectory_digest(reference), slower_time_law_sha256=trajectory_digest(slower))
    return fixture, source


@pytest.mark.parametrize('role', execute.ROLES)
def test_direct_goal_matches_frozen_time_law_and_has_no_goal_overrides(role):
    fixture, source = frozen()
    goal = execute.build_goal(role, fixture, source)
    wire = message_to_ordereddict(goal)
    assert trajectory_digest(execute.wire_trajectory(wire)) == fixture[role+'_time_law_sha256']
    wire['goal_time_tolerance']['sec'] = 1
    with pytest.raises(ValueError, match='modified other fields'):
        execute.wire_trajectory(wire)


@pytest.mark.parametrize('damage', ['role', 'source', 'geometry', 'other_role', 'no_fixture', 'no_join'])
def test_no_direct_goal_for_incompatible_role_source_or_pair(damage):
    fixture, source = frozen()
    if damage in ('no_fixture', 'no_join'):
        with pytest.raises(ValueError):
            execute.validate_role('slower', fixture if damage == 'no_join' else None, damage == 'no_fixture')
        return
    role = 'arbitrary' if damage == 'role' else 'reference'
    if damage == 'source':
        source.joint_trajectory.points[1].positions[0] += .1
    if damage == 'geometry':
        fixture['geometry_sha256'] = 'a'*64
    if damage == 'other_role':
        fixture['slower_time_law_sha256'] = 'a'*64
    with pytest.raises(ValueError):
        execute.build_goal(role, fixture, source)


@pytest.mark.parametrize('outcome', ['succeeded', 'drift', 'bad_clock', 'watch_refusal'])
def test_direct_transport_uses_owned_result_and_never_retries(outcome):
    fixture, source = frozen()
    goal = execute.build_goal('slower', fixture, source)
    accept, terminal, cancel = Future(), Future(), Future()
    now = [100.]
    sent, ok, failed, hashes, cancellations = [], [], [], [], []
    node = NS(create_timer=lambda *args, **kw: NS(cancel=lambda: None), destroy_timer=lambda timer: None,
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=0 if outcome == 'bad_clock' else 1)))
    def fresh(_):
        if outcome == 'watch_refusal':
            raise ValueError('stale attachment')
    monitor = NS(record={}, require_dispatch_freshness=fresh, completion_error=lambda: None,
                 tick=lambda: 'loaded transfer watch: drift' if outcome == 'drift' else None)
    client = NS(send_goal_async=lambda wire: sent.append(wire) or accept)
    handle = NS(accepted=True, goal_id=NS(uuid=list(range(16))), get_result_async=lambda: terminal,
                cancel_goal_async=lambda: cancellations.append(True) or cancel)
    op = deadlines.ArmActionExecution(node, client, goal, execute.ACTION, execute.STEP,
        lambda _: None, ok.append, failed.append, None, now=lambda: now[0], transfer_watch=monitor,
        direct_before_send=hashes.append)
    op.start()
    if outcome in ('bad_clock', 'watch_refusal'):
        assert not sent and not hashes and failed and not op.record['direct_goal_attempted']
        return
    assert sent == [goal] and hashes == [fixture['slower_time_law_sha256']]
    assert op.record['direct_goal'] == message_to_ordereddict(sent[0])
    accept.resolve(handle)
    if outcome == 'drift':
        now[0] += .02
        op.tick()
        assert cancellations == [True] and not failed
        acknowledge(cancel, handle.goal_id)
        terminal.resolve(NS(status=5, result=NS(error_code=0)))
        assert failed and not ok and op.record['cancellation']['verified']
    else:
        terminal.resolve(NS(status=4, result=NS(error_code=0)))
        assert ok and not failed and op.record['error_code'] == 0
    assert len(sent) == 1


def terminal_result(monkeypatch):
    fixture, source = frozen()
    scene, anchor, identity = inputs(monkeypatch)
    fixture.update(scene)
    anchor['captured_monotonic_s'] = 1.99
    task = evidence(False)
    goal = execute.build_goal('reference', fixture, source)
    record, = task['arm_action_deadline_events']
    record.update(stage=execute.STEP, action=execute.ACTION, policy=deadlines.POLICY, sequence=1,
                  accepted_monotonic_s=2.001, action_status=4, error_code=0, stop_unconfirmed=False,
                  direct_goal_attempted=True, direct_goal=message_to_ordereddict(goal), goal_uuid=list(range(16)),
                  direct_dispatch_ros_ns=record['loaded_transfer_watch']['samples'][0]['ros_ns'],
                  direct_goal_sha256=fixture['reference_time_law_sha256'])
    task.update(carry_prefix_execution_role='reference', final_state='FAILED', failure_reason=execute.COMPLETE,
                arm_action_deadline_policy=deadlines.POLICY, arm_action_deadline_contract=deadlines.SPEC, arm_timing_events=[])
    task['loaded_reverse_execution_audits'][0]['carry_prefix_admission'] = dict(admitted=True, controller_requested=True,
        execution=dict(role='reference', policy=execute.POLICY, action=execute.ACTION,
            approved_goal_sha256=fixture['reference_time_law_sha256'], arm_action_sequence=1,
            dispatch_start=dict(anchor=anchor, identity=identity, candidate_id='fixed',
                                metrics=admission.match(fixture, anchor, identity, 'fixed'))))
    return task, fixture


@pytest.mark.parametrize('fault', [None, 'late', 'goal', 'fallback', 'status', 'role', 'no_admission'])
def test_execution_readback_binds_actual_start_wire_goal_and_owned_terminal(monkeypatch, fault):
    task, fixture = terminal_result(monkeypatch)
    action = task['arm_action_deadline_events'][0]
    if fault == 'late':
        task['loaded_reverse_execution_audits'][0]['carry_prefix_admission']['execution']['dispatch_start']['anchor']['captured_monotonic_s'] = 1.
    elif fault == 'goal':
        action['direct_goal']['trajectory']['points'][1]['velocities'][0] *= .9
    elif fault == 'fallback':
        task['arm_timing_events'] = [dict(step='ompl_to_pre_place')]
    elif fault == 'status':
        action['error_code'] = 1
    elif fault == 'role':
        task['carry_prefix_execution_role'] = 'slower'
    elif fault == 'no_admission':
        task['loaded_reverse_execution_audits'][0]['carry_prefix_admission']['admitted'] = False
    result = execute.readback(task, fixture, 'reference')
    assert bool(result['errors']) is (fault is not None)
    assert result['completed'] is (fault is None)
    if fault is None:
        assert result['accepted'] and result['watch_samples'] == 2 and not watch.readback_errors(task)
