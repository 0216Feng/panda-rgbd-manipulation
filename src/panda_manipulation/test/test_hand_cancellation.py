from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.hand_cancellation import CancellationObservation, cancellation_errors
from panda_manipulation.hand_cancellation import uuid_values


class Future:
    def __init__(self):
        self.callbacks = []

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def resolve(self, value=None, error=None):
        self.value, self.error = value, error
        for callback in self.callbacks:
            callback(self)

    def result(self):
        if self.error is not None:
            raise self.error
        return self.value


def fixture():
    ack, result, now, reports, canceled = Future(), Future(), [100.], [], []
    goal_id = NS(uuid=list(range(16)))
    node = NS(create_timer=lambda *args, **kwargs: NS(cancel=lambda: None), destroy_timer=lambda timer: None)
    handle = NS(goal_id=goal_id, cancel_goal_async=lambda: (canceled.append(True) or ack))
    watch = CancellationObservation(node, handle, result, 'gripper_open', 'original failure', reports.append,
                                    NS(), now=lambda: now[0])
    watch.start()
    return watch, ack, result, now, reports, canceled, goal_id


def acknowledge(future, goal_id, code=0):
    future.resolve(NS(return_code=code, goals_canceling=[NS(goal_id=goal_id)]))


def terminal(future, status=5):
    future.resolve(NS(status=status, result=NS(error_code=0)))


def test_owned_ack_and_canceled_terminal_are_both_required():
    watch, ack, result, now, reports, canceled, goal_id = fixture()
    now[0] += .1
    acknowledge(ack, goal_id)
    assert reports == []
    now[0] += .1
    terminal(result)
    assert len(canceled) == 1 and len(reports) == 1
    assert reports[0]['verified'] is True
    assert reports[0]['physical_stop_verified'] is False
    assert reports[0]['original_reason'] == 'original failure'


def test_canceled_result_before_ack_is_not_a_standalone_pass():
    watch, ack, result, now, reports, _, goal_id = fixture()
    terminal(result)
    assert reports == []
    now[0] += .1
    acknowledge(ack, goal_id)
    assert reports[0]['verified'] is True


@pytest.mark.parametrize('kind', ['other_goal', 'empty', 'denied', 'late_ack', 'success', 'abort', 'ack_error', 'result_error'])
def test_invalid_ack_or_non_canceled_terminal_never_certifies_stop(kind):
    watch, ack, result, now, reports, _, goal_id = fixture()
    if kind == 'late_ack':
        now[0] += 6.
    if kind == 'ack_error':
        ack.resolve(error=RuntimeError('network error'))
    elif kind == 'empty':
        ack.resolve(NS(return_code=0, goals_canceling=[]))
    else:
        acknowledge(ack, NS(uuid=[0] * 16) if kind == 'other_goal' else goal_id, 1 if kind == 'denied' else 0)
    if kind == 'result_error':
        result.resolve(error=RuntimeError('result error'))
    else:
        terminal(result, 4 if kind == 'success' else 6 if kind == 'abort' else 5)
    assert reports[0]['verified'] is False
    assert reports[0]['errors']


def test_paused_simulation_cannot_extend_ack_and_terminal_wall_budgets():
    watch, ack, result, now, reports, _, goal_id = fixture()
    now[0] = 105.
    watch.tick()
    assert reports == []
    now[0] = 110.
    watch.tick()
    assert len(reports) == 1 and reports[0]['verified'] is False
    saved = deepcopy(reports[0])
    acknowledge(ack, goal_id)
    terminal(result)
    assert reports == [saved]


def test_ack_without_terminal_expires_and_rejects_late_canceled_result():
    watch, ack, result, now, reports, _, goal_id = fixture()
    acknowledge(ack, goal_id)
    now[0] = 105.
    watch.tick()
    saved = deepcopy(reports[0])
    terminal(result)
    assert reports == [saved] and saved['verified'] is False


@pytest.mark.parametrize('field,value', [
    ('acknowledged', False), ('ack_return_code', True), ('terminal_status', True),
    ('terminal_status', 4), ('ack_elapsed_s', 5.001), ('terminal_elapsed_s', 5.001),
    ('terminal_elapsed_s', float('nan')), ('goal_uuid', [0] * 15),
])
def test_report_verifier_rejects_missing_or_relaxed_evidence(field, value):
    watch, ack, result, now, reports, _, goal_id = fixture()
    acknowledge(ack, goal_id)
    terminal(result)
    report = deepcopy(reports[0])
    report[field] = value
    assert cancellation_errors(report)


def test_delayed_timer_does_not_restart_ack_budget():
    watch, ack, result, now, reports, _, goal_id = fixture()
    now[0] = 111.
    watch.tick()
    assert len(reports) == 1 and reports[0]['verified'] is False


def test_delayed_ack_does_not_extend_total_budget():
    watch, ack, result, now, reports, _, goal_id = fixture()
    now[0] = 108.
    acknowledge(ack, goal_id)
    now[0] = 110.
    watch.tick()
    assert len(reports) == 1 and reports[0]['verified'] is False


def test_generated_jazzy_uuid_numpy_uint8_is_normalized_without_changing_bytes():
    import numpy as np
    result = uuid_values(NS(uuid=np.array(range(16), dtype=np.uint8)))
    assert result == list(range(16)) and all(type(v) is int for v in result)


@pytest.mark.parametrize('values', [[True] * 16, [1.] * 16, [-1] * 16, [256] * 16, [0] * 15])
def test_invalid_uuid_bytes_are_not_coerced(values):
    with pytest.raises(ValueError):
        uuid_values(NS(uuid=values))


@pytest.mark.parametrize('denied', [False, True])
def test_actual_pipeline_observer_defers_terminal_and_interlocks_unconfirmed_stop(denied):
    from test_virtual_gripper_state import method
    function = method('observe_shared_hand_cancellation')
    ack, result, reports, now = Future(), Future(), [], [100.]
    goal_id = NS(uuid=list(range(16)))
    node = NS(shared_hand_cancellations=[], shared_hand_deferred_result=('FAILED', 'original failure'),
              create_timer=lambda *args, **kwargs: NS(cancel=lambda: None), destroy_timer=lambda timer: None,
              get_logger=lambda: NS(info=lambda text: None), publish_result=lambda *args: reports.append(args))
    function.__globals__.update(
        CancellationObservation=lambda *args: CancellationObservation(*args, now=lambda: now[0]),
        Clock=lambda **kwargs: NS(), ClockType=NS(STEADY_TIME=1))
    handle = NS(goal_id=goal_id, cancel_goal_async=lambda: ack)
    function(node, handle, result, 'gripper_open', 'original failure')
    assert node.shared_hand_cancel_inflight == 1 and reports == []
    acknowledge(ack, goal_id, 1 if denied else 0)
    assert reports == []
    terminal(result)
    assert reports == [('FAILED', 'original failure')]
    assert node.shared_hand_cancel_inflight == 0
    assert node.shared_hand_deferred_result is None
    assert node.shared_hand_cancellations[0]['verified'] is not denied
    assert getattr(node, 'shared_hand_stop_unconfirmed', False) is denied
