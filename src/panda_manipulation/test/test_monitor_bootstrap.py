"""No-motion controls for the fixed.01.python cold subscriber failure."""
from concurrent.futures import Future
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.monitor_bootstrap import StartupMonitor, verify

IDS = ['obstacle_block', 'table']


@pytest.fixture
def probe():
    tick = NS(now=1_000_000_000, publishers=1, servers=1, matched=1, deadline=6_000_000_000)
    callbacks, futures, failures, deliveries, completed = [], [], [], [], []

    def subscribe(_, topic, callback, depth):
        callbacks.append(callback)
        return NS(get_publisher_count=lambda: tick.matched)

    def send(request):
        futures.append(Future())
        return futures[-1]

    client = NS(service_is_ready=lambda: True, call_async=send, remove_pending_request=lambda f: f.cancel())
    node = NS(active=True, create_client=lambda *_: client, create_subscription=subscribe,
              create_timer=lambda *a, **k: NS(cancel=lambda: None), destroy_timer=lambda _: None,
              destroy_subscription=lambda _: True, count_publishers=lambda _: tick.publishers,
              count_services=lambda _: tick.servers, required_planning_scene_object_ids=IDS,
              planning_scene_ready_remaining_s=lambda: (tick.deadline - tick.now) / 1e9,
              finish_failed=failures.append)
    monitor = StartupMonitor(node, NS(scene=deliveries.append), object, NS(Request=NS), now=lambda: tick.now)
    monitor.begin(IDS, lambda: completed.append('continue'))
    return NS(m=monitor, tick=tick, callbacks=callbacks, futures=futures, failures=failures,
              deliveries=deliveries, completed=completed, node=node)


def frame(ids=IDS, *, diff=False, attached=False):
    return NS(is_diff=diff, robot_state=NS(is_diff=False, attached_collision_objects=[1] if attached else []),
              world=NS(collision_objects=[NS(id=key) for key in ids]))


def test_bootstrap_receipt_requires_response_and_listener(probe):
    p = probe
    p.tick.now += 1_000_000
    p.callbacks[0](frame())
    p.m.poll()
    assert not p.completed
    p.futures[0].set_result(NS(success=True))
    p.m.poll()
    p.m.poll()
    assert p.completed == ['continue'] and not p.failures
    verify(p.m.proof, IDS)
    p.callbacks[0](frame(diff=True))
    assert len(p.deliveries) == 2
    for key in ('ack_ns','observed_ids','received_ns'):
        bad = deepcopy(p.m.proof)
        del bad['attempts'][0][key]
        with pytest.raises(ValueError):
            verify(bad, IDS)


def test_cold_subscription_rebuilt_once_then_delivers(probe):
    p = probe
    p.futures[0].set_result(NS(success=True))
    p.tick.now += 400_000_000
    p.m.poll()
    p.m.poll()
    assert len(p.callbacks) == len(p.futures) == 2
    p.futures[1].set_result(NS(success=True))
    p.callbacks[0](frame())
    p.m.poll()
    assert not p.deliveries and not p.completed
    p.tick.now += 1
    p.callbacks[1](frame())
    p.m.poll()
    assert p.completed == ['continue'] and not p.failures
    verify(p.m.proof, IDS)


def test_two_positive_responses_without_scene_never_admit(probe):
    p = probe
    for i in (0,1):
        p.futures[i].set_result(NS(success=True))
        p.tick.now += 410_000_000
        p.m.poll()
        p.m.poll()
    assert not p.completed and len(p.callbacks) == 2
    p.tick.now = p.tick.deadline
    p.m.poll()
    assert p.failures and 'deadline' in p.failures[0]
    assert p.m.proof['state']=='REFUSED' and not p.completed


def test_old_scene_or_partial_update_cannot_admit(probe):
    p = probe
    p.futures[0].set_result(NS(success=True))
    for sample in (frame(['table']),frame(diff=True),frame(attached=True),frame(IDS+['table'])):
        p.callbacks[0](sample)
        p.tick.now += 1_000_000
        p.m.poll()
        assert not p.completed and not p.failures
    p.callbacks[0](frame())
    p.m.poll()
    assert p.completed == ['continue']


def test_ambiguous_publisher_closes_pending_read(probe):
    p = probe
    p.tick.publishers=2
    p.m.poll()
    assert p.failures and p.futures[0].cancelled() and not p.completed


def test_no_recovery_budget_after_original_deadline(probe):
    p = probe
    p.tick.deadline = p.tick.now + 2_000_000
    p.futures[0].set_result(NS(success=True))
    p.tick.now += 2_000_000
    p.callbacks[0](frame())
    p.m.poll()
    assert len(p.callbacks)==1 and p.failures and not p.completed
