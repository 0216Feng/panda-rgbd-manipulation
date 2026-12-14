from concurrent.futures import Future
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from panda_manipulation_cpp.srv import ReadSceneOrigin

from panda_manipulation.outside_handoff import await_owned, replay_handoffs
from panda_manipulation.outside_scene_handoff import CLOCK_UNCONFIRMED, ORIGIN
from panda_manipulation.qualified_python_success import DESCENT_CLOCK_POLICY, FIELD, POLICY, contract
from panda_manipulation.start_scene_admission import JointReadbackError
from test_outside_scene_handoff import advanced, setup


STEP = 'cartesian_place_descent_stage_4_of_6'


@pytest.mark.parametrize('fault', [None, 'legacy', 'transfer', 'move', 'owner', 'timeout',
                                  'repeat', 'wrong_scene', 'disagree', 'stale_clock'])
def test_ordinary_handoff_uses_one_stationary_authoritative_confirmation(fault):
    base, raw, fb, _, task = setup()
    node = base.node
    node.active = node.require_scene_handoff = node.use_scene_origin = True
    node.qualified_python_success_path = None if fault == 'legacy' else POLICY
    node.computation_budget = NS(check=lambda: None)
    node.outside_handoffs = []
    accepted, errors, timer, requests = [], [], [], []
    stamp = fb['stamp_ns']
    phase = 'ATTACHED_TRANSFER' if fault == 'transfer' else 'ATTACHED_DESCENT'
    step = 'cartesian_pre_place_transfer_stage_4_of_4' if fault == 'transfer' else STEP
    node.payload_contact_session.phase = phase
    node.payload_contact_session.expected = deepcopy(base.owner)
    node.payload_contact_session.busy = False
    node.finish_failed = errors.append
    now, feedback = [1.], [fb]
    moving = [False]
    cancelled = []

    def create_timer(_, callback, clock):
        timer.append(callback)
        return NS(cancel=lambda: cancelled.append(True))

    def send(req):
        assert req.minimum_joint_stamp_ns == stamp
        f = Future()
        requests.append(f)
        return f

    def observe():
        if moving[0]:
            raise JointReadbackError('moving_joint', 'measured motion', 'panda_joint1')
        return None, None, feedback[0]

    def tick(at, count):
        now[0] = at
        feedback[0] = advanced(fb, count)
        timer[0]()

    node.create_timer = create_timer
    node.destroy_timer = lambda _: None
    node.scene_origin_client = NS(srv_name=ORIGIN, service_is_ready=lambda: True,
                                  call_async=send, remove_pending_request=lambda future: future.cancel())
    await_owned(node, step, observe, accepted.append, now=lambda: now[0])
    event, = node.outside_handoffs
    assert len(requests) == len(timer) == 1
    ignored = deepcopy(raw)
    ignored.is_diff = True
    lag = dict(valid=False, reason='inconsistent producer clock', producer='/move_group',
               origin_servers=1, standard_servers=1, monitored_topic='/joint_states',
               requested_stamp_ns=stamp, ros_start_ns=stamp+3_000_000, ros_end_ns=stamp+3_000_000,
               monitor_before_ns=stamp+4_000_000, monitor_after_ns=stamp+4_000_000,
               synchronized=True, joint_names=fb['names'], cache_before=fb['positions'],
               monitor_before=fb['positions'], monitor_after=fb['positions'], wall_s=.001, scene=ignored)
    requests[0].set_result(ReadSceneOrigin.Response(**lag))
    tick(1.006, 5)
    if fault in ('legacy', 'transfer'):
        assert len(errors) == len(cancelled) == 1 and not accepted
        assert len(requests) == 1 and 'producer_clock_policy' not in event
        return
    assert event['producer_clock_policy'] == contract()['ordinary_descent_clock_confirmation'] == DESCENT_CLOCK_POLICY
    assert event['scene_reads'][0]['status'] == CLOCK_UNCONFIRMED and 'observed' not in event['scene_reads'][0]
    tick(1.021, 20)
    assert len(requests) == 1 and not accepted and not errors
    if fault in ('move', 'owner', 'timeout'):
        if fault == 'move':
            moving[0] = True
        if fault == 'owner':
            node.payload_contact_session.events.append(dict(sequence=5))
        tick(1.152 if fault == 'timeout' else 1.028, 25)
        assert len(requests) == 1 and not accepted and len(errors) == len(cancelled) == 1
        assert event['status'] == 'REFUSED'
        expected = {'move': 'movement interrupted', 'owner': 'owner transaction changed',
                    'timeout': 'exceeded 150 ms'}
        assert expected[fault] in errors[0]
        return
    tick(1.029, 28)
    assert len(requests) == 2
    fresh = dict(lag, valid=True, reason='', scene=raw, ros_start_ns=stamp+8_000_000,
                 ros_end_ns=stamp+9_000_000, monitor_before_ns=stamp+7_000_000,
                 monitor_after_ns=stamp+9_000_000)
    if fault == 'repeat':
        fresh = lag
    if fault == 'wrong_scene':
        fresh['scene'] = ignored
    if fault == 'disagree':
        fresh['monitor_after'] = [value + .009 for value in fb['positions']]
    if fault == 'stale_clock':
        fresh['monitor_before_ns'] = stamp+3_000_000
    requests[1].set_result(ReadSceneOrigin.Response(**fresh))
    tick(1.034, 32)
    assert len(cancelled) == 1 and event['commands'] == 0
    if fault is not None:
        tick(1.059, 58)
        assert not accepted and len(errors) == 1 and len(requests) == 2 and event['status'] == 'REFUSED'
        return
    assert not errors and event['status'] == 'ACCEPTED' and accepted[0][2] == event['accepted']
    task.update(use_scene_origin=True, require_scene_handoff=True, final_state='SUCCESS',
                outside_handoffs=[event], outside_live_events=[dict(step=STEP, feedback=event['accepted'])],
                scene_authority_graph=dict(providers={ORIGIN: ['/move_group'], '/get_planning_scene': ['/move_group']},
                                           per_rpc_authenticated=False, elapsed_s=.01),
                **{FIELD: dict(policy=POLICY)})
    replay_handoffs(task)
    for drift in ('unqualified', 'missing_policy', 'second_reply', 'extra_read'):
        changed = deepcopy(task)
        evidence, = changed['outside_handoffs']
        if drift == 'unqualified':
            del changed[FIELD]
        if drift == 'missing_policy':
            del evidence['producer_clock_policy']
        if drift == 'second_reply':
            evidence['scene_reads'][1]['origin']['monitor_before_ns'] = stamp+3_000_000
        if drift == 'extra_read':
            evidence['scene_reads'].append(deepcopy(evidence['scene_reads'][-1]))
        with pytest.raises(ValueError):
            replay_handoffs(changed)
