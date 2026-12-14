"""Motionless boundary tests using the observed one-tick failure and synthetic feedback."""

from copy import deepcopy
import sys
from types import ModuleType, SimpleNamespace as NS

import pytest

from panda_manipulation import outside_handoff as handoff, outside_scene_handoff as scene
from panda_manipulation.qualified_python_success import POLICY
from panda_manipulation.start_scene_admission import NAMES, joint_record


STEP = 'cartesian_place_descent_stage_1_of_6'
FIRST = 59_928_000_000
REFUSED = 59_936_000_000
FIRST_CLOCK = 59_931_000_000
REFUSED_CLOCK = 59_935_000_000


class Future:
    reply = None

    def done(self):
        return self.reply is not None

    def result(self):
        return self.reply


class Client:
    srv_name = scene.ORIGIN

    def __init__(self):
        self.watermarks = []
        self.futures = []
        self.removed = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.watermarks.append(request.minimum_joint_stamp_ns)
        self.futures.append(Future())
        return self.futures[-1]

    def remove_pending_request(self, future):
        self.removed.append(future)


def fake_module(monkeypatch, package, child, **fields):
    parent = ModuleType(package)
    parent.__path__ = []
    module = ModuleType(f'{package}.{child}')
    module.__dict__.update(fields)
    setattr(parent, child, module)
    monkeypatch.setitem(sys.modules, package, parent)
    monkeypatch.setitem(sys.modules, module.__name__, module)


def make_handoff(monkeypatch, *, policy=POLICY):
    fake_module(monkeypatch, 'rclpy', 'clock', Clock=lambda **kw: None, ClockType=NS(STEADY_TIME=1))
    fake_module(monkeypatch, 'moveit_msgs', 'srv', GetPlanningScene=NS(Request=NS))
    fake_module(monkeypatch, 'panda_manipulation_cpp', 'srv', ReadSceneOrigin=NS(Request=NS))
    # Use a canonical scene response in place of a ROS message; timing and both readbacks are real code.
    monkeypatch.setattr(scene, 'observation', lambda raw, *_: raw)
    monkeypatch.setattr(scene, 'snapshot_errors', lambda a, b: [] if a == b else ['changed owner'])
    monkeypatch.setattr(scene, 'phase_errors', lambda scope, phase: [] if scope['phase'] == phase else ['bad phase'])
    tick = NS(wall=10., ros=FIRST_CLOCK)
    callbacks, errors, ready = [], [], []
    client = Client()
    owner = {'phase': 'ATTACHED_DESCENT'}
    active = {'model_name': 'panda', 'signature': {'objects': []}}
    session = NS(expected=owner, busy=False, phase='ATTACHED_DESCENT', events=[{'sequence': 3}])
    node = NS(active=True, require_scene_handoff=True, use_scene_origin=True, settled_transfer_handoff=True,
        qualified_python_success_path=policy, start_scene_admission={'active_scene': active}, outside_handoffs=[],
        payload_contact_session=session, scene_origin_client=client, computation_budget=NS(check=lambda: None),
        create_timer=lambda _, callback, **kw: (callbacks.append(callback) or NS(cancel=lambda: None)),
        destroy_timer=lambda _: None, finish_failed=errors.append, get_clock=lambda: NS(now=lambda: NS(nanoseconds=tick.ros)),
        held_dispatch_inputs=NS(scene_revision=8, joint_fault_revision=2, pose_fault_revision=4))

    def feedback(stamp, ros, wall, receipt, *, position=0., velocity=0.):
        tick.wall, tick.ros = 10. + wall, ros
        sec, nsec = divmod(stamp, 10**9)
        node.latest_joint_state_received_monotonic_s = 10. + receipt
        node.latest_joint_state = NS(name=NAMES, position=[position]+[0.]*8, velocity=[velocity]+[0.]*8,
            header=NS(stamp=NS(sec=sec, nanosec=nsec)))

    def observe():
        valid = joint_record(node.latest_joint_state, tick.ros / 1e9,
            tick.wall-node.latest_joint_state_received_monotonic_s, False, tick.wall, now_ns=tick.ros)
        return None, None, valid

    feedback(FIRST, FIRST_CLOCK, 0, -.001)
    handoff.await_owned(node, STEP, observe, ready.append, now=lambda: tick.wall)
    event = node.outside_handoffs[0]
    replay = dict(use_scene_origin=True, start_scene_admission={'active_scene': active},
                  payload_contact_events=[dict(sequence=3, phase='ATTACHED_DESCENT', expected=owner)])
    return NS(tick=tick, feedback=feedback, node=node, client=client, errors=errors, ready=ready,
              event=event, tick_once=callbacks[0], replay=replay, owner=owner)


def inject_lead(fix, *, velocity=0., position=0., stamp=REFUSED, ros=REFUSED_CLOCK):
    fix.feedback(stamp, ros, .009124154, .008, velocity=velocity, position=position)
    fix.tick_once()


def new_read(fix):
    fix.feedback(59_944_000_000, 59_947_000_000, .036, .034)
    fix.tick_once()


def reply(fix, *, producer='/move_group', scene_x=0.):
    watermark = fix.client.watermarks[-1]
    model = dict(full=True, model='panda', static_hash=scene.identity([]), scope=fix.owner, names=NAMES,
                 positions=[scene_x]+[0.]*8, stamp_ns=0)
    fix.client.futures[-1].reply = NS(scene=model, valid=True, reason='', producer=producer, origin_servers=1,
        standard_servers=1, monitored_topic='/joint_states', requested_stamp_ns=watermark, ros_start_ns=watermark+1,
        ros_end_ns=watermark+2, monitor_before_ns=watermark, monitor_after_ns=watermark+1, synchronized=True,
        wall_s=.001, joint_names=NAMES, monitor_before=[0.]*9, monitor_after=[0.]*9, cache_before=[0.]*9)
    fix.feedback(59_950_000_000, 59_952_000_000, .051, .050)
    fix.tick_once()


def test_matching_replacement_uses_a_new_watermark_and_never_reuses_old_reply(monkeypatch):
    fix = make_handoff(monkeypatch)
    assert fix.client.watermarks == [FIRST]
    inject_lead(fix)
    assert fix.client.removed == fix.client.futures[:1] and not fix.errors and not fix.ready
    assert fix.event['scene_reads'][0]['status'] == scene.LOCAL_CLOCK_DISCARDED
    fix.client.futures[0].reply = NS(valid=True)
    fix.tick.wall += .002
    fix.tick_once()
    assert not fix.ready and len(fix.client.watermarks) == 1
    new_read(fix)
    assert fix.client.watermarks == [FIRST, 59_944_000_000] and not fix.ready
    reply(fix)
    assert len(fix.ready) == 1 and not fix.errors and fix.event['commands'] == 0
    scene.replay_scene(fix.event, fix.replay, strict_clock_followup=True)
    fix.tick_once()
    assert len(fix.ready) == 1 and len(fix.client.watermarks) == 2


@pytest.mark.parametrize('fault', ['moving', 'moved', 'two_ticks', 'unqualified'])
def test_only_one_exact_stationary_tick_can_be_discarded(monkeypatch, fault):
    fix = make_handoff(monkeypatch, policy='' if fault == 'unqualified' else POLICY)
    inject_lead(fix, velocity=.021 if fault == 'moving' else 0., position=.006 if fault == 'moved' else 0.,
                stamp=REFUSED+1_000_000 if fault == 'two_ticks' else REFUSED)
    assert fix.event['status'] == 'REFUSED' and fix.errors and not fix.ready
    assert [m['status'] for m in fix.event['scene_reads']] == ['PENDING']
    assert len(fix.client.watermarks) == 1


@pytest.mark.parametrize('fault', ['late', 'clock_regression', 'scene', 'pose', 'joint', 'owner', 'same_stamp',
                                  'another_future_sample', 'replacement_drift'])
def test_bounded_reobservation_fails_without_one_valid_successor(monkeypatch, fault):
    fix = make_handoff(monkeypatch)
    inject_lead(fix)
    assert fix.event['scene_reads'][0]['status'] == scene.LOCAL_CLOCK_DISCARDED
    stamp = REFUSED if fault == 'same_stamp' else 59_944_000_000
    ros = REFUSED_CLOCK-1 if fault == 'clock_regression' else stamp-1_000_000 if fault == 'another_future_sample' else 59_947_000_000
    if fault in ('scene', 'pose', 'joint'):
        field = dict(scene='scene_revision', pose='pose_fault_revision', joint='joint_fault_revision')[fault]
        setattr(fix.node.held_dispatch_inputs, field, getattr(fix.node.held_dispatch_inputs, field)+1)
    if fault == 'owner':fix.node.payload_contact_session.events[-1]['sequence']+=1
    fix.feedback(stamp, ros, .151 if fault == 'late' else .036, .034, position=.006 if fault == 'replacement_drift' else 0.)
    fix.tick_once()
    assert fix.event['status'] == 'REFUSED' and fix.errors and not fix.ready
    assert len(fix.client.watermarks) == 1


def test_foreign_or_incomplete_replacement_cannot_authorize_and_evidence_is_bound(monkeypatch):
    fix = make_handoff(monkeypatch)
    inject_lead(fix)
    new_read(fix)
    reply(fix, producer='/other_move_group')
    assert fix.event['status'] == 'REFUSED' and fix.errors and not fix.ready
    assert len(fix.client.watermarks) == 2

    good = make_handoff(monkeypatch)
    inject_lead(good)
    new_read(good)
    reply(good)
    altered = deepcopy(good.event)
    altered['scene_reads'][1]['local_clock_revisions']['scene_revision'] += 1
    with pytest.raises(ValueError, match='changed held evidence'):
        scene.replay_scene(altered, good.replay, strict_clock_followup=True)
    with pytest.raises(ValueError, match='invalid or reused'):
        scene.replay_scene(good.event, good.replay)


def test_mismatched_replacement_scene_is_not_a_second_recovery(monkeypatch):
    fix = make_handoff(monkeypatch)
    inject_lead(fix)
    new_read(fix)
    reply(fix, scene_x=.006)
    assert fix.event['status'] == 'REFUSED' and not fix.ready
    assert fix.event['scene_reads'][-1]['status'] == 'DISAGREED'
    assert 'replacement scene did not match' in fix.errors[-1]
    fix.tick_once()
    assert len(fix.client.watermarks) == 2


def test_second_future_tick_while_waiting_for_replacement_reply_fails(monkeypatch):
    fix = make_handoff(monkeypatch)
    inject_lead(fix)
    new_read(fix)
    fix.feedback(59_953_000_000, 59_952_000_000, .051, .050)
    fix.tick_once()
    assert fix.event['status'] == 'REFUSED' and not fix.ready
    assert len(fix.client.watermarks) == 2
    assert fix.client.removed == fix.client.futures
