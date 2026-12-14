from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject, AllowedCollisionEntry
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation.shared_payload_contact import (
    PHASES, POLICY, transition, permission, phase_acm, phase_errors, python_readback_errors,
    native_readback_errors, NATIVE_COMMAND_PHASES)
from panda_manipulation.payload_contact_session import (
    FULL_SCENE_COMPONENTS, HOME_ACK_POLICY, PayloadContactSession, admitted_home_static,
    bind_home_plan, home_ack_applies, home_ack_errors, observe_home_scene, scene_snapshot, ros_scene_fields)


def scene(phase='READY_WORLD'):
    value = PlanningScene()
    obj = CollisionObject(id='target_cube', operation=CollisionObject.ADD)
    obj.header.frame_id = 'panda_hand' if PHASES[phase][0] else 'world'
    obj.pose.orientation.w = 1.0
    obj.pose.position.z = .1 if PHASES[phase][0] else .76
    obj.primitives = [SolidPrimitive(type=1, dimensions=[.05, .05, .08])]
    pose = deepcopy(obj.pose)
    pose.position.z = 0.0
    obj.primitive_poses = [pose]
    if PHASES[phase][0]:
        value.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name='panda_hand', object=obj)]
    else:
        value.world.collision_objects = [obj]
    value.allowed_collision_matrix.entry_names = ['panda_hand', 'panda_link7']
    value.allowed_collision_matrix.entry_values = [AllowedCollisionEntry(enabled=[False, True]),
                                                   AllowedCollisionEntry(enabled=[True, False])]
    raw = json.loads(json.dumps(scene_snapshot(value)))
    raw['allowed_collision_matrix'] = phase_acm(raw['allowed_collision_matrix'], phase)
    return raw


@pytest.mark.parametrize('phase', PHASES)
def test_phase_accepts_exact_owner_and_minimal_contacts(phase):
    assert phase_errors(scene(phase), phase) == []


@pytest.mark.parametrize('phase', PHASES)
@pytest.mark.parametrize('damage', ['missing', 'duplicate', 'palm', 'obstacle', 'default', 'geometry', 'frame'])
def test_phase_rejects_unsafe_or_missing_evidence(phase, damage):
    data = scene(phase)
    attached = PHASES[phase][0]
    bodies = data['robot_state']['attached_collision_objects'] if attached else data['world']['collision_objects']
    obj = bodies[0]['object'] if attached else bodies[0]
    if damage == 'missing':
        bodies.clear()
    elif damage == 'duplicate':
        bodies.append(deepcopy(bodies[0]))
    elif damage == 'palm':
        names = data['allowed_collision_matrix']['entry_names']
        i, j = names.index('target_cube'), names.index('panda_hand')
        data['allowed_collision_matrix']['entry_values'][i]['enabled'][j] = True
        data['allowed_collision_matrix']['entry_values'][j]['enabled'][i] = True
    elif damage == 'obstacle':
        data['allowed_collision_matrix']['default_entry_names'] = ['obstacle_block']
        data['allowed_collision_matrix']['default_entry_values'] = [True]
    elif damage == 'default':
        data['allowed_collision_matrix']['default_entry_names'] = ['target_cube']
        data['allowed_collision_matrix']['default_entry_values'] = [True]
    elif damage == 'geometry':
        obj['primitives'][0]['dimensions'][0] = .051
    elif damage == 'frame':
        obj['header']['frame_id'] = 'unregistered_camera'
    assert phase_errors(data, phase)


def test_merger_preserves_unrelated_effective_contacts_and_defaults():
    matrix = scene()['allowed_collision_matrix']
    matrix['default_entry_names'] = ['fixture']
    matrix['default_entry_values'] = [False]
    before = deepcopy(matrix)
    after = phase_acm(matrix, 'ATTACHED_LIFT')
    assert matrix == before
    assert after['default_entry_names'] == before['default_entry_names']
    names = after['entry_names']
    assert after['entry_values'][names.index('panda_hand')]['enabled'][names.index('panda_link7')] is True
    assert phase_acm(after, 'FINISHED_WORLD') == phase_acm(matrix, 'FINISHED_WORLD')


@pytest.mark.parametrize('previous,next_phase', [(None, 'ATTACHED_LIFT'), ('READY_WORLD', 'ATTACHED_DESCENT'),
    ('ATTACHED_TRANSFER', 'APPROACH_WORLD'), ('RELEASED_CLEARANCE', 'ATTACHED_LIFT'), ('ATTACHED_LIFT', 'APPROACH_WORLD')])
def test_phase_rejects_unproven_rollbacks_or_skipped_stages(previous, next_phase):
    with pytest.raises(ValueError):
        transition(previous, next_phase)


@pytest.mark.parametrize('phase', PHASES)
def test_implicit_touch_links_are_never_a_contact_escape(phase):
    if not PHASES[phase][0]:
        assert phase_errors(scene(phase), phase) == []
        return
    data = scene(phase)
    data['robot_state']['attached_collision_objects'][0]['touch_links'] = ['panda_hand']
    assert phase_errors(data, phase)


def node():
    pose = dict(frame_id='world', position=dict(x=.52, y=0., z=.76),
                orientation=dict(x=0., y=0., z=0., w=1.))
    value = SimpleNamespace(active=True, candidate=dict(object_pose=pose,
        object_in_hand_pose=dict(pose, frame_id='panda_hand'), desired_place_object_pose=deepcopy(pose)))
    value.failures = []
    value.finish_failed = lambda reason: value.failures.append(reason)
    return value


def test_session_updates_atomically_and_continues_only_after_readback():
    value = node()
    read, apply = object(), object()
    session = PayloadContactSession(value, read, apply)
    server = scene()
    continuation, calls = [], []

    def service(client, request, success, failure, timeout_s):
        nonlocal server
        calls.append((client, timeout_s))
        if client is apply:
            assert request.scene.is_diff and request.scene.robot_state.is_diff
            if PHASES[session.events[-1]['phase']][0]:
                assert not request.scene.world.collision_objects
            server = deepcopy(session.events[-1]['expected'])
            success(ApplyPlanningScene.Response(success=True))
        else:
            response = GetPlanningScene.Response()
            set_message_fields(response.scene, ros_scene_fields(server))
            success(response)
    value.call_place_precheck_service = service
    for phase in PHASES:
        session.update(phase, lambda: continuation.append(session.phase))
    assert continuation == list(PHASES)
    assert [client for client, _ in calls] == [read, apply, read] * 7
    assert all(timeout == 2.0 for _, timeout in calls)
    assert python_readback_errors(dict(final_state='SUCCESS', payload_contact_policy=POLICY,
                                      payload_contact_events=session.events)) == []


@pytest.mark.parametrize('fault', [None, 'static_missing', 'static_pose', 'target_missing',
                                  'target_moved', 'old_permissions', 'diff', 'unavailable'])
def test_guarded_home_uses_existing_finished_read_and_preserves_geometry(fault):
    def full(raw, *, initial=False):
        msg = PlanningScene(robot_model_name='panda')
        set_message_fields(msg, ros_scene_fields(raw))
        if initial:
            msg.world.collision_objects = []
        for name in ('table', 'obstacle_block'):
            obj = CollisionObject(id=name, operation=CollisionObject.ADD)
            obj.header.frame_id = 'world'
            obj.pose.orientation.w = 1.
            obj.primitives = [SolidPrimitive(type=1, dimensions=[1., 1., .2])]
            obj.primitive_poses = [deepcopy(obj.pose)]
            msg.world.collision_objects.append(obj)
        return msg

    value = node()
    initial = full(scene(), initial=True)
    admission = dict(verified=True, motion_commanded=False, raw_scene_yaml=yaml.safe_dump(
        json.loads(json.dumps(message_to_ordereddict(initial)))))
    value.home_scene_ack_enabled = True
    value.home_admitted_static = admitted_home_static(admission)
    read, apply = object(), object()
    session = PayloadContactSession(value, read, apply)
    session.phase = 'RELEASED_CLEARANCE'
    session.expected = scene(session.phase)
    server = deepcopy(session.expected)
    components, sent = [], []
    def service(client, request, success, failure, timeout_s):
        nonlocal server
        if client is apply:
            server = session.events[-1]['expected']
            success(ApplyPlanningScene.Response(success=True))
            return
        components.append(request.components.components)
        final = components[-1] == FULL_SCENE_COMPONENTS
        if final and fault == 'unavailable':
            failure('read unavailable')
            return
        response = GetPlanningScene.Response()
        response.scene = full(scene('RELEASED_CLEARANCE') if final and fault == 'old_permissions' else server)
        if final:
            if fault == 'static_missing':
                response.scene.world.collision_objects.pop()
            elif fault == 'static_pose':
                response.scene.world.collision_objects[-1].pose.position.x = .01
            elif fault == 'target_missing':
                response.scene.world.collision_objects.pop(0)
            elif fault == 'target_moved':
                response.scene.world.collision_objects[0].pose.position.x = .01
            elif fault == 'diff':
                response.scene.is_diff = True
        success(response)
    value.call_place_precheck_service = service
    def plan():
        event = session.events[-1]
        stamp = event['home_scene_ack']['observed_monotonic_s']
        bind_home_plan(event, stamp + .001)
        sent.append(stamp + .002)
    session.update('FINISHED_WORLD', plan)
    assert len(components) == 2 and components[0] != FULL_SCENE_COMPONENTS
    assert components[-1] == FULL_SCENE_COMPONENTS
    if fault:
        assert value.failures and not sent
    else:
        assert sent and not value.failures
        result = dict(home_scene_ack_policy=HOME_ACK_POLICY, final_state='SUCCESS', fixed_pad_diagnostic=True,
                      enable_held_dispatch=True, payload_contact_policy=POLICY, return_home_after_success=True,
                      payload_contact_events=session.events, start_scene_admission=admission,
                      computation_budget={'events':[dict(monotonic_s=sent[0], kind='admission', label='/move_action')]})
        assert home_ack_errors(result) == []
        with pytest.raises(ValueError, match='fresh unused'):
            bind_home_plan(session.events[-1], sent[0])
        with pytest.raises(ValueError, match='fresh unused'):
            stale = deepcopy(session.events[-1])
            ack = stale['home_scene_ack']
            ack.pop('plan_requested_monotonic_s')
            bind_home_plan(stale, ack['observed_monotonic_s'] + 1.)
        broken = deepcopy(result)
        broken['computation_budget']['events'].clear()
        assert home_ack_errors(broken)


def test_home_ack_scope_does_not_change_legacy_or_native():
    assert home_ack_applies(True, True, POLICY)
    assert not home_ack_applies(False, True, POLICY)
    assert not home_ack_applies(True, True, 'legacy')
    assert not home_ack_applies(True, True, POLICY, False)


def test_frozen_home_ack_requires_hash_bound_dependencies(monkeypatch):
    import panda_manipulation.payload_contact_session as live

    initial = PlanningScene(robot_model_name='panda')
    for name in ('table', 'obstacle_block'):
        obj = CollisionObject(id=name, operation=CollisionObject.ADD)
        obj.header.frame_id = 'world'
        obj.pose.orientation.w = 1.
        obj.primitives = [SolidPrimitive(type=1, dimensions=[1., 1., .2])]
        obj.primitive_poses = [deepcopy(obj.pose)]
        initial.world.collision_objects.append(obj)
    raw = json.loads(json.dumps(message_to_ordereddict(initial)))
    admission = dict(verified=True, motion_commanded=False, raw_scene_yaml=yaml.safe_dump(raw))
    events = [dict(sequence=i, phase=phase, expected=scene(phase), observed=scene(phase),
                   elapsed_s=.01, apply_acknowledged=True, errors=[])
              for i, phase in enumerate(PHASES, 1)]
    events[-1]['home_scene_ack'] = observe_home_scene(raw, admitted_home_static(admission), 5.)
    bind_home_plan(events[-1], 5.001)
    result = dict(home_scene_ack_policy=HOME_ACK_POLICY, final_state='SUCCESS', fixed_pad_diagnostic=True,
                  enable_held_dispatch=True, payload_contact_policy=POLICY, return_home_after_success=True,
                  payload_contact_events=events, start_scene_admission=admission,
                  computation_budget={'events':[dict(monotonic_s=5.002, kind='admission', label='/move_action')]})
    assert python_readback_errors(result) == []

    root = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(root/'scripts'))
    from archive_hand_execution_checks import frozen_contact_checker

    package = 'src/panda_manipulation/panda_manipulation'
    names = ('geometry', 'execution_scene_readback', 'shared_hand_execution', 'payload_recovery',
             'shared_recovery', 'shared_payload_contact', 'start_scene_admission', 'payload_contact_session')
    blobs = {f'{package}/{name}.py': (root/f'{package}/{name}.py').read_bytes() for name in names}
    manifest = {'files': {name: sha256(blob).hexdigest() for name, blob in blobs.items()}}
    checker = frozen_contact_checker('home_ack_test', manifest, lambda _, name: blobs[name], False)
    monkeypatch.setattr(live, 'home_ack_errors', lambda _: pytest.fail('frozen replay used live Home verifier'))
    assert checker(result) == []
    changed = deepcopy(result)
    changed['payload_contact_events'][-1]['home_scene_ack']['plan_requested_monotonic_s'] = 6.
    assert checker(changed) == ['Home scene acknowledgment: Home scene acknowledgment freshness differs']
    target = f'{package}/payload_contact_session.py'
    bad_hash = dict(files=dict(manifest['files']))
    bad_hash['files'][target] = '0'*64
    with pytest.raises(ValueError, match='verifier source differs'):
        frozen_contact_checker('home_ack_bad_hash', bad_hash, lambda _, name: blobs[name], False)
    missing = dict(files={name: digest for name, digest in manifest['files'].items() if name != target})
    incomplete = frozen_contact_checker('home_ack_missing', missing, lambda _, name: blobs[name], False)
    assert incomplete(result) == ['frozen Home scene acknowledgment verifier source missing']


@pytest.mark.parametrize('fault', ['read_timeout', 'ack', 'mismatch', 'foreign', 'inactive'])
def test_session_failures_cannot_continue(fault):
    value = node()
    read, apply = object(), object()
    session = PayloadContactSession(value, read, apply)
    continued = []
    count = 0
    def service(client, request, success, failure, timeout_s):
        nonlocal count
        count += 1
        if fault == 'inactive':
            value.active = False
        if fault == 'read_timeout':
            failure('service response timed out')
        elif client is apply:
            success(ApplyPlanningScene.Response(success=fault != 'ack'))
        else:
            response = GetPlanningScene.Response()
            data = scene('ATTACHED_LIFT' if fault == 'foreign' else 'READY_WORLD')
            if count == 3 and fault == 'mismatch':
                data['world']['collision_objects'][0]['pose']['position']['x'] = 9.
            set_message_fields(response.scene, ros_scene_fields(data))
            success(response)
    value.call_place_precheck_service = service
    session.update('READY_WORLD', lambda: continued.append(True))
    assert not continued
    assert value.failures or not value.active


def native_result():
    import yaml
    events, sequence, current = [], 0, 'READY_WORLD'
    def guard(stage, checkpoint):
        nonlocal sequence
        sequence += 1
        text = yaml.safe_dump(dict(scene(current)))
        events.append(dict(event='execution_scene_readback', stage=stage, checkpoint=checkpoint,
            sequence=sequence, elapsed_s=.001, match=True, errors=[], expected_yaml=text, observed_yaml=text,
            payload_contact_phase=current))
    def applied(stage):
        events.append(dict(event='scene_applied', stage=stage))
        guard(stage, 'after_apply')
    modifiers = {'approach object': ('allow finger contact', 'APPROACH_WORLD'),
                 'lift object': ('attach payload', 'ATTACHED_LIFT'),
                 'move to place': ('clear support contact', 'ATTACHED_TRANSFER'),
                 'lower object': ('allow place support contact', 'ATTACHED_DESCENT'),
                 'retreat': ('detach payload', 'RELEASED_CLEARANCE'),
                 'return home': ('clear finger contact', 'FINISHED_WORLD')}
    applied('')
    for command in NATIVE_COMMAND_PHASES:
        if command in modifiers:
            modifier, current = modifiers[command]
            applied(modifier)
        guard(command, 'before_command')
        events.append(dict(event='controller_command', stage=command))
        applied(command)
    return dict(final_state='SUCCESS', payload_contact_policy=POLICY, verify_execution_scene=True,
                execution_scene_readback_policy='payload_acm_readback_v1',
                execution_scene_readback_count=sequence, execution_events=events)


def test_native_stage_replay_matches_all_seven_phases():
    assert native_readback_errors(native_result()) == []


@pytest.mark.parametrize('damage', ['stage', 'phase', 'owner', 'missing', 'palm'])
def test_native_raw_replay_rejects_false_stage_or_permission_claims(damage):
    import yaml
    data = native_result()
    events = data['execution_events']
    guard = next(event for event in events if event.get('stage') == 'lift object' and event.get('checkpoint') == 'before_command')
    if damage == 'stage':
        next(event for event in events if event.get('event') == 'controller_command')['stage'] = 'close gripper'
    elif damage == 'phase':
        guard['payload_contact_phase'] = 'APPROACH_WORLD'
    elif damage == 'missing':
        guard['observed_yaml'] = None
    else:
        raw = scene('APPROACH_WORLD' if damage == 'owner' else 'ATTACHED_LIFT')
        if damage == 'palm':
            raw['robot_state']['attached_collision_objects'][0]['touch_links'] = ['panda_hand']
        guard['observed_yaml'] = yaml.safe_dump(raw)
    assert native_readback_errors(data)
