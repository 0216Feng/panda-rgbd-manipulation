from copy import deepcopy

import pytest
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation.payload_recovery import (
    SPEC, RecoveryMeasurements, admission_errors, admitted_world_pose, admitted_scene_pose, unchanged_release_errors,
)
from panda_manipulation.payload_contact_session import PayloadContactSession, ros_scene_fields
from panda_manipulation.shared_payload_contact import PHASES, POLICY, python_readback_errors
from panda_manipulation.shared_hand_execution import ARM_JOINTS, JOINTS
from test_shared_payload_contact import scene, node


def evidence():
    pose = dict(frame_id='world', position=dict(x=.52, y=0., z=.76),
                orientation=dict(x=0., y=0., z=0., w=1.))
    feedback = dict(joint_names=ARM_JOINTS+JOINTS, positions=[0.]*7+[.035, .035],
                    velocities=[0.]*9, header_age_s=.01, receipt_age_s=.01)
    return dict(contract=deepcopy(SPEC), opened_monotonic_s=100., admitted_monotonic_s=100.34,
                open_result=dict(stage='gripper_recovery_open', action_status=4, error_code=0,
                                 success=True, action_failure_promoted=False, measured_feedback=deepcopy(feedback)),
                hand_feedback=feedback, reference_pose=pose,
                released_contacts=dict(received_monotonic_s=100.33, left=[], right=[]),
                samples=[dict(sequence=i+1, received_monotonic_s=100.05+i*.03,
                              pose=dict(deepcopy(pose), position=dict(x=.53, y=0., z=.76))) for i in range(10)])


def test_admission_requires_measured_release_then_settled_supported_upright_box():
    data = evidence()
    assert admission_errors(data) == []
    measured = admitted_world_pose(data, 100.35)
    assert measured['position']['x'] == .53
    measured['position']['x'] = 9.
    assert data['samples'][-1]['pose']['position']['x'] == .53
    assert unchanged_release_errors(data, deepcopy(data)) == []


@pytest.mark.parametrize('damage', [
    'policy', 'spec_type', 'open_failure', 'open_promoted', 'wrong_stage', 'status_type',
    'open_closed', 'open_stale', 'hand_closed', 'hand_moving', 'hand_stale', 'hand_names',
    'contact', 'contact_stale', 'contact_preopen', 'deadline', 'clock_reverse', 'sample_count',
    'sequence', 'sample_preopen', 'sample_future', 'repeated_time', 'window_short', 'sample_gap',
    'stale_pose', 'frame', 'nonfinite', 'nonunit', 'support_height', 'translation',
    'tilt', 'rotation', 'unsettled_position', 'unsettled_rotation', 'missing',
])
def test_admission_rejects_missing_or_unsafe_recovery_evidence(damage):
    data = evidence()
    if damage == 'policy':
        data['contract']['policy'] = 'relaxed'
    elif damage == 'spec_type':
        data['contract']['collision_policy_modified'] = 0
    elif damage == 'open_failure':
        data['open_result']['error_code'] = -5
    elif damage == 'open_promoted':
        data['open_result']['action_failure_promoted'] = True
    elif damage == 'wrong_stage':
        data['open_result']['stage'] = 'gripper_open'
    elif damage == 'status_type':
        data['open_result']['action_status'] = 4.
    elif damage == 'open_closed':
        data['open_result']['measured_feedback']['positions'][-1] = .024
    elif damage == 'open_stale':
        data['open_result']['measured_feedback']['receipt_age_s'] = .6
    elif damage.startswith('hand_'):
        if damage == 'hand_closed':
            data['hand_feedback']['positions'][-1] = .024
        elif damage == 'hand_moving':
            data['hand_feedback']['velocities'][0] = .03
        elif damage == 'hand_stale':
            data['hand_feedback']['header_age_s'] = .2
        else:
            data['hand_feedback']['joint_names'].reverse()
    elif damage.startswith('contact'):
        if damage == 'contact':
            data['released_contacts']['left'] = ['target_cube']
        else:
            data['released_contacts']['received_monotonic_s'] = 100.01 if damage == 'contact_stale' else 99.
    elif damage == 'deadline':
        data['admitted_monotonic_s'] = 103.1
    elif damage == 'clock_reverse':
        data['opened_monotonic_s'] = 101.
    elif damage == 'sample_count':
        data['samples'].pop()
    elif damage == 'sequence':
        data['samples'][-1]['sequence'] = data['samples'][-2]['sequence']
    elif damage == 'sample_preopen':
        data['samples'][0]['received_monotonic_s'] = 99.
    elif damage == 'sample_future':
        data['samples'][-1]['received_monotonic_s'] = 101.
    elif damage == 'repeated_time':
        data['samples'][-1]['received_monotonic_s'] = data['samples'][-2]['received_monotonic_s']
    elif damage == 'window_short':
        for i, sample in enumerate(data['samples']):
            sample['received_monotonic_s'] = 100.24+i*.01
    elif damage == 'sample_gap':
        data['samples'][0]['received_monotonic_s'] = 100.001
        data['samples'][1]['received_monotonic_s'] = 100.15
    elif damage == 'stale_pose':
        data['admitted_monotonic_s'] = 100.6
        data['released_contacts']['received_monotonic_s'] = 100.59
    elif damage == 'frame':
        data['samples'][-1]['pose']['frame_id'] = 'panda_hand'
    elif damage == 'nonfinite':
        data['samples'][-1]['pose']['position']['x'] = float('nan')
    elif damage == 'nonunit':
        data['samples'][-1]['pose']['orientation']['w'] = 0.
    elif damage in ('support_height', 'translation'):
        for sample in data['samples']:
            sample['pose']['position']['z' if damage == 'support_height' else 'x'] += .11
    elif damage in ('tilt', 'rotation'):
        import math
        axis = 'x' if damage == 'tilt' else 'z'
        for sample in data['samples']:
            sample['pose']['orientation'][axis] = math.sin(.1)
            sample['pose']['orientation']['w'] = math.cos(.1)
    elif damage == 'unsettled_position':
        data['samples'][0]['pose']['position']['x'] += .002
    elif damage == 'unsettled_rotation':
        import math
        data['samples'][0]['pose']['orientation'].update(z=math.sin(.02), w=math.cos(.02))
    elif damage == 'missing':
        del data['reference_pose']
    assert admission_errors(data)
    with pytest.raises(ValueError):
        admitted_world_pose(data)


@pytest.mark.parametrize('damage', ['stale', 'future', 'nan'])
def test_live_admission_cannot_reuse_a_historical_pass(damage):
    now = {'stale': 101., 'future': 100., 'nan': float('nan')}[damage]
    with pytest.raises(ValueError):
        admitted_world_pose(evidence(), now)


@pytest.mark.parametrize('damage', ['open', 'reference', 'time', 'movement'])
def test_release_identity_and_geometry_must_remain_stable_during_apply(damage):
    first, after = evidence(), evidence()
    if damage == 'open':
        after['open_result']['reason'] = 'different command'
    elif damage == 'reference':
        after['reference_pose']['position']['x'] += .0001
    elif damage == 'time':
        after['admitted_monotonic_s'] -= .001
    else:
        for sample in after['samples']:
            sample['pose']['position']['x'] += .002
    assert admission_errors(after) == []
    assert unchanged_release_errors(first, after)


def run_session(monkeypatch, fault=None, destination='present', release=None):
    monkeypatch.setattr('panda_manipulation.payload_contact_session.time.monotonic', lambda: 100.34)
    value, read, apply = node(), object(), object()
    if destination == 'missing':
        value.candidate.pop('desired_place_object_pose')
    elif destination == 'invalid':
        value.candidate['desired_place_object_pose'] = None
    session = PayloadContactSession(value, read, apply)
    server = scene()
    commands, continuation = [], []

    def service(client, request, success, failure, timeout_s):
        nonlocal server
        event = session.events[-1]
        if client is apply:
            commands.append(deepcopy(request))
            if 'recovery' in event:
                removal = request.scene.robot_state.attached_collision_objects
                assert len(removal) == 1 and removal[0].object.id == 'target_cube'
                assert removal[0].object.operation == bytes([1])
                assert len(request.scene.world.collision_objects) == 1
            server = deepcopy(event['expected'])
            success(ApplyPlanningScene.Response(success=not (fault == 'ack' and 'recovery' in event)))
        else:
            response = GetPlanningScene.Response()
            observed = deepcopy(server)
            if fault == 'readback' and 'recovery' in event and event['apply_acknowledged']:
                observed['world']['collision_objects'][0]['pose']['position']['x'] += .01
            set_message_fields(response.scene, ros_scene_fields(observed))
            success(response)
    value.call_place_precheck_service = service
    for phase in ('READY_WORLD', 'APPROACH_WORLD', 'ATTACHED_LIFT'):
        session.update(phase, lambda: None)
    count = 0

    def refresh():
        nonlocal count
        count += 1
        data = deepcopy(release) if release is not None else evidence()
        if fault == 'stale':
            data['admitted_monotonic_s'] = 100.1
        if fault == 'movement' and count == 2:
            for sample in data['samples']:
                sample['pose']['position']['x'] += .002
        return data
    session.rollback_failed_lift(deepcopy(release) if release is not None else evidence(),
                                 lambda: continuation.append(True), refresh)
    return value, session, commands, continuation


def test_measured_rollback_is_single_diff_acknowledged_and_read_back(monkeypatch):
    value, session, commands, continuation = run_session(monkeypatch)
    assert not value.failures and continuation == [True]
    assert session.phase == 'APPROACH_WORLD'
    assert session.expected['world']['collision_objects'][0]['pose']['position']['x'] == .53
    assert not session.expected['robot_state']['attached_collision_objects']
    for phase in ('ATTACHED_LIFT', 'ATTACHED_TRANSFER', 'ATTACHED_DESCENT', 'RELEASED_CLEARANCE', 'FINISHED_WORLD'):
        session.update(phase, lambda: None)
    result = dict(final_state='SUCCESS', payload_contact_policy=POLICY, payload_contact_events=session.events)
    assert python_readback_errors(result) == []
    damaged = deepcopy(result)
    damaged['payload_contact_events'][3]['recovery_after']['released_contacts']['right'] = ['target_cube']
    assert python_readback_errors(damaged)


def roundoff_release(scale=1.):
    data = evidence()
    raw = dict(x=2.884864501827266e-7, y=-1.6492098463808188e-7,
               z=-0.009798973097897776, w=0.9999519889105257)
    for sample in data['samples']:
        sample['pose']['orientation'] = {key: value*scale for key, value in raw.items()}
    return data


@pytest.mark.parametrize('scale', [1., -1., 1.+5e-5, 1.-5e-5])
def test_rollback_message_and_replay_share_exact_normalized_representation(monkeypatch, scale):
    data = roundoff_release(scale)
    original = deepcopy(data)
    measured = admitted_world_pose(data)
    canonical = admitted_scene_pose(data)
    assert canonical['orientation'] != measured['orientation']
    assert canonical['position'] == measured['position'] and canonical['frame_id'] == 'world'
    assert data == original
    value, session, commands, continuation = run_session(monkeypatch, release=data)
    assert not value.failures and continuation == [True]
    actual = session.expected['world']['collision_objects'][0]['pose']
    assert actual == {key: canonical[key] for key in ('position', 'orientation')}
    message = commands[-1].scene.world.collision_objects[0].pose
    assert {key: getattr(message.orientation, key) for key in ('x', 'y', 'z', 'w')} == canonical['orientation']
    assert session.events[-1]['recovery']['samples'][-1]['pose'] == measured
    for phase in ('ATTACHED_LIFT', 'ATTACHED_TRANSFER', 'ATTACHED_DESCENT', 'RELEASED_CLEARANCE', 'FINISHED_WORLD'):
        session.update(phase, lambda: None)
    result = dict(final_state='SUCCESS', payload_contact_policy=POLICY, payload_contact_events=session.events)
    assert python_readback_errors(result) == []


@pytest.mark.parametrize('damage', [
    'position_ulp', 'orientation_ulp', 'raw_orientation', 'antipodal', 'scaled',
    'frame', 'primitive_translation', 'primitive_rotation',
])
def test_normalized_rollback_replay_still_rejects_exact_message_tampering(monkeypatch, damage):
    import math
    value, session, commands, continuation = run_session(monkeypatch, release=roundoff_release())
    assert not value.failures and continuation == [True]
    for phase in ('ATTACHED_LIFT', 'ATTACHED_TRANSFER', 'ATTACHED_DESCENT', 'RELEASED_CLEARANCE', 'FINISHED_WORLD'):
        session.update(phase, lambda: None)
    result = dict(final_state='SUCCESS', payload_contact_policy=POLICY, payload_contact_events=deepcopy(session.events))
    event = result['payload_contact_events'][3]
    for key in ('expected', 'observed'):
        obj = event[key]['world']['collision_objects'][0]
        if damage == 'position_ulp':
            obj['pose']['position']['x'] = math.nextafter(obj['pose']['position']['x'], math.inf)
        elif damage == 'orientation_ulp':
            obj['pose']['orientation']['w'] = math.nextafter(obj['pose']['orientation']['w'], math.inf)
        elif damage == 'raw_orientation':
            obj['pose']['orientation'] = deepcopy(event['recovery']['samples'][-1]['pose']['orientation'])
        elif damage in ('antipodal', 'scaled'):
            obj['pose']['orientation'] = {axis: number*(-1. if damage == 'antipodal' else 1.+1e-6)
                                        for axis, number in obj['pose']['orientation'].items()}
        elif damage == 'frame':
            obj['header']['frame_id'] = 'panda_link0'
        elif damage == 'primitive_translation':
            obj['primitive_poses'][0]['position']['x'] = math.nextafter(0., 1.)
        else:
            obj['primitive_poses'][0]['orientation']['z'] = math.nextafter(0., 1.)
    errors = python_readback_errors(result)
    assert any('rollback' in error for error in errors)


@pytest.mark.parametrize('damage', ['frame', 'nonfinite', 'nonunit', 'stale', 'unsafe_height'])
def test_scene_serialization_does_not_bypass_measured_admission(damage):
    data = roundoff_release()
    if damage == 'frame':
        data['samples'][-1]['pose']['frame_id'] = 'panda_hand'
    elif damage in ('nonfinite', 'nonunit'):
        data['samples'][-1]['pose']['orientation']['w'] = float('nan') if damage == 'nonfinite' else 2.
    elif damage == 'stale':
        data['admitted_monotonic_s'] = 102.
    else:
        data['samples'][-1]['pose']['position']['z'] += .01
    with pytest.raises(ValueError):
        admitted_scene_pose(data)


@pytest.mark.parametrize('scale', [1.+5e-5, 1.-5e-5, -1.-5e-5, -1.+5e-5])
def test_recovery_rotation_distance_uses_unit_rotations_not_raw_component_length(scale):
    from panda_manipulation.payload_recovery import pose, rotation_distance
    data = roundoff_release(scale)
    value = data['samples'][-1]['pose']
    first = pose(value)
    canonical = pose(admitted_scene_pose(data))
    assert rotation_distance(first, canonical) < 1e-6


@pytest.mark.parametrize('scale', [1.+5e-5, 1.-5e-5])
@pytest.mark.parametrize('axis', ['x', 'z'])
@pytest.mark.parametrize('degrees', [4.999, 5.001])
def test_normalization_preserves_five_degree_tilt_and_reference_gates(scale, axis, degrees):
    import math
    data = evidence()
    half = math.radians(degrees)*.5
    q = dict(x=0., y=0., z=0., w=math.cos(half)*scale)
    q[axis] = math.sin(half)*scale
    for sample in data['samples']:
        sample['pose']['orientation'] = deepcopy(q)
    assert bool(admission_errors(data)) is (degrees > 5.)


@pytest.mark.parametrize('destination', ['missing', 'invalid'])
def test_measured_rollback_does_not_read_future_nominal_release_destination(monkeypatch, destination):
    value, session, commands, continuation = run_session(monkeypatch, destination=destination)
    assert not value.failures and continuation == [True]
    assert session.phase == 'APPROACH_WORLD'
    assert session.expected['world']['collision_objects'][0]['pose']['position']['x'] == .53
    assert not session.expected['robot_state']['attached_collision_objects']
    session.update('ATTACHED_LIFT', lambda: None)
    session.update('ATTACHED_TRANSFER', lambda: None)
    session.update('ATTACHED_DESCENT', lambda: None)
    count = len(commands)
    session.update('RELEASED_CLEARANCE', lambda: pytest.fail('invalid nominal release continued'))
    assert value.failures and len(commands) == count
    assert session.phase == 'ATTACHED_DESCENT'


@pytest.mark.parametrize('fault', ['ack', 'readback', 'movement', 'stale'])
def test_rollback_cannot_continue_on_failed_or_changed_evidence(monkeypatch, fault):
    value, session, commands, continuation = run_session(monkeypatch, fault)
    assert value.failures and not continuation
    assert session.phase == 'ATTACHED_LIFT'


@pytest.mark.parametrize('phase', [None, 'READY_WORLD', 'ATTACHED_TRANSFER', 'ATTACHED_DESCENT'])
def test_rollback_cannot_be_used_as_a_general_phase_escape(phase):
    value = node()
    session = PayloadContactSession(value, object(), object())
    session.phase = phase
    session.rollback_failed_lift(evidence(), lambda: pytest.fail('continued'), evidence)
    assert value.failures and not session.events


def test_frozen_replayer_binds_recovery_dependencies_without_current_source_imports(monkeypatch):
    import hashlib
    from pathlib import Path
    import sys
    import panda_manipulation
    root = Path(panda_manipulation.__file__).resolve().parents[3]
    sys.path.insert(0, str(root/'scripts'))
    try:
        from archive_hand_execution_checks import frozen_contact_checker
        modules = ('geometry', 'execution_scene_readback', 'shared_hand_execution',
                   'payload_recovery', 'shared_recovery', 'shared_payload_contact')
        blobs = {f'src/panda_manipulation/panda_manipulation/{name}.py':
                 (root/f'src/panda_manipulation/panda_manipulation/{name}.py').read_bytes() for name in modules}
        manifest = dict(files={name: hashlib.sha256(data).hexdigest() for name, data in blobs.items()})
        checker = frozen_contact_checker('recovery_test', manifest, lambda commit, name: blobs[name], False)
        value, session, commands, continuation = run_session(monkeypatch)
        for phase in ('ATTACHED_LIFT', 'ATTACHED_TRANSFER', 'ATTACHED_DESCENT', 'RELEASED_CLEARANCE', 'FINISHED_WORLD'):
            session.update(phase, lambda: None)
        result = dict(final_state='SUCCESS', payload_contact_policy=POLICY, payload_contact_events=session.events)
        assert checker(result) == []
        result['payload_contact_events'][3]['recovery']['contract']['sample_count'] = 1
        assert checker(result)
    finally:
        sys.path.pop(0)


def test_live_measurements_keep_bounded_distinct_full_poses_and_no_fake_header_stamps():
    data = evidence()
    measurements = RecoveryMeasurements()
    measurements.observe_pose(data['reference_pose'], 99.)
    for sample in data['samples']:
        measurements.observe_pose(sample['pose'], sample['received_monotonic_s'])
    contacts = data['released_contacts']
    measurements.observe_contacts(contacts['left'], contacts['right'], contacts['received_monotonic_s'])
    report = measurements.admission(data['open_result'], data['hand_feedback'], 100., 100.34)
    assert admission_errors(report) == []
    snapshot = measurements.snapshot()
    snapshot['samples'].clear()
    assert len(measurements.samples) == 11
    for i in range(100):
        measurements.observe_pose(data['reference_pose'], 101.+i*.01)
    assert len(measurements.samples) == 32 and measurements.sequence == 111


@pytest.mark.parametrize('damage', ['stale', 'duplicate_pose', 'nonunit', 'duplicate_contacts', 'malformed_contacts', 'missing_samples'])
def test_live_measurement_store_rejects_invalid_receipts_and_incomplete_release(damage):
    data, measurements = evidence(), RecoveryMeasurements()
    if damage == 'duplicate_pose':
        measurements.observe_pose(data['reference_pose'], 99.)
        with pytest.raises(ValueError):
            measurements.observe_pose(data['reference_pose'], 99.)
    elif damage == 'nonunit':
        data['reference_pose']['orientation']['w'] = 0.
        with pytest.raises(ValueError):
            measurements.observe_pose(data['reference_pose'], 99.)
    elif damage == 'duplicate_contacts':
        measurements.observe_contacts([], [], 99.)
        with pytest.raises(ValueError):
            measurements.observe_contacts([], [], 99.)
    elif damage == 'malformed_contacts':
        with pytest.raises(ValueError):
            measurements.observe_contacts('', [], 99.)
    else:
        for sample in data['samples'] if damage == 'stale' else []:
            measurements.observe_pose(sample['pose'], sample['received_monotonic_s'])
        with pytest.raises(ValueError):
            measurements.admission(data['open_result'], data['hand_feedback'], 100., 102.)


@pytest.mark.parametrize('invalid', [False, True])
def test_actual_pipeline_pose_callback_retains_orientation_or_fails_before_overwrite(invalid):
    from types import SimpleNamespace as NS
    from geometry_msgs.msg import Pose
    from test_placement_precheck import method
    pose_message = Pose()
    pose_message.position.x, pose_message.position.z = .52, .76
    pose_message.orientation.w = 0. if invalid else 1.
    measurements, failures = RecoveryMeasurements(), []
    value = NS(active=True, payload_recovery_measurements=measurements,
               latest_physical_target_pose=None, physical_target_reference_pose=None,
               finish_failed=failures.append)
    callback = method('on_physical_target_pose', Pose=Pose, time=NS(monotonic=lambda: 99.))
    callback(value, pose_message)
    if invalid:
        assert failures and value.latest_physical_target_pose is None and not measurements.samples
    else:
        assert not failures and value.latest_physical_target_pose == (.52, 0., .76)
        assert measurements.samples[-1]['pose']['orientation'] == dict(x=0., y=0., z=0., w=1.)


def test_existing_pipeline_recovery_remains_blocked_until_fault_motion_protocol_is_integrated():
    from types import SimpleNamespace as NS
    from test_placement_precheck import method
    failures, motions = [], []
    value = NS(payload_contact_session=NS(phase='ATTACHED_LIFT'), finish_failed=failures.append,
               recenter_recovery_poses=lambda: motions.append('recenter'))
    method('after_grasp_recovery_open', PAYLOAD_RECOVERY_POLICY='shared_failed_lift_recovery_v1')(value)
    assert failures and not motions


@pytest.mark.parametrize('damage', ['before', 'measured_pose', 'extra_rotation', 'unrelated_acm', 'phase_escape'])
def test_raw_rollback_replay_preserves_prior_owner_geometry_and_unrelated_permissions(monkeypatch, damage):
    value, session, commands, continuation = run_session(monkeypatch)
    for phase in ('ATTACHED_LIFT', 'ATTACHED_TRANSFER', 'ATTACHED_DESCENT', 'RELEASED_CLEARANCE', 'FINISHED_WORLD'):
        session.update(phase, lambda: None)
    result = dict(final_state='SUCCESS', payload_contact_policy=POLICY, payload_contact_events=deepcopy(session.events))
    event = result['payload_contact_events'][3]
    if damage == 'before':
        event['before']['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['x'] += .01
    elif damage == 'measured_pose':
        for key in ('expected', 'observed'):
            event[key]['world']['collision_objects'][0]['pose']['position']['x'] += .01
    elif damage == 'extra_rotation':
        for key in ('expected', 'observed'):
            event[key]['world']['collision_objects'][0]['primitive_poses'][0]['orientation'].update(z=1., w=0.)
    elif damage == 'unrelated_acm':
        for key in ('expected', 'observed'):
            matrix = event[key]['allowed_collision_matrix']
            i, j = matrix['entry_names'].index('panda_hand'), matrix['entry_names'].index('panda_link7')
            matrix['entry_values'][i]['enabled'][j] = False
            matrix['entry_values'][j]['enabled'][i] = False
    else:
        event['phase'] = 'READY_WORLD'
    assert python_readback_errors(result)
