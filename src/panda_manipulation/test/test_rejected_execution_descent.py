from copy import deepcopy
import json
from time import monotonic
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.rejected_execution_descent import (
    RejectedExecutionDescent, measured_scene_state,
)
from test_placement_precheck import method


NAMES = [f"panda_joint{i}" for i in range(1, 8)] + [
    "panda_finger_joint1", "panda_finger_joint2"]


def plain_state():
    return NS(joint_state=NS(name=NAMES[:], position=[0.] * 7 + [.024, .024],
                            velocity=[1.], effort=[float('nan')]),
              attached_collision_objects=['payload'], is_diff=True)


def test_measured_seed_preserves_scene_attachment_without_mutation():
    scene, measured = plain_state(), plain_state()
    measured.attached_collision_objects = []
    original_scene, original_measured = deepcopy(scene), deepcopy(measured)
    state = measured_scene_state(scene, measured)
    assert state.attached_collision_objects == ['payload']
    assert state.joint_state.position == measured.joint_state.position
    assert state.joint_state.effort == state.joint_state.velocity == []
    assert state.is_diff is False
    assert scene.attached_collision_objects == original_scene.attached_collision_objects
    assert measured.joint_state.velocity == original_measured.joint_state.velocity


@pytest.mark.parametrize('bad', ['finger_missing', 'arm_missing', 'duplicate', 'mismatch', 'nan', 'infinity'])
def test_incomplete_or_nonfinite_measured_seed_is_rejected(bad):
    state = plain_state()
    if bad in ('finger_missing', 'arm_missing'):
        i = -1 if bad == 'finger_missing' else 0
        state.joint_state.name.pop(i)
        state.joint_state.position.pop(i)
    elif bad == 'duplicate':
        state.joint_state.name[-1] = state.joint_state.name[-2]
    elif bad == 'mismatch':
        state.joint_state.position.pop()
    else:
        state.joint_state.position[0] = float('nan' if bad == 'nan' else 'inf')
    with pytest.raises(ValueError):
        measured_scene_state(state, state)


@pytest.fixture
def graph():
    msgs = pytest.importorskip('moveit_msgs.msg')
    srv = pytest.importorskip('moveit_msgs.srv')
    geometry = pytest.importorskip('geometry_msgs.msg')
    measured = msgs.RobotState()
    measured.joint_state.name = NAMES[:]
    measured.joint_state.position = [0.] * 7 + [.024, .024]
    scene = msgs.PlanningScene()
    payload = msgs.AttachedCollisionObject()
    payload.link_name, payload.object.id = 'panda_hand', 'target_cube'
    payload.touch_links = ['panda_leftfinger', 'panda_rightfinger']
    scene.robot_state.attached_collision_objects = [payload]
    table = msgs.CollisionObject()
    table.id = 'table'
    scene.world.collision_objects = [table]
    scene.allowed_collision_matrix.entry_names = ['target_cube', 'table']
    row = msgs.AllowedCollisionEntry()
    row.enabled = [True, False]
    scene.allowed_collision_matrix.entry_values = [deepcopy(row), deepcopy(row)]
    requests, pending, reports = [], [], []

    def bounded(client, request, success, failure, timeout_s):
        assert timeout_s == 2.0
        requests.append((client, request))
        pending.append((success, failure))

    node = NS(group_name='panda_arm', end_effector_link='panda_hand',
              latest_joint_state=measured.joint_state,
              latest_joint_state_received_monotonic_s=monotonic(), precheck_scene_client='scene',
              diagnostic_ik_client='ik', diagnostic_validity_client='validity',
              to_pose_stamped=lambda target: geometry.PoseStamped(),
              call_place_precheck_service=bounded)
    probe = RejectedExecutionDescent(node, 'cartesian_place_descent_stage_6_of_6',
                                    dict(frame_id='panda_link0'), 'fraction=0.500', reports.append)
    return NS(msgs=msgs, srv=srv, scene=scene, measured=measured, node=node,
              probe=probe, pending=pending, requests=requests, reports=reports)


def receive_scene(g):
    response = g.srv.GetPlanningScene.Response()
    response.scene = g.scene
    g.pending[0][0](response)


def receive_ik(g, code=1, mutation=None):
    response = g.srv.GetPositionIK.Response()
    response.error_code.val = code
    response.solution = deepcopy(g.measured)
    response.solution.joint_state.position = [.1] * 9
    if mutation:
        mutation(response.solution.joint_state)
    g.pending[1][0](response)


@pytest.mark.parametrize('valid', [True, False])
def test_real_ros_requests_keep_measured_fingers_and_live_attachments(graph, valid):
    g = graph
    g.probe.start()
    assert g.requests[0][0] == 'scene'
    receive_scene(g)
    ik = g.requests[1][1].ik_request
    assert ik.avoid_collisions is False and ik.timeout.sec == 1
    assert ik.robot_state.attached_collision_objects[0].object.id == 'target_cube'
    assert list(ik.robot_state.joint_state.position[-2:]) == [.024, .024]
    receive_ik(g)
    check = g.requests[2][1]
    assert check.group_name == '' and check.robot_state.is_diff is False
    assert check.robot_state.attached_collision_objects[0].object.id == 'target_cube'
    assert list(check.robot_state.joint_state.position) == [.1] * 7 + [.024, .024]
    response = g.srv.GetStateValidity.Response()
    response.valid = valid
    if not valid:
        contact = g.msgs.ContactInformation()
        contact.contact_body_1, contact.contact_body_2 = 'target_cube', 'table'
        contact.depth = .003
        response.contacts = [contact]
    g.pending[2][0](response)
    report = g.reports[0]
    assert report['original_failure_reason'] == 'fraction=0.500'
    assert report['endpoint_only'] and not report['scene_transactionally_locked']
    assert report['executed'] is report['collision_policy_modified'] is False
    assert report['endpoint_valid'] is valid
    assert report['scene_snapshot']['allowed_collision_matrix']['entry_values'][0]['enabled'] == [True, False]
    if not valid:
        assert report['contacts'] == [dict(body_1='target_cube', body_2='table', depth_m=.003)]
    json.dumps(report, allow_nan=False)
    assert len(g.requests) == 3
    assert list(g.measured.joint_state.position[-2:]) == [.024, .024]


@pytest.mark.parametrize('stage', range(3))
def test_timeout_or_unavailable_service_completes_once_and_ignores_late_response(graph, stage):
    g = graph
    g.probe.start()
    if stage >= 1:
        receive_scene(g)
    if stage == 2:
        receive_ik(g)
    g.pending[stage][1]('service response timed out')
    g.pending[stage][0](None)
    g.probe.finish('second failure')
    assert len(g.reports) == 1
    assert g.reports[0]['reason'] == 'service response timed out'
    assert len(g.requests) == stage + 1


@pytest.mark.parametrize('code', [-31, -1])
def test_no_ik_does_not_request_validity_or_execution(graph, code):
    g = graph
    g.probe.start()
    receive_scene(g)
    receive_ik(g, code)
    assert len(g.requests) == 2 and len(g.reports) == 1
    assert g.reports[0]['ik_error_code'] == code


@pytest.mark.parametrize('bad', ['nan', 'missing', 'duplicate', 'mismatch'])
def test_malformed_ik_fails_observation_without_changing_task(graph, bad):
    g = graph
    g.probe.start()
    receive_scene(g)
    def mutate(joint):
        if bad == 'nan':
            joint.position[0] = float('nan')
        elif bad == 'missing':
            joint.name, joint.position = joint.name[1:], list(joint.position[1:])
        elif bad == 'duplicate':
            joint.name[0] = joint.name[1]
        else:
            joint.position.pop()
    receive_ik(g, mutation=mutate)
    assert len(g.requests) == 2
    assert g.reports[0]['reason'].startswith('diagnostic response invalid:')
    assert g.reports[0]['original_failure_reason'] == 'fraction=0.500'


def test_missing_measurements_never_uses_home_seed(graph):
    g = graph
    g.node.latest_joint_state = None
    g.probe.start()
    assert not g.requests
    assert 'no home fallback' in g.reports[0]['reason']


@pytest.mark.parametrize('age', [.501, -1., float('nan'), float('inf')])
def test_stale_or_invalid_receipt_time_cannot_seed_the_diagnostic(graph, monkeypatch, age):
    from panda_manipulation import rejected_execution_descent
    g = graph
    monkeypatch.setattr(rejected_execution_descent, 'monotonic', lambda: 12.)
    g.node.latest_joint_state_received_monotonic_s = 12. - age
    g.probe.start()
    assert not g.requests and len(g.reports) == 1
    assert 'receipt age' in g.reports[0]['reason']
    json.dumps(g.reports[0], allow_nan=False)


@pytest.mark.parametrize('enable_held_dispatch', [False, True])
def test_joint_callback_records_receipt_wall_time_without_changing_feedback(enable_held_dispatch):
    import time
    message = object()
    receipts = []
    node = NS(waiting_for_joint_state=False, enable_held_dispatch=enable_held_dispatch,
              held_dispatch_inputs=NS(joint=lambda msg, received: receipts.append((msg, received))))
    before = monotonic()
    method('on_joint_state', JointState=object, time=time)(node, message)
    assert before <= node.latest_joint_state_received_monotonic_s <= monotonic()
    assert node.latest_joint_state is message
    if enable_held_dispatch:
        assert len(receipts) == 1 and receipts[0][0] is message
        assert receipts[0][1] / 1e9 == node.latest_joint_state_received_monotonic_s
    else:
        assert not receipts


def test_seed_is_frozen_before_asynchronous_scene_read(graph):
    g = graph
    g.probe.start()
    g.measured.joint_state.position = [1.] * 9
    receive_scene(g)
    assert list(g.requests[1][1].ik_request.robot_state.joint_state.position) == [0.] * 7 + [.024, .024]


@pytest.mark.parametrize('contact_prefix,error_code', [(False, 1), (False, -31), (True, 1)])
def test_actual_cartesian_callback_only_diagnoses_after_existing_recoveries(contact_prefix, error_code):
    calls, steps, failures = [], [], []
    node = NS(required_cartesian_fraction=lambda step: .98,
              cartesian_retry_used={'cartesian_place_descent_stage_6_of_6': True},
              try_execute_pre_grasp_alignment_prefix=lambda *args: False,
              try_execute_contact_prefix=lambda *args: contact_prefix,
              should_try_pre_grasp_alignment_recovery=lambda step: False,
              should_try_approach_recovery=lambda step: False,
              should_try_equivalent_grasp_orientation=lambda step: False,
              record_step=lambda *args: steps.append(args), finish_failed=failures.append,
              fail_cartesian_with_diagnostic=lambda *args: calls.append(args))
    response = NS(fraction=.5, error_code=NS(val=error_code))
    method('on_cartesian_result')(node, NS(result=lambda: response),
                                  'cartesian_place_descent_stage_6_of_6', 'place_pose', object())
    assert not failures
    if contact_prefix:
        assert not calls and not steps
    else:
        assert calls == [('cartesian_place_descent_stage_6_of_6', 'place_pose',
                          f'fraction=0.500, required=0.980, moveit_error_code={error_code}')]
        assert len(steps) == 1 and steps[0][1] is False


@pytest.mark.parametrize('enabled,step', [(False, 'cartesian_place_descent_stage_6_of_6'),
                                        (True, 'cartesian_approach'), (True, 'cartesian_place_descent_stage_6_of_6')])
def test_pipeline_integration_keeps_original_failure_and_defaults_unchanged(enabled, step):
    failures, reports, probes = [], [], []
    class Probe:
        def __init__(self, node, actual_step, target, original, completed):
            probes.append((actual_step, target, original))
            self.completed = completed
        def start(self):
            self.completed(dict(executed=False, reason='endpoint invalid'))
    node = NS(candidate={'place_pose': 'target'},
              get_parameter=lambda name: NS(value=enabled), finish_failed=failures.append,
              get_logger=lambda: NS(info=reports.append))
    method('fail_cartesian_with_diagnostic', RejectedExecutionDescent=Probe, json=json)(
        node, step, 'place_pose', 'fraction=0.500, required=0.980')
    assert failures == [f'{step}: fraction=0.500, required=0.980']
    if enabled and step.startswith('cartesian_place_descent'):
        assert len(probes) == len(reports) == 1
        assert node.rejected_execution_descent_diagnostics[0]['executed'] is False
    else:
        assert not probes and not reports
