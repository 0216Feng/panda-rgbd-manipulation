"""The shared placement center is not the already-offset hand waypoint."""

from copy import deepcopy
from math import sqrt
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3, compose_pose, pose_from_dict
from panda_manipulation.placement_precheck import placement_object_goal, placement_precheck_request
from panda_manipulation.pick_plan_pipeline import payload_compensated_place_pose
from panda_manipulation.shared_grasp_candidates import shared_payload
from test_placement_precheck import method


def payload():
    return shared_payload(PoseSpec('panda_link0', Vector3(.52, 0., .04055), Quaternion(0., 0., 0., 1.)),
                          PoseSpec('panda_link0', Vector3(.45, -.08, .041), Quaternion(0., 0., 0., 1.)))


@pytest.mark.parametrize('index', range(24))
def test_all_shared_hand_goals_place_the_object_at_the_literal_center(index):
    data = payload()
    candidate, contract = data['candidates'][index], data['shared_grasp_contract']
    original = deepcopy(data)
    desired = placement_object_goal(candidate, .008, contract)
    hand = payload_compensated_place_pose(desired, candidate['object_in_hand_pose'])
    actual = compose_pose(pose_from_dict(hand), pose_from_dict(candidate['object_in_hand_pose']), 'panda_link0')
    assert (actual.position.x, actual.position.y, actual.position.z) == pytest.approx((.45, -.08, .041), abs=1e-10)
    assert hand['position'] == pytest.approx(candidate['place_pose']['position'], abs=1e-10)
    assert actual.orientation.w == pytest.approx(1., abs=1e-10)
    assert data == original


@pytest.mark.parametrize('change', ['missing', 'schema', 'policy', 'frame', 'nan', 'orientation', 'id'])
def test_shared_placement_cannot_silently_fall_back_to_legacy(change):
    data = payload()
    candidate, contract = data['candidates'][8], data['shared_grasp_contract']
    if change == 'missing':
        contract = None
    elif change == 'schema':
        contract['schema_version'] = True
    elif change == 'policy':
        contract['policy'] = 'legacy'
    elif change == 'frame':
        contract['place_center']['frame_id'] = 'world'
    elif change == 'nan':
        contract['place_center']['position']['x'] = float('nan')
    elif change == 'orientation':
        contract['place_center']['orientation']['x'] = .1
    else:
        candidate['candidate_id'] = 'other'
    with pytest.raises(ValueError):
        placement_object_goal(candidate, .008, contract)


def test_legacy_placement_semantics_are_unchanged():
    candidate = payload()['candidates'][8]
    candidate.pop('shared_grasp_policy')
    desired = placement_object_goal(candidate, .008)
    assert desired['position']['x'] == candidate['place_pose']['position']['x']
    assert desired['position']['z'] == pytest.approx(.04855)
    assert desired['orientation'] == candidate['place_pose']['orientation']


def test_actual_after_lift_uses_shared_center_once():
    data = payload()
    candidate = data['candidates'][8]
    original = deepcopy(candidate)
    calls, steps, failures = [], [], []
    node = NS(candidate=candidate, shared_grasp_contract=data['shared_grasp_contract'],
              payload_place_compensation_applied=False, place_object_clearance_m=.008,
              use_ompl_for_place=False, after_place_descent=object(), finish_failed=failures.append,
              record_step=lambda *args: steps.append(args), plan_cartesian_step=lambda *args: calls.append(args))
    invoke = method('after_lift', deepcopy=deepcopy, sqrt=sqrt, placement_object_goal=placement_object_goal,
                    payload_compensated_place_pose=payload_compensated_place_pose)
    node.with_payload_contacts = lambda phase, next_: next_()
    body = method('after_lift_contact', deepcopy=deepcopy, sqrt=sqrt, placement_object_goal=placement_object_goal,
                  payload_compensated_place_pose=payload_compensated_place_pose)
    node.after_lift_contact = lambda: body(node)
    invoke(node)
    assert not failures and calls[0][0:2] == ('cartesian_to_place', 'place_pose')
    assert candidate['place_pose']['position'] == pytest.approx(original['place_pose']['position'], abs=1e-10)
    assert candidate['desired_place_object_pose']['position'] == dict(x=.45, y=-.08, z=.041)
    assert node.payload_place_compensation_m < 1e-10
    invoke(node)
    assert len(steps) == 1 and len(calls) == 2


def test_actual_placement_ik_request_uses_same_shared_center():
    msgs = pytest.importorskip('moveit_msgs.msg')
    data = payload()
    candidate = data['candidates'][8]
    seed = msgs.RobotState()
    seed.joint_state.name = [f'panda_joint{i}' for i in range(1, 8)]
    seed.joint_state.position = [0.] * 7
    request = placement_precheck_request(candidate, seed, [.05, .05, .08], 'panda_arm', 'panda_hand', .024, .008,
                                         shared_contract=data['shared_grasp_contract'])
    goal = request.ik_request.pose_stamped.pose
    assert (goal.position.x, goal.position.y, goal.position.z) == pytest.approx(
        tuple(candidate['place_pose']['position'][axis] for axis in ('x', 'y', 'z')), abs=1e-10)
    assert request.ik_request.avoid_collisions is True
