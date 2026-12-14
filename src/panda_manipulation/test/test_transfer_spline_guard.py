from copy import deepcopy

from moveit_msgs.msg import Constraints, OrientationConstraint
from panda_manipulation_cpp.srv import RetimeArmTrajectory
import pytest

from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation import transfer_spline_guard as guard
from test_payload_prediction import fixture as prediction_fixture
from test_shared_arm_timing import fixture as timing_fixture


def fixture():
    _, _, scene = prediction_fixture('ATTACHED_TRANSFER')
    _, timing = timing_fixture('ATTACHED_TRANSFER')
    constraint = OrientationConstraint(link_name='panda_hand', weight=1.)
    constraint.header.frame_id = 'panda_link0'
    constraint.orientation.w = 1.
    request = guard.request_for(timing.trajectory, Constraints(orientation_constraints=[constraint]))
    response = RetimeArmTrajectory.Response(valid=True, reason=guard.PASS_REASON, arm_timing_policy=guard.POLICY,
        timing_phase=request.phase, trajectory=deepcopy(timing.trajectory), wall_time_s=.02, validated_samples=3,
        path_constraints_checked=True, source_scope=scene.predicted_scope, command_clearance_policy='phase_world_clearance_v1',
        minimum_world_clearance_m=.007, clearance_samples=3, clearance_robot_body='panda_link6',
        clearance_world_object='obstacle', clearance_wall_time_s=.01)
    return request, response, scene_snapshot(scene.predicted_scope)


def test_spline_verdict_binds_exact_command_and_real_sampling_rule():
    request, response, scene = fixture()
    evidence = guard.response_evidence(request, response, scene)
    assert evidence['policy'] == guard.POLICY and evidence['duration_ns'] == 2_000_000_000
    assert evidence['clearance']['sampling_rule'] == 'transfer_spline_knots_and_midpoints_v1'
    assert evidence['retimed'] is False and evidence['sampled_scene_only'] is True


@pytest.mark.parametrize('damage', ['digest', 'phase', 'retimed', 'sample_count', 'scene', 'clearance', 'negative'])
def test_spline_reply_fails_closed(damage):
    request, response, scene = fixture()
    if damage == 'digest':
        response.trajectory.joint_trajectory.points[-1].time_from_start.nanosec = 1
    elif damage == 'phase':
        response.timing_phase = 'ATTACHED_DESCENT'
    elif damage == 'retimed':
        response.timing_applied = True
    elif damage == 'sample_count':
        response.validated_samples = 2
    elif damage == 'scene':
        scene['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['z'] += .001
    elif damage == 'clearance':
        response.minimum_world_clearance_m = .006
    else:
        response.valid = False
    with pytest.raises(ValueError):
        guard.response_evidence(request, response, scene)
