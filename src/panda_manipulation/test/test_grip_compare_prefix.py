from copy import deepcopy

import pytest

from panda_manipulation.grasp_ik_prior import envelope
from panda_manipulation.grip_compare_prefix import POLICY, require_combined, trajectory, validate, verify_arm
from panda_manipulation.home_feedback import HOME
from panda_manipulation.preclose_approach import ARM
from test_grip_compare_prior import fixture as seed_fixture


def test_fixed_geometry_requires_its_seed_and_finite_bounded_waypoints():
    _,seed=seed_fixture()
    body=dict(policy=POLICY,seed_prior_id=seed['prior_id'],joint_names=list(ARM),
        origin_result_sha256='a'*64,origin_command_sha256='b'*64,target=seed['body']['grasp_pose'],
        positions=[HOME[:],[.1,*HOME[1:]]])
    value=validate(envelope(body),seed)
    path=trajectory(value).joint_trajectory
    assert list(path.points[0].positions)==HOME
    assert list(path.points[-1].positions)==body['positions'][-1]
    with pytest.raises(ValueError,match='seeded task'):
        validate(value,None)
    malformed=deepcopy(body)
    malformed['positions'][1][0]=20.
    with pytest.raises(ValueError,match='bounded Panda arm'):
        validate(envelope(malformed),seed)


@pytest.mark.parametrize('change,length',[ (0,0.),(1,0.),(0,.001) ])
def test_split_never_increases_transfer_limits(change,length):
    a=dict(duration_ns=10_000_000_000,joint_path_rad=1.)
    b=dict(duration_ns=30_000_000_000+change,joint_path_rad=3.5+length)
    if change or length:
        with pytest.raises(ValueError,match='original transfer limits'):
            require_combined(a,b)
    else:
        require_combined(a,b)


def test_prefix_start_and_end_require_measured_arm_match():
    verify_arm(HOME,HOME)
    with pytest.raises(ValueError,match='measured arm differs'):
        verify_arm([.002,*HOME[1:]],HOME)
