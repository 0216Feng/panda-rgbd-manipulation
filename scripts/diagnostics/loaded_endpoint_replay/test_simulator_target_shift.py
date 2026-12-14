from copy import deepcopy

import pytest

from audit_simulator_target_shift import validate_shift
from simulator_target_shift import ENTITY, SERVICE, offset_pose, shifted_as_requested
from panda_manipulation.ik_consistency import ARM


def test_displacement_audit_requires_motion_feedback_and_new_endpoint_window():
    pose = dict(position=dict(x=.54,y=.1,z=.76),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    shifted = offset_pose(pose)
    assert shifted_as_requested(pose,shifted)
    assert not shifted_as_requested(pose,pose)
    fingers = {'panda_finger_joint1':.04,'panda_finger_joint2':.04}
    before = dict(pose=pose,received_monotonic_s=1.)
    request = dict(entity=ENTITY,service=SERVICE,simulation_only=True,pose=shifted,before=before,
                   stationary=dict(positions=dict.fromkeys(ARM,0.)|fingers,
                       velocities=dict.fromkeys((*ARM,*fingers),0.),stamp_s=2.))
    samples = [dict(pose=shifted,received_monotonic_s=t) for t in (2.,3.,4.)]
    reply = dict(samples=samples,acknowledged=True,verified_ros_ns=3_000_000_000,used_for_control=False)
    approach = dict(final=dict(stamp_s=1.9),gazebo_before=before,gazebo_after=samples[-1])
    assert validate_shift(request,reply,approach,4_000_000_000)['y'] == pytest.approx(.006)
    with pytest.raises(ValueError,match='later sensor window'):
        validate_shift(request,reply,approach,3_000_000_000)
    moving = deepcopy(request)
    moving['stationary']['velocities'][ARM[0]] = .03
    with pytest.raises(ValueError,match='stopped open-hand feedback'):
        validate_shift(moving,reply,approach,4_000_000_000)
