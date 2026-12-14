import pytest

from check_measured_contact import measured_arm
from panda_manipulation.ik_consistency import ARM


def test_same_candidate_joint_feedback_must_be_fresh_and_stopped():
    names = [*ARM,'panda_finger_joint1','panda_finger_joint2']
    value = dict(names=names,positions=[0.]*7+[.04,.04],velocities=[0.]*9,
                 candidate_ros_ns=1_000_000_000,joint_stamp_ns=950_000_000,receipt_age_s=.02)
    event = dict(ros_ns=1_000_000_000)
    terminal = dict.fromkeys(ARM,0.)
    assert measured_arm(value,event,terminal)==[0.]*7
    with pytest.raises(ValueError,match='fresh'):
        measured_arm(dict(value,joint_stamp_ns=700_000_000),event,terminal)
    with pytest.raises(ValueError,match='stopped'):
        measured_arm(dict(value,velocities=[.03]+[0.]*8),event,terminal)
    with pytest.raises(ValueError,match='stopped'):
        measured_arm(dict(value,positions=[0.]*7+[.024,.024]),event,terminal)
