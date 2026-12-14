import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from shared_grasp_search import grasp_goals


@pytest.mark.parametrize('yaw',[0.,90.,180.,270.])
def test_pick_and_place_share_grasp_and_keep_closing_axis(yaw):
    rotation=Rotation.from_euler('ZYX',[yaw,23.,180.],degrees=True)
    place=np.array([.5,-.3,.041]);pick=np.array([.54,.1,.04])
    hand=np.r_[place+rotation.apply([0.,0.,-.115]),rotation.as_quat()]
    zero=grasp_goals(hand,pick,place,[0.,0.,0.])
    assert zero[1]==pytest.approx(hand)
    angle,lateral,height=.13,.007,-.011
    a,b=grasp_goals(hand,pick,place,[angle,lateral,height])
    assert a[:3]-pick==pytest.approx(b[:3]-place)
    assert a[3:]==pytest.approx(b[3:])
    closing=rotation.as_matrix()[:,1]
    assert Rotation.from_quat(a[3:]).as_matrix()[:,1]==pytest.approx(closing)
    rotated=grasp_goals(hand,pick,place,[angle,0.,0.])[1]
    assert np.dot(b[:3]-rotated[:3],closing)==pytest.approx(0.)
    assert b[2]-rotated[2]==pytest.approx(height)


def test_non_face_closing_axis_is_refused():
    hand=np.r_[[.5,-.3,.14],Rotation.from_euler('x',60,degrees=True).as_quat()]
    with pytest.raises(ValueError,match='closing axis'):
        grasp_goals(hand,np.zeros(3),np.ones(3),[0.,0.,0.])
