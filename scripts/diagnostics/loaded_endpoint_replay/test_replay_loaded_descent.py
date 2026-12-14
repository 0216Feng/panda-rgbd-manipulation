from math import cos, pi, sin

import pytest

from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose, relative_pose
from replay_loaded_descent import PLACE, descent_options, support_extent


@pytest.mark.parametrize('roll,extent', [(0.,.04),(pi/2,.025),(pi/4,(.04+.025)/2**.5)])
def test_support_extent_accounts_for_box_rotation(roll,extent):
    pose = dict(position=dict(x=.5,y=-.3,z=.25),
                orientation=dict(x=sin(roll/2),y=0.,z=0.,w=cos(roll/2)))
    assert support_extent(pose,[.05,.05,.08])==pytest.approx(extent)


def test_upright_paths_hold_the_box_center_during_high_reorientation():
    q = dict(x=sin(.035),y=0.,z=0.,w=cos(.035))
    box = dict(position=dict(x=.5,y=-.299,z=.278),orientation=q)
    hand = dict(position=dict(x=.5,y=-.264,z=.394),orientation=q)
    local = relative_pose(_pose(hand),_pose(box),'panda_hand')
    options = list(descent_options(hand,box,support_extent(box,[.05,.05,.08])))
    assert options[0][2]<0.
    for _, goal, clearance, path in options[2:]:
        high,low = [compose_pose(_pose(pose),local,'panda_link0') for pose in path]
        assert list(high.position.as_dict().values()) == pytest.approx(list(box['position'].values()))
        assert list(low.position.as_dict().values()) == pytest.approx(PLACE)
        assert goal==PLACE and clearance==.001
        assert low.orientation.x == pytest.approx(0.)
        assert low.orientation.y == pytest.approx(0.)
