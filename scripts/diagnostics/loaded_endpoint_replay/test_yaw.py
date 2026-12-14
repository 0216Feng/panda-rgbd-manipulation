from copy import deepcopy

import pytest

from run import upright_hand_waypoint


def pose(x, y, z):
    return dict(position=dict(x=x, y=y, z=z), orientation=dict(x=0., y=0., z=0., w=1.))


def fixture():
    center = dict(pose(.5, -.3, .041), frame_id='panda_link0')
    request = dict(header=dict(frame_id='panda_link0'), waypoints=[pose(.4, -.3, .141)],
                   payload=dict(id='target_cube', header=dict(frame_id='panda_hand'),
                                pose=pose(0., 0., 0.), primitive_poses=[pose(.1, 0., -.1)],
                                primitives=[dict(type=1, dimensions=[.05, .05, .08])]))
    return request, center


@pytest.mark.parametrize('yaw,expected', [(0, (.4, -.3)), (90, (.5, -.4)),
                                          (180, (.6, -.3)), (270, (.5, -.2))])
def test_rotates_about_payload_not_hand(yaw, expected):
    request, center = fixture()
    before = deepcopy(request)
    waypoint = upright_hand_waypoint(request, center, yaw)
    assert tuple(waypoint['position'][k] for k in 'xy') == pytest.approx(expected)
    assert waypoint['position']['z'] == pytest.approx(.141)
    assert request == before
    if yaw == 0:
        assert waypoint == request['waypoints'][0] and waypoint is not request['waypoints'][0]


@pytest.mark.parametrize('fault', ['not_square', 'yaw', 'wrong_center', 'wrong_frame', 'tilted'])
def test_rejects_changes_to_frozen_geometry(fault):
    request, center = fixture()
    yaw = 90
    if fault == 'not_square':
        request['payload']['primitives'][0]['dimensions'][1] = .06
    elif fault == 'yaw':
        yaw = 30
    elif fault == 'wrong_center':
        center['position']['x'] += .001
    elif fault == 'wrong_frame':
        request['header']['frame_id'] = 'world'
    elif fault == 'tilted':
        center['orientation'] = dict(x=1., y=0., z=0., w=0.)
    with pytest.raises(ValueError):
        upright_hand_waypoint(request, center, yaw)
