from copy import deepcopy
from math import sqrt

import pytest

from yaw_footprint import admit_footprint


def box(name, xyz, size):
    return dict(id=name, pose_xyz=xyz, size=size)


def scene():
    return dict(frame_id='panda_link0', boxes=[
        box('table', [0., 0., -.05], [1., 1., .1]),
        box('target_cube', [0., 0., .04], [.05, .05, .08]),
        box('barrier', [.3, .3, .1], [.1, .1, .2]),
    ], planes=[dict(id='ground', pose_xyz=[0., 0., -.1], coefficients=[0., 0., 1., 0.])])


@pytest.mark.parametrize('yaw', (45, 135, 225, 315))
def test_intermediate_yaw_footprint_enlarges_upright_projection(yaw):
    result = admit_footprint(scene(), [0., 0., .041], yaw)
    assert result['support_margin_xy_m'] == pytest.approx([.5-sqrt(2)*.025]*2)
    assert result['table_gap_m'] == pytest.approx(.001)
    assert result['separating_axis_gap_m']['ground'] == pytest.approx(.101)
    assert result['separating_axis_gap_m']['barrier'] > 0


@pytest.mark.parametrize('fault', ('outside_table', 'hits_table', 'hits_box', 'hits_plane', 'wrong_angle', 'wrong_shape'))
def test_rejects_unsupported_or_intersecting_rotated_payload(fault):
    world = deepcopy(scene())
    center = [0., 0., .041]
    yaw = 45
    if fault == 'outside_table':
        center[0] = .465
    elif fault == 'hits_table':
        center[2] = .039
    elif fault == 'hits_box':
        world['boxes'][2]['pose_xyz'] = [.07, 0., .041]
    elif fault == 'hits_plane':
        world['planes'][0]['pose_xyz'][2] = .002
    elif fault == 'wrong_angle':
        yaw = 90
    else:
        world['boxes'][1]['size'][1] = .06
    with pytest.raises(ValueError):
        admit_footprint(world, center, yaw)


def test_oblique_axis_proves_separation_when_bounding_boxes_overlap():
    world = scene()
    world['boxes'][2] = box('barrier', [.034, .034, .041], [.01, .01, .08])
    result = admit_footprint(world, [0., 0., .041], 45)
    assert result['separating_axis_gap_m']['barrier'] == pytest.approx(.029*sqrt(2)-.025)
