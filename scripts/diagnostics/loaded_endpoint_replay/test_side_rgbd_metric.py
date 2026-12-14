import numpy as np
import pytest
from pathlib import Path
from side_rgbd_metric import HALF, derive_world, fit


def test_partial_faces_recover_the_center_without_centroid():
    center = np.array([.54,.1,.041])
    points = []
    for axis in range(3):
        for index in range(25):
            row = center + np.array([.002+(index//5)*.002,.002+(index%5)*.002,.006+(index%5)*.002])
            other = [k for k in range(3) if k != axis]
            row[other] = center[other] + np.array([.002+(index//5)*.002,.003+(index%5)*.002])
            row[axis] = center[axis]+HALF[axis]
            points.append(row)
    fitted = fit(np.array(points), center+.001)
    assert fitted['valid']
    assert fitted['center_m'] == pytest.approx(center)


def test_missing_depth_support_stays_invalid():
    assert not fit(np.ones((18,3)),[.54,.1,.041])['valid']
    assert not fit(np.ones((50,3)),[.54,.1,.041])['valid']


def test_vertical_surface_cannot_masquerade_as_top():
    x,y,z = .54,.1,.041
    points = np.array([[x+.025,y+a,z+b] for a in np.linspace(0,.02,12) for b in np.linspace(.018,.039,12)]
                      + [[x+a,y+.025,z+b] for a in np.linspace(0,.02,12) for b in np.linspace(.018,.039,12)])
    assert not fit(points,[x,y,z])['valid']


def test_elevated_sensor_changes_no_collision_geometry(tmp_path):
    pkg = Path('src/panda_manipulation')
    world = pkg/'worlds/panda_table.sdf'
    original = world.read_bytes()
    output, report = derive_world(world,tmp_path,pkg/'urdf/panda_gz.urdf.xacro','elevated')
    assert world.read_bytes() == original
    assert b'elevated_side_metric_camera' in output.read_bytes()
    assert report['profile'] == 'elevated' and report['collision_geometry_unchanged']
    offset = np.array([.54,.10,.80])-np.array(report['world_sensor_pose_xyzrpy'][:3])
    assert np.array(report['camera_to_base_rotation'])[:,0] == pytest.approx(offset/np.linalg.norm(offset))


def test_nonred_top_depth_support_is_limited_to_the_reference_footprint():
    center = np.array([.54,.1,.04])
    grid = np.linspace(-.015,.015,9)
    sides = np.array([[.025,u,v] for u in grid for v in grid] +
                     [[u,.025,v] for u in grid for v in grid]) + center
    top = np.array([[u,v,.04] for u in grid for v in grid])+center
    assert not fit(sides,center)['valid']
    assert not fit(sides,center,top+[.05,0.,0.])['valid']
    assert fit(sides,center,top)['center_m'] == pytest.approx(center)
