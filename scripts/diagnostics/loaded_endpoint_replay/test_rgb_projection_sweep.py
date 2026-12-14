import numpy as np
import pytest

from audit_rgb_projection_sweep import decompose, image_projection, same_layout, silhouette_center, silhouette_centroid


def test_counterfactual_separates_pixel_plane_and_fixed_bias():
    k = np.array([[400.,0,320],[0,400,240],[0,0,1]])
    t = np.array([0.,0.,1.])
    r = np.diag([1.,-1.,-1.])
    top = np.array([.1,.2,.1])
    uv = image_projection(top,k,t,r) + [2.,-3.]
    result = decompose(uv,top,k,t,r,np.array([-.002,.001]),.08)
    assert result['observed_pixel_term_xy_m'] == pytest.approx([.0045,.00675])
    assert result['plane_term_xy_m'] == pytest.approx([.002322222222,.004594444444])
    assert result['total_seed_residual_xy_m'] == pytest.approx([.004822222222,.012344444444])


def test_top_behind_optical_camera_is_refused():
    with pytest.raises(ValueError,match='behind'):
        image_projection(np.array([0.,0.,-1.]),np.eye(3),np.zeros(3),np.eye(3))


def test_sweep_fixes_layout_and_only_permits_declared_y(tmp_path):
    original, derived = tmp_path/'original.sdf', tmp_path/'derived.sdf'
    world = ('<sdf><world><model name="target_cube"><pose>0.54 0.1 0.76 0 0 0</pose></model>'
             '<model name="obstacle"><pose>0 0 0 0 0 0</pose></model></world></sdf>')
    original.write_text(world)
    shifted = world.replace('0.54 0.1','0.54 -0.1')
    derived.write_text(shifted)
    assert same_layout(original,derived,-.1)
    assert not same_layout(original,derived,0.)
    derived.write_text(shifted.replace('0 0 0 0 0 0','1 0 0 0 0 0'))
    assert not same_layout(original,derived,-.1)


def test_invert_centroid_without_simulator_pose():
    pytest.importorskip('cv2')
    k = np.array([[900.,0,320],[0,900,240],[0,0,1]])
    t = np.array([.65,0.,.93])
    r = np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]])
    size = [.05,.05,.08]
    center = np.array([.54,.1,.04])
    uv = silhouette_centroid(center,size,k,t,r)
    assert silhouette_center(uv,size,k,t,r,.08) == pytest.approx(center,abs=2e-5)
