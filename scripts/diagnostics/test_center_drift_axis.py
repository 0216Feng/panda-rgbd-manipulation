import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from audit_center_drift_axis import window_metrics


def sample(t,h,o):
    pose=lambda r:dict(orientation=dict(zip('xyzw',r.as_quat(),strict=True)))
    return dict(hand=pose(h),receipt=dict(pose=pose(o),ros_ns=t),tf_ns=t)


def test_axis_is_in_hand_not_object_or_world():
    h=Rotation.from_euler('x',80,degrees=True)
    before=Rotation.from_euler('z',40,degrees=True)
    after=Rotation.from_euler('y',3,degrees=True)*before
    moved=Rotation.from_euler('z',10,degrees=True)*h
    rows=[sample(10,h,h*before),sample(20,moved,moved*after)]
    got=window_metrics(rows)
    assert np.allclose(got['relative_hand_rotvec_deg'],[0,3,0],atol=1e-8)
    assert got['closing_axis_abs_cosine']==pytest.approx(1)
    rows[-1]['tf_ns']-=1
    with pytest.raises(ValueError,match='time mismatch'):window_metrics(rows)
