import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from compare_center_contact_support import motion,patch_counts
from audit_center_prefix import geometry


def sample(t,angle=0):
    q=Rotation.from_euler('y',angle,degrees=True).as_quat()
    p=dict(position=dict(x=.5,y=0.,z=.7),orientation=dict(zip('xyzw',q,strict=True)))
    return dict(tf_ns=t,receipt=dict(ros_ns=t,pose=p),hand=p)


def test_motion_at_common_times_and_missing_contact():
    rows=[sample(10**9+i*100_000_000,i) for i in range(4)]
    record=motion(rows,50_000_000,280_000_000)
    assert record['hand_y_net_deg']==pytest.approx(2.3)
    assert record['relative_y_peak_abs_deg']==pytest.approx(0)
    assert patch_counts([],0,10)=={'observed':False,'packets':0}
    with pytest.raises(ValueError):motion([rows[0],rows[-1]],50_000_000,280_000_000)
    with pytest.raises(ValueError):motion(rows,50_000_000,320_000_000)


def test_midpoint_lever_uses_both_faces_not_number_of_points_as_weight():
    watch=[sample(10**9),sample(10**9+20_000_000)]
    positions=[(10**9+10_000_000,[[.504,-.025,.70],[.506,-.025,.70]],[[.505,.025,.70]])]
    evidence=geometry(positions,watch)
    assert evidence['point_counts']=={'left':{2:1},'right':{1:1}}
    assert np.allclose(evidence['median_span_mm'],[2.,0.])
    assert np.allclose(evidence['unweighted_gravity_lever_mm_p10_p50_p90'],[-5.]*3)
    positions[0][1][0][1]+=.002
    with pytest.raises(ValueError):geometry(positions,watch)
