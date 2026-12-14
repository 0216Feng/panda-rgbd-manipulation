from pathlib import Path
import sys
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from compare_curved_references import polyline_gap
from run_center_pad_pair import command


def test_geometry_bound_distinguishes_reparameterization_from_a_changed_route():
    p=np.zeros((3,7));p[:,0]=[0,.5,1.]
    q=p.copy();q[1,0]=.9
    assert polyline_gap(p,q)['maximum_gap_rad']<1e-12
    q[1,0]=.5;q[1,1]=.01
    r=polyline_gap(p,q)
    assert r['maximum_gap_rad']>=r['second_to_first_lower']['distance_rad']==pytest.approx(.01)
    with pytest.raises(ValueError):polyline_gap(p,q[[0,0,2]])


def test_cases_share_snapshot_and_all_commands_except_output_and_pad_transform(tmp_path):
    a,b=[command(tmp_path,k,clearance_search=True) for k in ('original','centered')]
    assert [i for i,(x,y) in enumerate(zip(a,b,strict=True)) if x!=y]==[a.index('--output-dir')+1,a.index('--center-pad-case')+1]
    assert a.count('--private-bounded-joint-clearance-screen')==1 and '--enable-acceleration-repair' not in a


def test_local_corrector_holds_redundant_coordinate():
    sys.path.insert(0,str(Path(__file__).resolve().parent/'loaded_endpoint_replay'))
    from compare_center_pad_shift import local_step
    class Arm:
        def pose(self,q):return [*q[:3],*Rotation.from_rotvec(q[3:6]).as_quat()]
    seed=np.zeros(7);seed[-1]=.7;goal=[.001,0.,0.,0.,0.,0.,1.]
    out=local_step(Arm(),goal,seed,-np.ones(7),np.ones(7))
    assert out['kinematic'] and np.allclose(out['joints'],[.001,0,0,0,0,0,.7],atol=1e-8)


def test_locally_straight_outlier_is_isolated_from_rest_of_curve():
    from copy import deepcopy
    from audit_center_timing_barriers import corrected_reference
    from test_isolated_acceleration import sample
    ref,_=sample()
    ref.joint_trajectory.points[-1].positions[1]+=.000001
    before=deepcopy(ref)
    fixed,proof=corrected_reference(ref)
    assert proof['knot']==1 and proof['corrected_hull_bound_rad']<=1e-5
    assert np.allclose(fixed.joint_trajectory.points[1].accelerations,[.05]*7)
    fixed.joint_trajectory.points[1].accelerations=ref.joint_trajectory.points[1].accelerations
    assert fixed==ref==before
    ref.joint_trajectory.points[1].positions[2]+=.000005
    with pytest.raises(ValueError):corrected_reference(ref)
