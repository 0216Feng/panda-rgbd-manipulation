import numpy as np
import pytest
from panda_manipulation.admission_model import installed_descriptions
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.outside_connection import connect,section
from panda_manipulation_cpp.endpoint_fk import EndpointFk


def test_short_section_is_rooted_at_supplied_joints_and_follows_each_pose():
    xml=installed_descriptions('stock')[0];fk=EndpointFk(xml);lim=source_position_domains(xml)
    lo,hi=(np.array(lim[k]) for k in ('lower_bounds','upper_bounds'))
    q=np.array([.4,.80,-.58,-1.4,.29,1.3,.57]);start=np.array(fk.pose(q))
    goal=start.copy();goal[2]-=.020
    ts,qs=section(fk,q,goal,q[-1]+.01,lo,hi)
    assert np.array_equal(qs[0],q) and len(ts)>=21 and np.max(abs(np.diff(qs,axis=0)))<=.03
    for t,row in zip(ts,qs,strict=True):
        p=start.copy();p[2]-=.020*t
        assert np.max(np.abs(fk.residual(row,p)))<1e-5
    assert abs(qs[-1,-1]-q[-1]-.01)<1e-10
    with pytest.raises(ValueError,match='does not bind'):connect(fk,q,q,goal,.12,lo,hi)
    with pytest.raises(ValueError,match='attitude'):section(fk,q,[*goal[:3],0.,0.,0.,1.],q[-1],lo,hi)
    with pytest.raises(ValueError,match='invalid'):section(fk,q,goal,float('nan'),lo,hi)
