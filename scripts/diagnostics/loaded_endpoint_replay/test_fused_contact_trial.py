import pytest
from fused_contact_trial import admission,ARM


@pytest.mark.parametrize('fault',[None,'visual_ros','visual_wall','joint_ros','joint_wall','moved','unbounded','not_open'])
def test_close_requires_fresh_matched_geometry_and_open_start(fault):
    names=[*ARM,'panda_finger_joint1','panda_finger_joint2'];q=dict(zip(names,[0]*7+[.04]*2))
    j=dict(names=names,positions=list(q.values()),stamp_ns=900_000_000,received_monotonic_s=1.0)
    source=900_000_000;receipt=1.;hi=[1,1,1]
    if fault=='visual_ros':source=749_999_999
    if fault=='visual_wall':receipt=.7
    if fault=='joint_ros':j['stamp_ns']=749_999_999
    if fault=='joint_wall':j['received_monotonic_s']=.7
    if fault=='moved':j['positions'][4]=.001
    if fault=='unbounded':hi[1]+=.00001
    if fault=='not_open':j['positions'][-1]=.039
    args=(1.,10**9,source,receipt,j,q,q,[0,0,0],hi,dict(lower_m=[0,0,0],upper_m=[1,1,1]))
    if fault:
        with pytest.raises((ValueError,RuntimeError)):admission(*args)
    else:assert admission(*args)['expires_ns']==1_150_000_000
