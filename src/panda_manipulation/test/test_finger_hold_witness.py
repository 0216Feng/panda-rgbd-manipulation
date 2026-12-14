from types import SimpleNamespace as NS

import pytest

from panda_manipulation.finger_hold_witness import FINGERS, controller, excursion, nearest


def sample(k,q,v):
    return dict(stamp_ns=1_000_000_000+4_000_000*k,seq=k+2,q=[0.]*7+[q,0.],v=[0.]*7+[v,0.])


def test_position_delta_corrobates_direction_not_exact_peak():
    j=[sample(0,.025,0.),sample(1,.0248,-.087),sample(2,.02495,.04)]
    event=excursion(j,1,0)
    assert event['classification']=='position_supported'
    assert event['adjacent_intervals'][0]['mean_speed_m_s']==pytest.approx(-.05)


def test_velocity_only_cannot_be_claimed_when_neighbor_was_dropped():
    a=[sample(0,.025,0.),sample(1,.025,-.087),sample(2,.025,0.)]
    assert excursion(a,1,0)['classification']=='velocity_only_in_sampled_window'
    a[2]['seq']+=1
    assert excursion(a,1,0)['classification']=='unresolved_between_samples'


def test_controller_reference_is_mapped_by_name_not_array_order():
    point=NS(positions=[.024,.025],velocities=[0.,0.],effort=[])
    msg=NS(joint_names=FINGERS[::-1],reference=point,feedback=point,output=point)
    row=controller(msg)
    assert row['reference_m']==[.025,.024] and row['output_effort'] is None
    msg.joint_names=[FINGERS[0]]*2
    with pytest.raises(ValueError,match='finger inventory'):controller(msg)


def test_joining_does_not_invent_samples_outside_clock_bound():
    rows=[sample(0,.025,0.),sample(1,.025,0.)]
    stamps=[r['stamp_ns'] for r in rows]
    assert nearest(rows,stamps,stamps[0]+1_000_000,2_000_000) is rows[0]
    assert nearest(rows,stamps,stamps[0]+1_000_000,999_999) is None
