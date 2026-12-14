import pytest

from check_bounded_connection import bounded_knots, exact_boundary, stamp


def point(sec,pos,vel=.1,acc=.2):
    return dict(time_from_start=dict(sec=sec,nanosec=0),positions=[pos]*7,
                velocities=[vel]*7,accelerations=[acc]*7)


def test_dilation_preserves_positions_and_scales_derivatives():
    original = dict(points=[point(0,.1),point(1,.2),point(2,.3)])
    result,indices = bounded_knots(original,4_000_000_000,stationary=True)
    assert indices==[0,2]
    assert stamp(result['points'][-1])==4_000_000_000
    assert result['points'][0]['velocities']==[0.]*7
    assert result['points'][0]['accelerations']==pytest.approx([.05]*7)
    assert original['points'][0]['velocities']==[.1]*7


def test_exact_boundary_does_not_change_earlier_waypoints():
    points = [point(0,.1),point(1,.2),point(2,.3)]
    exact_boundary(dict(points=points),[.301]*7,1.)
    assert points[0]==point(0,.1)
    assert points[1]==point(1,.2)
    assert points[2]==point(2,.301,0.,0.)
