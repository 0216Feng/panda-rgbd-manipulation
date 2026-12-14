from math import cos, sin

import pytest

from lift_motion_trace import attitude_grade, summarize


def pose(x,angle):
    return dict(position=dict(x=x,y=0.,z=.76),
                orientation=dict(x=sin(angle/2),y=0.,z=0.,w=cos(angle/2)))


def test_trace_localizes_lateral_and_rotation_thresholds_separately():
    rows = [dict(elapsed_ns=10,pose=pose(.006,.02)),dict(elapsed_ns=20,pose=pose(.008,.12))]
    result = summarize(rows,pose(0.,0.))
    assert result['first_lateral_over_5mm_ns']==10
    assert result['first_rotation_over_5deg_ns']==20
    assert result['max_rotation_rad']==pytest.approx(.12)
    with pytest.raises(ValueError,match='clock'):
        summarize(rows[::-1],pose(0.,0.))


def test_attitude_grade_covers_terminal_feedback_gap_and_endpoint():
    reference = pose(0.,0.)
    rows = [dict(elapsed_ns=i*100_000_000,pose=pose(.001,.04)) for i in range(1,5)]
    def grade(end_angle,endpoint):
        return attitude_grade(rows,reference,pose(0.,end_angle),
                              dispatch_ns=100,terminal_ns=400_000_100,endpoint_ns=endpoint)
    assert grade(.02,500_000_100)['status']=='sampled_attitude_verified'
    assert grade(.02,700_000_100)['status']=='insufficient_attitude_coverage'
    assert grade(.09,500_000_100)['status']=='rotation_limit_exceeded'
    with pytest.raises(ValueError,match='out of order'):
        grade(.02,300_000_100)
