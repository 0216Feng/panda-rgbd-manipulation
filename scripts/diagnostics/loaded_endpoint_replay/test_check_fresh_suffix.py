import pytest

from check_fresh_suffix import rebase_start


def point(ms,p):
    return dict(time_from_start=dict(sec=0,nanosec=ms*1_000_000),
                positions=[p]*7,velocities=[0.]*7,accelerations=[0.]*7)


def test_start_rebase_keeps_the_exact_rest_seam():
    path = {'points':[point(0,.1),point(250,.2),point(500,.3),point(900,.4)]}
    assert rebase_start(path,[.101]*7,.5)==pytest.approx(.001)
    assert path['points'][0]==point(0,.101)
    assert path['points'][2:]==[point(500,.3),point(900,.4)]
    assert path['points'][1]['positions']==pytest.approx([.2005]*7)


def test_rebase_refuses_unbound_live_start():
    path = {'points':[point(0,.1),point(900,.4)]}
    with pytest.raises(ValueError,match='5 mrad'):
        rebase_start(path,[.11]*7,.5)
