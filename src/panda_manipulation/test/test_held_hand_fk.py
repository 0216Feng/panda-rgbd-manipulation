from types import SimpleNamespace

import pytest

from panda_manipulation.held_hand_fk import bracket, world_hand
from panda_manipulation.held_state_window import IncompleteWindow


def sample(stamp, receipt, position=0.):
    return dict(stamp_ns=stamp,received_ns=receipt,positions=[position]+[0.]*8,velocities=[0.]*9)


def setup():
    data=[sample(1_000_000_000,10_000_000_000),sample(1_006_000_000,10_006_000_000,.00012)]
    fk=SimpleNamespace(pose=lambda q:[q[0],.2,.3,0.,0.,0.,1.])
    base=dict(frame_id='world',position=dict(x=0.,y=0.,z=.72),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    return data,dict(began=9_990_000_000,read=10_015_000_000,latest=data[-1],stable=data[0],base=base,fk=fk)


def test_joint_bracket_reconstructs_hand_at_original_acquisition_without_latest_tf():
    data,scope=setup()
    at=1_003_000_000
    result=world_hand(bracket(data,at),at,**scope)
    assert result['frame_id']=='world' and result['position']==pytest.approx(dict(x=.00006,y=.2,z=1.02))
    assert world_hand(bracket(data,data[-1]['stamp_ns']),data[-1]['stamp_ns'],**scope)['position']['x']==.00012
    with pytest.raises(IncompleteWindow,match='has not bracketed'):
        bracket(data,1_007_000_000)


@pytest.mark.parametrize('fault',['overspeed','finger_speed','too_old','too_wide','too_far','future','reordered'])
def test_replay_refuses_out_of_scope_feedback_even_if_fk_has_a_value(fault):
    data,scope=setup()
    if fault=='overspeed':data[0]['velocities'][0]=.021
    if fault=='finger_speed':data[0]['velocities'][-1]=.0021
    if fault=='too_old':data[0]['received_ns']=scope['began']-1
    if fault=='too_wide':data[-1]['stamp_ns']=1_011_000_000
    if fault=='too_far':data[-1]['positions'][0]=.0051
    if fault=='future':data[-1]['received_ns']=scope['read']+1
    if fault=='reordered':data[-1]['received_ns']=data[0]['received_ns']
    with pytest.raises(ValueError):world_hand(data,1_003_000_000,**scope)
