from copy import deepcopy
import pytest
from panda_manipulation.carry_contact_prefix import Prefix, STAGE, TARGET, window


def fixture():
    p=Prefix()
    event=dict(goal_uuid=[1]*16,stage=STAGE,accepted_monotonic_s=1.,completed_monotonic_s=2.,
               loaded_transfer_watch=dict(samples=[dict(tf_ns=10**9),dict(tf_ns=2*10**9)]))
    c=dict(collision1=dict(name=TARGET),collision2=dict(name='panda::panda_rightfinger::pad'),
           positions=[dict(x=1.,y=2.,z=3.)])
    for i in range(70):
        p.observe(dict(receipt_monotonic_s=1+i*.01,data=dict(header=dict(stamp=dict(sec=1,nanosec=i*10**7)),
                                                             contacts=[c])))
    return p.report(dict(arm_action_deadline_events=[event])),event


def test_prefix_window_is_bounded_and_action_bound():
    p,e=fixture();rows=window(p,e,100_000_000,400_000_000)
    assert len(rows)==31 and rows[0][1:]==([],[[1.,2.,3.]])
    for key,value in [('goal_uuid',[]),('rows_sha256','bad'),('error','overflow')]:
        with pytest.raises(ValueError):window(dict(p,**{key:value}),e,100_000_000,400_000_000)
    with pytest.raises(ValueError,match='coverage'):window(p,e,650_000_000,900_000_000)
    other=deepcopy(e);other['loaded_transfer_watch']['samples'][0]['tf_ns']+=1
    with pytest.raises(ValueError):window(p,other,100_000_000,400_000_000)


def test_missing_action_cannot_fabricate_contact_absence():
    p=Prefix()
    assert p.report(None)['error'] and not p.report(None)['rows']
