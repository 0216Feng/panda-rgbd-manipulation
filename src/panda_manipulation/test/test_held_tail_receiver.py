from types import SimpleNamespace

import pytest

from panda_manipulation import held_tail_receiver as receiver
from panda_manipulation.held_dispatch import LiveInputs


BASE=1_000_000_000


def valid_reply():
    return dict(pid=30,request=1,captured_ns=BASE+1000,revision=0,contacts=[{'sequence':10}],faults=[])


@pytest.mark.parametrize('key,value',[('pid',31),('request',2),('captured_ns',BASE-1),
                                      ('captured_ns',BASE+5000),('revision',-1)])
def test_snapshot_reply_is_bound_to_live_request(key,value):
    b=valid_reply()
    receiver.validate_receipt(receiver.snapshot_receipt(b,30,1,BASE,BASE+2000))
    b[key]=value
    with pytest.raises(ValueError,match='expired owned tail snapshot'):
        receiver.snapshot_receipt(b,30,1,BASE,BASE+2000)


def test_snapshot_cannot_replace_guard_state_on_fault_inventory_error():
    journal=LiveInputs()
    b=valid_reply()
    r=receiver.snapshot_receipt(b,30,1,BASE,BASE+2000)
    receiver.apply_snapshot(journal,b,r)
    b['contacts']=[{'sequence':99}]
    r['revision']=1
    with pytest.raises(ValueError,match='fault inventory'):
        receiver.apply_snapshot(journal,b,r)
    assert list(journal.contacts)==[{'sequence':10}]


def test_receiver_timeout_drops_authority_instead_of_reusing_the_last_snapshot():
    journal=LiveInputs()
    p=receiver.HeldTailReceiver.__new__(receiver.HeldTailReceiver)
    def timeout(_):
        raise TimeoutError('receiver did not reply')
    p.journal=journal;p.sequence=0;p.process=SimpleNamespace(poll=lambda:None,pid=30)
    p.channel=SimpleNamespace(send=lambda _:None,recv=timeout,settimeout=lambda _:None)
    journal.tail_source=p
    with pytest.raises(ValueError,match='snapshot failed'):
        journal.refresh_tail()
    with pytest.raises(ValueError,match='snapshot failed'):
        journal.refresh_tail()
    assert p.sequence==1 and journal.tail_snapshot_receipt is None


@pytest.mark.parametrize('fault',['stamp_ns','publisher','received_ns','vanished'])
def test_native_clock_witness_cannot_rewrite_the_previous_sample(fault):
    journal=LiveInputs(read_tail_clock=True)
    sample=dict(publisher='a'*32,stamp_ns=BASE+3,received_ns=BASE)
    journal._record_tail_clock(dict(clock=sample,clock_invalid=False),10,BASE+1)
    changed=dict(sample)
    if fault=='vanished':changed=None
    else:changed[fault]='b'*32 if fault=='publisher' else sample[fault]-1
    with pytest.raises(ValueError,match='native clock witness'):
        journal._record_tail_clock(dict(clock=changed,clock_invalid=False),11,BASE+2)
    assert journal.tail_clock==dict(sample,batch=10)
    journal._record_tail_clock(dict(clock=None,clock_invalid=True),12,BASE+3)
    with pytest.raises(ValueError,match='fault latch'):
        journal._record_tail_clock(dict(clock=sample,clock_invalid=False),13,BASE+4)
    assert journal.tail_clock is None and journal.tail_clock_invalid
