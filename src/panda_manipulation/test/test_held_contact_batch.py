from copy import deepcopy
import json
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.held_dispatch import (
    LiveInputs, TAIL_SCHEMA, faults_precede_window, validate_tail, validate_tail_batch_fault,
)


MS=1_000_000


def wire(number,rows,overflow=False):
    return NS(data=json.dumps(dict(schema=TAIL_SCHEMA,batch=number,rows=rows,overflow=overflow,
                                   emitted_ns=max(r['wall_ns'] for r in rows))))


def receipt(seq,wall,*,valid=True):
    return dict(sequence=seq,stamp_ns=(seq+7)*MS,source_time_ns=(seq+300)*MS,wall_ns=wall,
                publisher='a'*32,valid_stamp=True,bilateral=valid)


def test_batch_retains_each_sample_and_distinguishes_native_and_delivery_clocks():
    now=[100*MS];journal=LiveInputs(now=lambda: now[0])
    anchor=receipt(1,97*MS)
    journal.contact_batch(wire(1,[anchor,receipt(2,98*MS)]),None)
    now[0]=104*MS
    journal.contact_batch(wire(2,[receipt(3,102*MS)]),None)
    tail=journal.tail(anchor,99*MS,now[0])
    assert [r['sequence'] for r in tail]==[1,2,3]
    assert tail[0]['wall_ns']==97*MS and tail[0]['delivered_ns']==100*MS
    assert tail[-1]['batch']==2 and journal.tail_fault_revision==0


def test_pad_tail_requires_a_matching_native_profile_on_each_batch():
    from panda_manipulation.finger_contact_geometry import FLAT

    journal=LiveInputs(now=lambda:100*MS,contact_profile=FLAT)
    stock=wire(1,[receipt(1,97*MS)])
    journal.contact_batch(stock,None)
    assert journal.tail_fault_revision==1 and not journal.contacts
    with_profile=NS(data=json.dumps(dict(json.loads(stock.data),finger_contact_profile=FLAT)))
    journal.contact_batch(with_profile,None)
    assert len(journal.contacts)==1
    standard=LiveInputs(now=lambda:100*MS)
    standard.contact_batch(with_profile,None)
    assert standard.tail_fault_revision==1 and not standard.contacts


def test_bad_sample_within_a_delivered_batch_cannot_be_hidden_by_its_tail():
    journal=LiveInputs(now=lambda:100*MS)
    anchor=receipt(1,95*MS)
    journal.contact_batch(wire(1,[anchor,receipt(2,96*MS,valid=False),receipt(3,97*MS)]),None)
    with pytest.raises(ValueError,match='non-bilateral'):
        journal.tail(anchor,99*MS,100*MS)


def test_batch_loss_overflow_and_delivery_delay_invalidate_aperture():
    journal=LiveInputs(now=lambda:100*MS)
    journal.contact_batch(wire(1,[receipt(1,97*MS)]),None)
    journal.contact_batch(wire(3,[receipt(2,98*MS)]),None)
    journal.contact_batch(wire(4,[receipt(3,99*MS)],overflow=True),None)
    journal.contact_batch(wire(5,[receipt(3,49*MS)]),None)
    assert journal.tail_fault_revision==3 and len(journal.contacts)==2
    faults=journal.tail_faults_since(0)
    assert [f['reason'] for f in faults]==['contact tail batch counter jumped','contact tail native overflow',
                                           'contact tail sample arrived too late']


def test_batch_jump_keeps_both_app_and_optional_rmw_anchors_without_accepting_it(monkeypatch):
    from panda_manipulation import held_dispatch
    now=[100*MS]
    monkeypatch.setattr(held_dispatch,'time_ns',lambda:1_000_000_000+now[0])
    journal=LiveInputs(now=lambda:now[0])
    info=dict(source_timestamp=1_097_500_000,received_timestamp=1_098_500_000,
              publication_sequence_number=40,publisher_gid=bytes.fromhex('fa'*16))
    journal.contact_batch(wire(5,[receipt(20,96*MS),receipt(21,97*MS)]),info)
    now[0]=110*MS
    journal.contact_batch(wire(8,[receipt(26,108*MS)]),
        dict(info,publication_sequence_number=43,received_timestamp=0,publisher_gid=None))
    fault,=journal.tail_faults_since(0)
    validate_tail_batch_fault(fault)
    a,b=(fault['batch_witness'][k] for k in ('previous','current'))
    assert (a['batch'],b['batch'],a['last_native'],b['first_native'])==(5,8,[21,97*MS],[26,108*MS])
    assert (a['rmw']['publication_sequence_number'],b['rmw']['publication_sequence_number'])==(40,43)
    assert a['rmw']['publisher_gid']==[250]*16
    assert b['rmw']['publisher_gid'] is None and b['rmw']['received_timestamp'] is None
    assert not faults_precede_window([fault],101*MS,0,1)
    for key,value in [('batch',6),('delivered_ns',111*MS),('emitted_ns',107*MS)]:
        bad=deepcopy(fault);bad['batch_witness']['current'][key]=value
        with pytest.raises(ValueError,match='batch witness'):
            validate_tail_batch_fault(bad)
    validate_tail_batch_fault({k:v for k,v in fault.items() if k!='batch_witness'})


def test_only_precisely_older_faults_can_be_excluded_from_action_aperture():
    journal=LiveInputs(now=lambda:100*MS)
    journal.contact_batch(wire(1,[receipt(1,49*MS),receipt(2,97*MS)]),None)
    old=journal.tail_faults_since(0)
    assert len(journal.contacts)==1 and journal.contacts[-1]['sequence']==2
    assert faults_precede_window(old,50*MS,0,1)
    assert not faults_precede_window(old,49*MS,0,1)
    assert not faults_precede_window([],50*MS,0,1)
    assert not faults_precede_window([dict(old[0],native_cut_ns=None)],50*MS,0,1)


def test_receiver_failure_rejects_even_if_previous_tail_was_fresh():
    journal=LiveInputs(now=lambda:100*MS)
    journal.contact_batch(wire(1,[receipt(1,99*MS)]),None)
    assert journal.tail_fault_snapshot(0)==(0,[])
    journal.tail_receiver_error='executor stopped'
    with pytest.raises(ValueError,match='receiver failed: executor stopped'):
        journal.tail_fault_snapshot(0)


def test_batched_tail_rejects_foreign_raw_publisher_or_missing_wire_sequence():
    anchor=receipt(1,95*MS)
    sample=dict(anchor,batch=5,delivered_ns=98*MS)
    with pytest.raises(ValueError,match='authenticate'):
        validate_tail([dict(sample,publisher='b'*32)],anchor,98*MS,100*MS)
    with pytest.raises(ValueError,match='delivery discontinuity'):
        validate_tail([sample,dict(receipt(2,96*MS),batch=7,delivered_ns=99*MS)],anchor,98*MS,100*MS)
