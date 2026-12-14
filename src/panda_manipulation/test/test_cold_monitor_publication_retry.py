"""No-motion tests of a cold transfer monitor using the observed request timing."""

from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import late_held_diagnostic as held


MS = 1_000_000
BEGIN = 1_000 * MS
FIRST = BEGIN + 35_601_416
ACK = BEGIN + 38_410_146
RETRY = ACK + 50 * MS
INITIAL = 'phase_monitor_publication_request'


@pytest.fixture
def monitor(monkeypatch):
    owner = dict(acm='transfer', attached='part', world='workcell')
    journal = NS(scene_revision=0, scene_components={}, scene_delta=lambda _: [])
    row = dict(step=held.FIRST_TRANSFER, phase='ATTACHED_TRANSFER', held_entry_policy=held.HELD_ENTRY_POLICY,
               began_ns=BEGIN, ended_ns=BEGIN+held.DEADLINE_NS, status='PENDING', scene_owner_sequence=3,
               scene_reads=[], commands=0)
    queries = []
    requested = []
    now = NS(ns=FIRST)
    rpc = NS(completed=False)

    def poll(feedback, sent):
        queries.append(sent)
        return True

    def send(prior):
        intent=held._publication_intent(row,owner,prior,journal,now.ns,rpc.completed)
        if intent is not None:
            key, value=intent
            row[key]=value
            requested.append(key)
            rpc.completed=False

    gate = NS(owner=owner, poll=poll)
    monkeypatch.setattr(held, 'monitored_transfer_scope', lambda j: j.scene_components or None)
    monkeypatch.setattr(held, 'snapshot_errors', lambda first, second: [] if first==second else ['different scope'])
    monkeypatch.setattr(held, 'phase_errors', lambda *_: [])
    task = dict({key: True for key in held.HELD_ENTRY_FIELDS},payload_contact_events=[
        dict(sequence=3,phase='ATTACHED_TRANSFER',expected=owner,observed=owner,apply_acknowledged=True,errors=[])])

    def tick(at):
        now.ns=at
        held.poll_scene_agreement(row,gate,{'sample': at},at,journal,request_publication=send)

    def acknowledge(success=True):
        key=requested[-1]
        rpc.completed=True
        row[key]['reply']=dict(acknowledged=success,observed_ns=max(ACK,row[key]['request_ns']))

    tick(FIRST)
    return NS(row=row, journal=journal, task=task, owner=owner, tick=tick, acknowledge=acknowledge,
              requested=requested, queries=queries, rpc=rpc)


def test_only_one_repeat_after_one_publication_period_and_an_actual_matching_scene(monitor):
    m=monitor
    assert m.requested==[INITIAL] and not m.queries
    m.acknowledge()
    m.tick(RETRY-1)
    assert m.requested==[INITIAL]
    m.tick(RETRY)
    assert m.requested==[INITIAL,held.COLD_TRANSFER_RETRY]
    m.acknowledge()
    m.tick(RETRY+5*MS)
    assert len(m.requested)==2 and not m.queries and 'accepted' not in m.row
    m.journal.scene_components=dict(m.owner); m.journal.scene_revision=1
    m.tick(RETRY+10*MS)
    assert len(m.requested)==2 and len(m.queries)==1 and m.row['accepted']
    m.row['status']='READY'
    held.replay_phase_monitor_alignment(m.row,m.task)


def test_two_acknowledgements_without_observed_scene_are_not_admission(monitor):
    m=monitor
    m.acknowledge(); m.tick(RETRY); m.acknowledge(); m.tick(BEGIN+140*MS)
    m.row['status']='REFUSED'
    assert len(m.requested)==2 and not m.queries and 'accepted' not in m.row
    held.replay_phase_monitor_alignment(m.row,m.task)
    with pytest.raises(ValueError, match='actual monitored phase'):
        held.replay_phase_monitor_alignment(dict(m.row,status='READY'),m.task)


@pytest.mark.parametrize('reason', ['no_reply', 'refused', 'not_completed', 'little_time_remaining', 'partial_scene'])
def test_retry_never_crosses_the_deadline_or_an_observed_revision(monitor, reason):
    m=monitor
    if reason!='no_reply':m.acknowledge(success=reason!='refused')
    if reason=='not_completed':m.rpc.completed=False
    if reason=='partial_scene':
        m.journal.scene_components={'world': 'workcell'}; m.journal.scene_revision=1
        m.owner['world']='original'
    m.tick(BEGIN+126*MS if reason=='little_time_remaining' else RETRY)
    assert m.requested==[INITIAL] and not m.queries and 'accepted' not in m.row


@pytest.mark.parametrize('damage', ['forged_time', 'forged_scope', 'unbound_reply', 'pre_retry_read'])
def test_replay_rejects_forged_or_misordered_retry_evidence(monitor, damage):
    m=monitor;m.acknowledge();m.tick(RETRY);m.acknowledge()
    m.row['status']='REFUSED'
    r=deepcopy(m.row);retry=r[held.COLD_TRANSFER_RETRY]
    if damage=='forged_time':retry['request_ns']-=1
    if damage=='forged_scope':retry['prior_monitor']['revision']=1
    if damage=='unbound_reply':retry['reply']['observed_ns']+=held.DEADLINE_NS
    if damage=='pre_retry_read':r['scene_reads']=[dict(sent=(RETRY-1)/1e9)]
    with pytest.raises(ValueError, match='cold publication retry'):
        held.replay_phase_monitor_alignment(r,m.task)
