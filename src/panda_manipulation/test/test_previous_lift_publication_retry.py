"""Reproduce the acknowledged but still stale lift ACM without commanding motion."""

from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import late_held_diagnostic as held
from panda_manipulation.held_dispatch import LiveInputs
from panda_manipulation.payload_contact_session import scene_snapshot
from test_held_dispatch import transfer_monitor_scene


MS = 1_000_000
BEGIN = 1_000 * MS
FIRST = BEGIN + 27_280_353
ACK = BEGIN + 33_267_566
AFTER_PERIOD = ACK + 50 * MS
INITIAL = 'phase_monitor_publication_request'
RETRY = 'phase_monitor_publication_retry'


@pytest.fixture
def monitor():
    target = transfer_monitor_scene()
    prior = transfer_monitor_scene(support=True)
    owner = scene_snapshot(target)
    journal = LiveInputs()
    journal.scene(prior)
    row = dict(step=held.FIRST_TRANSFER, phase='ATTACHED_TRANSFER', held_entry_policy=held.HELD_ENTRY_POLICY,
               began_ns=BEGIN, ended_ns=BEGIN+held.DEADLINE_NS, scene_owner_sequence=7,
               scene_reads=[], commands=0, status='PENDING')
    queries, requested = [], []
    clock = NS(ns=FIRST)
    rpc = NS(completed=False)
    authority = NS(matches=False)

    def poll(feedback, sent):
        queries.append(sent)
        row['scene_reads'].append(dict(sent=sent))
        return authority.matches

    gate = NS(owner=owner,poll=poll)

    def send(prior_view):
        intent=held._publication_intent(row,owner,prior_view,journal,clock.ns,rpc.completed)
        if intent is not None:
            key, value=intent
            row[key]=value
            requested.append(key)
            rpc.completed=False

    def tick(at):
        clock.ns=at
        held.poll_scene_agreement(row,gate,{'read_at':at},at,journal,request_publication=send)

    def acknowledge(success=True):
        record=row[requested[-1]]
        record['reply']=dict(acknowledged=success,observed_ns=max(ACK,record['request_ns']))
        rpc.completed=True

    task=dict(dict.fromkeys(held.HELD_ENTRY_FIELDS,True),
              payload_contact_events=[dict(sequence=7,phase='ATTACHED_TRANSFER',
                  expected=owner,observed=owner,apply_acknowledged=True,errors=[])])
    tick(FIRST)
    return NS(row=row,journal=journal,prior=prior,target=target,tick=tick,acknowledge=acknowledge,
              requested=requested,queries=queries,rpc=rpc,authority=authority,task=task)


def test_previous_lift_acknowledgement_can_have_one_repeat_but_cannot_authorize(monitor):
    m=monitor
    assert m.requested==[INITIAL] and not m.queries
    assert m.row[INITIAL]['policy']==held.TRANSFER_PUBLICATION_POLICY
    m.acknowledge()
    m.tick(AFTER_PERIOD-1)
    assert m.requested==[INITIAL] and not m.queries
    m.tick(AFTER_PERIOD)
    assert m.requested==[INITIAL,RETRY]
    m.acknowledge()
    m.tick(AFTER_PERIOD+10*MS)
    assert m.requested==[INITIAL,RETRY] and not m.queries and 'accepted' not in m.row
    m.journal.scene(m.target)
    m.tick(BEGIN+132*MS)
    assert m.queries==[(BEGIN+132*MS)/1e9] and 'accepted' not in m.row
    m.authority.matches=True
    m.tick(BEGIN+138*MS)
    assert m.row['phase_monitor_alignment']['waited'] and m.row['accepted']
    m.row['status']='READY'
    held.replay_phase_monitor_alignment(m.row,m.task)


def test_no_observed_current_scene_remains_a_refusal(monitor):
    m=monitor
    m.acknowledge()
    m.tick(AFTER_PERIOD)
    m.acknowledge()
    m.tick(BEGIN+145*MS)
    assert m.requested==[INITIAL,RETRY] and not m.queries and 'accepted' not in m.row
    m.row['status']='REFUSED'
    held.replay_phase_monitor_alignment(m.row,m.task)
    with pytest.raises(ValueError,match='actual monitored phase'):
        held.replay_phase_monitor_alignment(dict(m.row,status='READY'),m.task)


@pytest.mark.parametrize('reason', ['no_reply','refused','request_pending','new_revision',
                                  'changed_geometry','previous_scene_read','restart','little_time'])
def test_repeat_requires_the_original_empty_read_window_and_unchanged_lift(monitor,reason):
    m=monitor
    if reason!='no_reply':
        m.acknowledge(success=reason!='refused')
    if reason=='request_pending':
        m.rpc.completed=False
    if reason=='new_revision':
        m.journal.scene_revision+=1
    if reason=='changed_geometry':
        m.journal.scene(transfer_monitor_scene(support=True,offset=.001))
    if reason=='previous_scene_read':
        m.row['scene_reads'].append(dict(sent=(BEGIN+42*MS)/1e9))
    if reason=='restart':
        m.row['restart']={'discarded_scene_reads':[]}
    m.tick(BEGIN+126*MS if reason=='little_time' else AFTER_PERIOD)
    assert m.requested==[INITIAL] and not m.queries and 'accepted' not in m.row


@pytest.mark.parametrize('damage', ['time','prior_scope','pre_retry_read','late_reply','cold_policy'])
def test_independent_readback_binds_retry_to_the_original_stale_lift_window(monitor,damage):
    m=monitor
    m.acknowledge()
    m.tick(AFTER_PERIOD)
    m.acknowledge()
    m.row['status']='REFUSED'
    held.replay_phase_monitor_alignment(m.row,m.task)
    bad=deepcopy(m.row)
    retry=bad[RETRY]
    if damage=='time':
        retry['request_ns']-=1
    if damage=='prior_scope':
        retry['prior_monitor']['revision']+=1
    if damage=='pre_retry_read':
        bad['scene_reads'].append(dict(sent=(AFTER_PERIOD-MS)/1e9))
    if damage=='late_reply':
        retry['reply']['observed_ns']=BEGIN+151*MS
    if damage=='cold_policy':
        retry['policy']=held.COLD_TRANSFER_RETRY_POLICY
    with pytest.raises(ValueError,match='publication retry'):
        held.replay_phase_monitor_alignment(bad,m.task)
