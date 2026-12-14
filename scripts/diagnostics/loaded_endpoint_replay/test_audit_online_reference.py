import pytest

from audit_online_reference import replay, verify_outage, verify_pause
from reference_lease import ReferenceLease


def test_online_timeline_is_recomputed_and_cannot_hide_changed_center():
    reference = [.54,.1,.04]
    lease = ReferenceLease(enabled=True)
    floor = 1_000_000_000
    lease.start(reference,floor)
    rows = [dict(event='start',ros_ns=floor,wall_ns=0,**lease.snapshot(floor))]
    depth,rgb = {},{}
    for index in range(1,4):
        now = floor+index*100_000_000
        stamps = (now,now,now)
        depth[(now,now)] = dict(valid=True,center_m=reference)
        rgb[now] = dict(reason='incomplete_or_incompatible_silhouette')
        lease.observe(now,stamps,reference,overhead_refused=True)
        rows.append(dict(event='observation',ros_ns=now,wall_ns=index*10_000_000,stamps_ns=stamps,
                         center_m=reference,overhead_refused=True,processing_wall_ns=1_000_000,
                         **lease.snapshot(now)))
    now += 500_000_000
    rows.append(dict(event='stop',ros_ns=now,wall_ns=60_000_000,**lease.snapshot(now)))
    result = replay(rows,reference,depth,rgb)
    assert result['acquired'] and result['reason']=='stream_expired'
    assert result['acquisition_sim_ns']==300_000_000
    paused = rows[:-1]+[dict(event='wall_expiry',ros_ns=now-500_000_000,wall_ns=531_000_000,
        wall_since_update_ns=500_000_000,state='REVOKED',reason='missing_observation',
        candidate_m=None,expires_ns=None,accepted_triples=3,used_for_control=False,closure_authorized=False)]
    paused.append(dict(paused[-1],event='stop',wall_ns=532_000_000))
    assert replay(paused,reference,depth,rgb)['reason']=='missing_observation'
    rows[1]['center_m'] = [.54,.106,.04]
    with pytest.raises(ValueError,match='retained sensor evidence'):
        replay(rows,reference,depth,rgb)


def test_paused_clock_refusal_must_be_frozen_and_remain_latched_on_resume():
    events = [
        dict(event='pause_ack',state='CANDIDATE',ros_ns=100,wall_ns=20),
        dict(event='wall_expiry',state='REVOKED',reason='missing_observation',ros_ns=100,wall_ns=200,
             wall_since_update_ns=500_000_000),
        dict(event='resume_ack',state='REVOKED',ros_ns=102,wall_ns=210),
    ]
    assert verify_pause(events)['pause_ack_to_revoke_wall_ns']==180
    events[1]['ros_ns'] = 101
    with pytest.raises(ValueError,match='evidence differs'):
        verify_pause(events)


def test_isolated_outage_requires_live_companion_and_fresh_recovery():
    records = [
        dict(event='bridge_stopped',state='CANDIDATE',ros_ns=100,wall_ns=100),
        dict(event='tick',state='REVOKED',reason='stream_expired',ros_ns=120,wall_ns=200),
        dict(event='outage_observed',state='REVOKED',ros_ns=120,wall_ns=210,
             fresh_oblique_ns=[],fresh_near_top_ns=[110,120]),
        dict(event='bridge_resumed',state='REVOKED',ros_ns=150,wall_ns=350,
             fresh_oblique_ns=[145],resume_floor_ns=130),
    ]
    assert verify_outage(records)['fresh_near_top_during_outage']==2
    records[2]['fresh_oblique_ns'] = [110]
    with pytest.raises(ValueError,match='stream evidence differs'):
        verify_outage(records)
