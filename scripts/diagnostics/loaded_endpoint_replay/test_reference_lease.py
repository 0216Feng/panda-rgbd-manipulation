import pytest

from reference_lease import ReferenceLease


START = 1_000_000_000
REF = [.54,.1,.04]


def feed(lease, ms, center=REF, *, refused=True, stamps=None):
    now = START+ms*1_000_000
    lease.observe(now,stamps or (now,now,now),center,overhead_refused=refused)
    return lease.snapshot(now)


def acquired():
    lease = ReferenceLease(enabled=True)
    lease.start(REF,START)
    assert feed(lease,100)['state']=='PENDING'
    assert feed(lease,200)['state']=='PENDING'
    assert feed(lease,300)['state']=='CANDIDATE'
    return lease


def test_default_is_disabled_and_cannot_publish_pose():
    lease = ReferenceLease()
    lease.start(REF,START)
    value = feed(lease,100)
    assert value['state']=='DISABLED'
    assert value['candidate_m'] is None and not value['closure_authorized']


def test_renewal_and_timeout_are_based_on_acquisition_not_delivery():
    lease = acquired()
    stamp = START+400_000_000
    updated = feed(lease,550,stamps=(stamp,stamp,stamp))
    assert updated['candidate_m']==REF and updated['expires_ns']==stamp+500_000_000
    expired = lease.snapshot(stamp+500_000_000)
    assert expired['state']=='REVOKED' and expired['reason']=='stream_expired'
    assert expired['candidate_m'] is None
    assert feed(lease,950)['state']=='REVOKED'


@pytest.mark.parametrize('center,refused,reason', [
    (None,True,'missing_observation'),
    ([.54,.106,.04],True,'reference_disagreement'),
    ([.54,float('nan'),.04],True,'invalid_depth_center'),
    (REF,False,'overhead_not_refused'),
])
def test_candidate_revokes_on_first_bad_input(center,refused,reason):
    value = feed(acquired(),400,center,refused=refused)
    assert value['state']=='REVOKED' and value['reason']==reason
    assert value['candidate_m'] is None and not value['closure_authorized']


def test_repeated_or_future_observations_are_refused():
    lease = acquired()
    old = START+300_000_000
    assert feed(lease,400,stamps=(old,old,old))['reason']=='reused_or_reordered_observation'
    assert feed(acquired(),400,stamps=(old,old,START+450_000_000))['reason']=='stale_or_unsynchronized_observation'


def test_first_observation_deadline_and_clock_rollback():
    lease = ReferenceLease(enabled=True)
    lease.start(REF,START)
    assert feed(lease,1500)['reason']=='acquisition_timeout'
    assert acquired().snapshot(START)['reason']=='invalid_or_rolled_back_clock'


def test_skew_and_observation_age_cannot_be_hidden_by_fresh_delivery():
    lease = acquired()
    now = START+400_000_000
    assert feed(lease,400,stamps=(now,now-60_000_000,now))['reason']=='stale_or_unsynchronized_observation'
    lease = ReferenceLease(enabled=True)
    lease.start(REF,START)
    old = START+100_000_000
    assert feed(lease,600,stamps=(old,old,old))['reason']=='stale_or_unsynchronized_observation'
