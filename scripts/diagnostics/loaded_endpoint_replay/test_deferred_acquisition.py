from acquisition_pair_comparison import AcquisitionComparison
from audit_acquisition_pair_comparison import audit_deferred
from deferred_acquisition import DeferredAcquisition
from paired_feedback_watch import FeedbackWatch


def test_shadow_queue_uses_live_clock_and_preserves_stale_source_stamp():
    q = DeferredAcquisition()
    msg = dict(sequence=1,ros_ns=1_010_000_000,received_ros_ns=1_000_000_000,steady_s=1.,
               source_frame_id='panda_table',child_frame_id='target_cube')
    assert q.observe(1_000_000_000,1.,msg) is None
    assert q.observe(1_189_999_999,1.19,msg) is None
    late = q.observe(1_190_000_000,1.2,msg)
    assert late['ros_ns']==msg['ros_ns']
    assert late['origin_ros_receipt_ns']==1_000_000_000
    assert late['received_ros_ns']==1_190_000_000
    assert q.report()['minimum_actual_delay_ns']==190_000_000
    watch = FeedbackWatch(1.)
    watch.observe(1.2,1_190_000_000,1.19,1.19,1_189_000_000)
    model = AcquisitionComparison(dict(frame_id='panda_table',world_sha256='world'))
    model.observe(watch.tail[-1],late,None)
    assert audit_deferred(model.report(q.report()),watch.report(),'world')['counts']=={'acquisition_age':1}


def test_repeated_callbacks_do_not_refill_and_clock_regression_faults():
    q = DeferredAcquisition()
    msg = dict(sequence=1,ros_ns=100,received_ros_ns=100)
    for _ in range(100):
        q.observe(100,1.,msg)
    assert q.report()['pending']==1
    assert q.observe(99,1.,msg) is None
    assert q.fault
