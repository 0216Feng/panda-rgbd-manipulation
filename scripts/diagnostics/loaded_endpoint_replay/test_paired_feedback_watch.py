import pytest

from audit_paired_feedback_watch import audit
from paired_feedback_watch import FeedbackWatch


def test_receipt_skew_timeout_is_not_object_or_joint_age():
    watch = FeedbackWatch(1.)
    assert watch.observe(1.01,1_000_000_000,1.0,1.0,999_000_000) is None
    assert watch.observe(1.05,1_050_000_000,1.0,1.02,1_049_000_000)=='no_new_object_sample'
    assert watch.observe(1.2,1_200_000_000,1.1,1.18,1_199_000_000)=='receipt_skew'
    assert watch.observe(1.37,1_370_000_000,1.28,1.36,1_369_000_000)=='receipt_skew'
    samples = [dict(received_monotonic_s=1.0,joint_received_monotonic_s=1.0,joint_stamp_ns=999_000_000)]
    report = audit(watch.report(),samples,'paired_feedback_timeout',.35)
    assert report['terminal_input_rejection']=='receipt_skew'
    assert report['terminal_receipt_skew_s']==pytest.approx(.08)
    assert report['terminal_object_receipt_age_s']==pytest.approx(.09)
    with pytest.raises(ValueError,match='timeout'):
        audit(watch.report(),samples,None,.35)


def test_watch_distinguishes_the_missing_stale_and_future_inputs():
    watch = FeedbackWatch(1.)
    assert watch.observe(1.1,1_000_000_000,None,1.09,999_000_000)=='object_missing'
    assert watch.observe(1.2,1_000_000_000,1.19,None,None)=='joint_missing'
    assert watch.observe(1.3,1_000_000_000,1.0,1.28,999_000_000)=='object_receipt_age'
    assert watch.observe(1.4,1_000_000_000,1.39,1.0,999_000_000)=='joint_receipt_age'
    assert watch.observe(1.5,1_000_000_000,1.49,1.49,1_001_000_000)=='joint_stamp_age'
