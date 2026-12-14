from acquisition_pair_comparison import AcquisitionComparison
from audit_acquisition_pair_comparison import audit
from paired_feedback_watch import FeedbackWatch


def test_source_eligible_can_coexist_with_receipt_skew_and_is_not_control_authority():
    receipt = FeedbackWatch(1.)
    assert receipt.observe(1.2,1000000000,1.1,1.19,980000000)=='receipt_skew'
    model = AcquisitionComparison(dict(frame_id='panda_table',world_sha256='fixed'))
    pose = dict(ros_ns=975000000,received_ros_ns=990000000,steady_s=1.18,
                source_frame_id='panda_table',child_frame_id='target_cube')
    model.observe(receipt.tail[-1],pose,None)
    assert receipt.observe(1.21,1010000000,1.1,1.20,985000000)=='receipt_skew'
    model.observe(receipt.tail[-1],pose,None)
    report = audit(model.report({}),receipt.report(),'fixed')
    assert report['eligible_when_receipt_skew']==1
    assert report['contrast']['acquisition_skew_ns']==5_000_000
    assert report['counts']['no_new_acquisition']==1
    assert report['used_for_control'] is False
