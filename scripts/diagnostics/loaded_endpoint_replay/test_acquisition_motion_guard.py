from acquisition_motion_guard import AcquisitionMotionGuard


def pose(index,stamp):
    return dict(sequence=index,ros_ns=stamp,received_ros_ns=stamp,steady_s=stamp/1e9,
                source_frame_id='panda_table',child_frame_id='target_cube')


def test_injected_stale_samples_cannot_fall_back_to_current_stamped_input():
    guard = AcquisitionMotionGuard(dict(frame_id='panda_table',world_sha256='test'),
                                   1_000_000_000,1.,inject=True)
    for i,ns in enumerate(range(1_010_000_000,2_000_000_000,50_000_000),1):
        value,info = guard.observe(ns/1e9,ns,ns,ns/1e9,pose(i,ns),None)
        assert value and info['rejection'] is None and not info['using_deferred']
    value,info = guard.observe(2.01,2_010_000_000,2_010_000_000,2.01,pose(100,2_010_000_000),None)
    assert value is None and info['rejection']=='acquisition_age' and info['using_deferred']
    assert guard.report()['injection']['prior_valid_pairs']==20
