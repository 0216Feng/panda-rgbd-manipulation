from audit_three_depth_probes import compare, window


def test_match_finds_which_stage_observed_each_native_frame():
    audit = compare(window([1,2,3,3,4,5],1,5), {2,3,6}, {3,4})
    assert audit['native_count']==4 and audit['all_three_count']==1
    assert audit['native_only_ns']==[5]
    assert audit['native_and_ros_only_ns']==[2]
    assert audit['native_and_python_only_ns']==[4]
    assert audit['ros_outside_native_ns']==[6]
