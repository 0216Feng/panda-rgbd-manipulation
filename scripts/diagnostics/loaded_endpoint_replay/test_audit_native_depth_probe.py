from audit_native_depth_probe import summarize


def test_compare_counts_unique_acquisitions_in_shared_window():
    result = summarize([2,4,5,5,7,10,11],[1,4,4,6,7,11],2,10)
    assert (result['native_unique'],result['ros_unique'],result['matched'])==(4,3,2)
    assert result['observed_only_native_ns']==[5,10]
    assert result['observed_only_ros_ns']==[6]
