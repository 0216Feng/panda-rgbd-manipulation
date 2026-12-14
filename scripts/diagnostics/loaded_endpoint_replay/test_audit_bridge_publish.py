from audit_bridge_publish import partition


def test_partition_separates_publish_boundary_and_subscriber_losses():
    row = partition({1,2,3,4,6},{2,3,4,5},{2,7},{3})
    assert row['native_not_published_ns']==[1,6]
    assert row['published_not_native_ns']==[5]
    assert row['published_neither_ros_ns']==[4,5]
    assert row['cpp_without_publish_ns']==[7]
    assert row['python_without_publish_ns']==[]
