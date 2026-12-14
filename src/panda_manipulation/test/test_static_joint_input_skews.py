import pytest
from panda_manipulation.controlled_target_snapshot import static_joint_input_skews


@pytest.mark.parametrize('change',[None,'old_rgb','old_cloud','restamp','future','publication','float','joint'])
def test_static_sample_skew(change):
    lineage=dict(rgb_stamp_ns=900_000_000,points_stamp_ns=900_000_000,pose_publication_stamp_ns=990_000_000,
                 pose_stamp_is_acquisition_stamp=False)
    sample=dict(detection=dict(input_lineage=lineage),publication_header=dict(stamp_ns=990_000_000))
    joint=1_000_000_000
    if change=='old_rgb':lineage['rgb_stamp_ns']=499_999_999
    if change=='old_cloud':lineage['points_stamp_ns']=1
    if change=='restamp':lineage['pose_stamp_is_acquisition_stamp']=True
    if change=='future':lineage['rgb_stamp_ns']=991_000_000
    if change=='publication':sample['publication_header']['stamp_ns']-=1
    if change=='float':lineage['points_stamp_ns']=900_000_000.
    if change=='joint':joint=0
    if change:
        with pytest.raises(ValueError):static_joint_input_skews(joint,sample)
    else:
        assert static_joint_input_skews(joint,sample)==dict(rgb_stamp_ns=100_000_000,points_stamp_ns=100_000_000,
                                                            pose_publication_stamp_ns=10_000_000)
