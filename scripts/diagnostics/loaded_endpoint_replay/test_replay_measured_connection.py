import pytest

from panda_manipulation.ik_consistency import ARM
from replay_measured_connection import joint_error, shortlist


def test_shortlist_keeps_distinct_wrist_values_in_rank_order():
    rows = [dict(index=i,wrist_rad=w) for i,w in enumerate((.75,.75,.81,.72,.87))]
    assert [row['index'] for row in shortlist({'ranked': rows})]==[0,2,3]


def test_joint_error_realizes_motion_in_canonical_joint_order():
    wanted = [.1*i for i in range(7)]
    assert joint_error(ARM[::-1],wanted[::-1],wanted)==0.
    with pytest.raises(ValueError,match='joint vector'):
        joint_error(ARM,wanted[:-1],wanted)
