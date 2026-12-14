import pytest
from panda_manipulation.rgbd_target_pose_estimator import admissible_pair,pending_pair_status


@pytest.mark.parametrize('pair,ok',[
    ((980_000_000,995_000_000),True),((995_000_000,980_000_000),True),
    ((900_000_000,980_000_000),False),((920_000_000,970_000_000),False),
    ((1000000001,999000000),False),((200000000,202000000),False),
    ((800000000,800000001),False)])
def test_pair_requires_new_fresh_unmodified_exposures(pair,ok):
    assert admissible_pair(pair,(800_000_000,800_000_000),10**9)==ok


def test_future_exposure_waits_for_real_clock_or_expires():
    pair=(980_000_000,1_001_000_000);last=(0,0)
    assert pending_pair_status(pair,last,1_000_000_000,.01)=='wait'
    assert pending_pair_status(pair,last,1_001_000_000,.015)=='ready'
    assert pending_pair_status(pair,last,1_000_000_000,.501)=='drop'
    assert pending_pair_status(pair,pair,1_001_000_000,.02)=='drop'
