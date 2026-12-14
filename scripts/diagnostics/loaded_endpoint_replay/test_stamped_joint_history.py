from types import SimpleNamespace as NS

from acquisition_motion_guard import check_history
from panda_manipulation.start_scene_admission import HOME, NAMES
from stamped_joint_history import StampedJointHistory


def joint(ns,first):
    sec,nanosec = divmod(ns,1_000_000_000)
    return NS(header=NS(stamp=NS(sec=sec,nanosec=nanosec)),name=NAMES[:],
              position=[first,*HOME[1:]],velocity=[0.]*9)


def test_delayed_acquisition_uses_positions_of_matching_joint_sample_not_latest():
    history = StampedJointHistory()
    history.push(joint(1_000_000_000,.02),1.)
    history.push(joint(1_050_000_000,.04),1.05)
    history.push(joint(1_110_000_000,.08),1.11)
    src = dict(ros_ns=1_016_000_000,received_ros_ns=1_100_000_000,steady_s=1.1,
               source_frame_id='panda_table',child_frame_id='target_cube')
    binding = {'frame_id':'panda_table'}
    evidence = check_history(1.112,1_112_000_000,history,src,None,0,binding)
    assert evidence['rejection'] is None
    assert evidence['joint_witness']['positions'][0]==.02
    assert evidence['joint_stamp_ns']==1_000_000_000
    later = check_history(1.181,1_181_000_000,history,src,None,0,binding)
    assert later['rejection']=='acquisition_age'


def test_invalid_joint_feedback_clears_history_instead_of_reusing_older_reading():
    history = StampedJointHistory()
    history.push(joint(1_000_000_000,.02),1.)
    malformed = joint(1_010_000_000,.03)
    malformed.velocity = []
    history.push(malformed,1.01)
    assert history.select(1_000_000_000,1_020_000_000,1.02) is None
    assert history.fault=='incomplete_or_invalid_joint_history'
