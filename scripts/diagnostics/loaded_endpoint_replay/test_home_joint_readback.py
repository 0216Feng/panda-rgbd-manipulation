from check_readback_clock_cases import home_cases
from panda_manipulation.start_scene_admission import HOME, NAMES


def test_exact_equal_tick_admits_and_true_single_nanosecond_future_refuses():
    report = home_cases(HOME,[0.]*9,NAMES,93_000_000_000)
    assert report['legacy_equal_tick_refusal']=='future_joint_stamp'
    expect = [None,'future_joint_stamp','stale_joint_stamp','invalid_receipt_age','moving_joint','outside_home']
    assert [row['refusal']['reason'] if row['refusal'] else None for row in report['cases']]==expect
    assert report['cases'][-1]['refusal']['joint']=='panda_finger_joint2'
