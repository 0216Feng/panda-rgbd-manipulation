from audit_live_home import home_errors
from panda_manipulation.start_scene_admission import HOME, NAMES, POSITION_LIMITS


def test_home_rejects_moving_arm_and_reports_finger_position_separately():
    sample = dict(names=NAMES,positions=HOME[:7]+[.035,.035],velocities=[0.]*9,
                  receipt_age_s=.01,header_age_s=.01,positions_rewritten=False,timestamps_rewritten=False)
    errors = home_errors(sample)
    assert max(errors[:7])==0.
    assert all(error>limit for error,limit in zip(errors[-2:],POSITION_LIMITS[-2:],strict=True))
    sample['velocities'][0] = .03
    assert home_errors(sample) is None
