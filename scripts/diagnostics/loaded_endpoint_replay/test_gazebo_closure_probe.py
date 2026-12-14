from collections import deque
from unittest.mock import Mock, patch
from gazebo_closure_probe import ClosureProbe, contact_fingers


def test_only_target_and_exact_scoped_finger_pairs_count():
    def pair(a,b):
        return dict(collision1=dict(name=a),collision2=dict(name=b))
    left = 'panda::panda_leftfinger::collision'
    right = 'panda::panda_rightfinger::collision'
    cube = 'target_cube::link::collision'
    assert contact_fingers([pair(left,cube),pair(cube,right)])=={'panda_leftfinger','panda_rightfinger'}
    assert contact_fingers([pair('table::link::collision',right),
                            pair('panda::panda_leftfinger_padded::collision',cube)])==set()


def test_rolling_window_retains_fresh_tail_instead_of_first_frames():
    probe = ClosureProbe.__new__(ClosureProbe)
    probe.rows = deque(maxlen=500)
    for i in range(800):
        probe.rows.append(dict(stamp_ns=i*1_000_000))
    assert len(probe.recent_contacts(799_000_000))==201
    assert probe.recent_contacts(1_100_000_000)==[]


def test_contact_subscription_created_at_initialization():
    node = Mock()
    with patch('gazebo_closure_probe.ActionClient'):
        probe = ClosureProbe(node,{})
    assert node.create_subscription.call_args.args[1:3]==('/gazebo/target_cube/contacts',probe.receive)
