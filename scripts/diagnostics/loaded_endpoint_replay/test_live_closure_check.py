from live_closure_check import movement_refusal, target_verdict, verdict


def test_geometry_success_is_not_accepted_after_expiry_or_scene_change():
    assert verdict(1,2,499_999_999,True,True)=='geometry_verified'
    assert verdict(2,2,1,True,True)=='reference_expired'
    assert verdict(1,2,500_000_000,True,True)=='reference_expired'
    assert verdict(1,2,1,False,True)=='scene_changed'
    assert verdict(1,2,1,True,False)=='contact_refused'


def test_unchanged_scene_does_not_make_a_moved_target_stable():
    def sample(y):
        return dict(pose=dict(position=dict(x=.54,y=y,z=.76),
                              orientation=dict(x=0.,y=0.,z=0.,w=1.)))
    assert target_verdict(sample(.1),sample(.101))[2]
    assert not target_verdict(sample(.1),sample(.106))[2]
    found = dict(sample(.106),received_monotonic_s=1.)
    assert movement_refusal(sample(.1),found,now_ns=110,wall_since_candidate_ns=499_999_999,
                            received_at_s=1.02,expires_ns=120)['inside_candidate_lifetime']
    assert not movement_refusal(sample(.1),found,now_ns=120,wall_since_candidate_ns=100,
                                received_at_s=1.02,expires_ns=120)['inside_candidate_lifetime']
