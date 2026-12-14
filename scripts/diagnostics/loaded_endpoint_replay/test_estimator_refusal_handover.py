from copy import deepcopy

from live_reference_lease import refusal_matches


def test_handover_refusal_is_bound_to_rgb_bytes_and_publishes_no_pose():
    refusal = dict(state='LOW_VISIBLE_AREA',input_lineage=dict(rgb_stamp_ns=123,
        rgb_frame='camera',rgb_data_sha256='digest',pose_publication_stamp_ns=0,points_stamp_ns=0),
        top_visibility=dict(accepted=False,minimum_ratio=.5,area_ratio=.24))
    assert refusal_matches(refusal,123,'camera','digest')
    assert not refusal_matches(refusal,124,'camera','digest')
    assert not refusal_matches(refusal,123,'other','digest')
    assert not refusal_matches(refusal,123,'camera','changed')
    published = deepcopy(refusal)
    published['input_lineage']['pose_publication_stamp_ns'] = 125
    assert not refusal_matches(published,123,'camera','digest')
