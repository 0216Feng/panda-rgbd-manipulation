import pytest

from approach_rgbd_observation import evaluate


def observation(x, rgb, points):
    return dict(position_m=[x,0.,0.], publication_stamp_ns=max(rgb,points)+1,
                detection=dict(segmentation_area_px=100.,input_lineage=dict(rgb_stamp_ns=rgb,points_stamp_ns=points)))


@pytest.mark.parametrize('fault', [None, 'same_rgb', 'same_depth', 'old_depth', 'shift', 'visible_area'])
def test_reobservation_requires_three_fresh_independent_compatible_frames(fault):
    ref = observation(0.,1,2)
    latest = [observation(.001, i if fault != 'same_rgb' else 20,
                          10 if fault == 'old_depth' else 29 if fault == 'same_depth' else i+4) for i in (20,21,22)]
    if fault=='shift':
        latest[-1]['position_m'][0] = .017
    if fault=='visible_area':
        latest[-1]['detection']['segmentation_area_px'] = 25.
    report = evaluate(ref,latest,15)
    assert report['compatible'] is (fault is None)
    assert report['gate_m'] == .002
    assert not report['used_for_control']
