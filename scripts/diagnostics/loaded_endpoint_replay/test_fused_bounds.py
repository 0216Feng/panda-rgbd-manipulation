import numpy as np
import pytest
from check_table_center_closure import fused_bounds


def inputs():
    times=[100_000_000,200_000_000,300_000_000]
    top=[dict(state='bounded',lower_xy_m=[0.,0.],upper_xy_m=[.01,.01],z_center_m=.04,z_half_m=.001,
              rgb_ns=t,image_cdr_sha256=str(t)) for t in times]
    side=[dict(valid=True,lower_y_m=.002,upper_y_m=.005,stamp_ns=t,sha256=str(t+1)) for t in times]
    frames=[dict(rgb_stamp_ns=t,cloud_stamp_ns=t,image_cdr_sha256=str(t),publication_stamp_ns=t+5) for t in times]
    sides=[dict(stamp_ns=t,cdr_sha256=str(t+1),overhead_publication_ns=t+5) for t in times]
    return dict(source_sha256='capture',cases=dict(static=top)),dict(source_sha256='capture',cases=dict(static=side)),frames,sides


def test_union_of_intersections_not_intersection_across_frames():
    top,side,frames,sides=inputs()
    side['cases']['static'][0].update(upper_y_m=.006,scored_y_m=999)
    lo,hi=fused_bounds(top,side,frames,sides,'capture')
    np.testing.assert_allclose(lo,[0,.002,.039])
    np.testing.assert_allclose(hi,[.01,.006,.041])


@pytest.mark.parametrize('fault',['unbound','absent','invalid','stale','duplicate','disjoint','nan','wrong_image'])
def test_bad_evidence_fails_closed(fault):
    top,side,frames,sides=inputs()
    if fault=='unbound':side['source_sha256']='other'
    if fault=='absent':frames.pop()
    if fault=='invalid':side['cases']['static'][1]['valid']=False
    if fault=='stale':frames[0]['cloud_stamp_ns']-=51_000_000
    if fault=='duplicate':sides[2]=sides[1]
    if fault=='disjoint':side['cases']['static'][0].update(lower_y_m=.011,upper_y_m=.012)
    if fault=='nan':side['cases']['static'][2]['upper_y_m']=float('nan')
    if fault=='wrong_image':top['cases']['static'][1]['image_cdr_sha256']='other'
    with pytest.raises(ValueError):fused_bounds(top,side,frames,sides,'capture')
