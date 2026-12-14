from copy import deepcopy
import pytest
from live_outside_pregrasp import view,final_age_check,open_endpoint_metrics,ARM


@pytest.mark.parametrize('damage',[None,'stale_rgb','stale_points','stale_receipt','moved','old_frame','publication','digest'])
def test_live_interlock_checks_both_acquisitions(damage):
    ref=dict(publication_stamp_ns=740_000_000,position_m=[.54,.1,.04],receipt_monotonic_s=.8,
             detection=dict(state='DETECTED',input_lineage=dict(pose_publication_stamp_ns=740_000_000,
                 pose_stamp_is_acquisition_stamp=False,rgb_stamp_ns=700_000_000,points_stamp_ns=700_000_000,
                 rgb_data_sha256='1'*64,points_data_sha256='2'*64)))
    row=deepcopy(ref);row.update(publication_stamp_ns=990_000_000,receipt_monotonic_s=.99)
    lineage=row['detection']['input_lineage']
    lineage.update(pose_publication_stamp_ns=990_000_000,rgb_stamp_ns=950_000_000,points_stamp_ns=950_000_000)
    if damage=='stale_rgb':lineage['rgb_stamp_ns']=1
    if damage=='stale_points':lineage['points_stamp_ns']=1
    if damage=='stale_receipt':row['receipt_monotonic_s']=.49
    if damage=='moved':row['position_m'][0]+=.0021
    if damage=='old_frame':lineage['points_stamp_ns']=700_000_000
    if damage=='publication':row['publication_stamp_ns']-=1
    if damage=='digest':lineage['rgb_data_sha256']='missing'
    if damage:
        with pytest.raises((ValueError,RuntimeError)):view(row,dict(stamp_ns=980_000_000),1_000_000_000,1.,ref)
    else:
        assert view(row,dict(stamp_ns=980_000_000),1_000_000_000,1.,ref)['points_stamp_ns']==30_000_000


@pytest.mark.parametrize('ros,wall',[(2_000_000_000,1.01),(1_000_000_000,2.)])
def test_gate_write_cannot_extend_feedback_freshness(ros,wall):
    with pytest.raises((ValueError,RuntimeError),match='joint receipt expired'):
        final_age_check({},dict(stamp_ns=990_000_000,received_monotonic_s=.99),{},ros,wall)


def test_score_from_reported_arm_in_canonical_order():
    class FK:
        def pose(self,q):
            assert q==list(range(7))
            return [0.,.1,.2,1.,0.,0.,0.]
    state=dict(positions={k:i for i,k in reversed(list(enumerate(ARM)))})
    v=open_endpoint_metrics(FK(),state,[0.,.1003,.2,1.,0.,0.,0.])
    assert v['hand_position_error_m']==pytest.approx(.0003) and v['hand_angle_error_rad']==0.
