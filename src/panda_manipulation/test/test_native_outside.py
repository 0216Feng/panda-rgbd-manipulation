from copy import deepcopy
from hashlib import sha256
from math import cos,pi,sin,sqrt
import pytest
from panda_manipulation.admission_model import installed_descriptions
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.native_outside import check
from panda_manipulation.shared_grasp_candidates import native_parameters
from panda_manipulation.stock_pinch_support import support


def test_native_replay_requires_sensor_center_and_finite_matching_ik():
    from panda_manipulation_cpp.endpoint_fk import propose_hand_branches
    xml=installed_descriptions('stock')[0];lim=source_position_domains(xml)
    hand=[.54+.119/sqrt(2)+support()['shift_base_x_m'],.10,.04+.119/sqrt(2),cos(pi/8),0.,-sin(pi/8),0.]
    b=propose_hand_branches(hand,lim['lower_bounds'],lim['upper_bounds'])[0]
    row=dict(release=False,hand=hand,wrist=b.wrist_index,branch=b.branch,joints=b.joints,
             position_error_m=0.,angle_error_rad=0.,clear=True)
    rec=dict(native_center_stock_pinch=True,grasp_candidate_policy='shared_palm_v1',**native_parameters(),
             start_scene_admission=dict(robot_description_sha256=sha256(xml.encode()).hexdigest()),
             controlled_target_snapshot=dict(body=dict(selected_pose=dict(position=dict(x=.54,y=.10,z=.04)))),
             native_outside_branches=[row],final_state='FAILED')
    assert len(check(rec,xml)[False])==1
    for field,value in [('hand',[hand[0]+.01,*hand[1:]]),('joints',[float('nan')]*7)]:
        other=deepcopy(rec);other['native_outside_branches'][0][field]=value
        with pytest.raises(ValueError):check(other,xml)


def test_midpoints_are_release_only_and_opt_in():
    from panda_manipulation_cpp.endpoint_fk import propose_release_midpoints
    xml=installed_descriptions('stock')[0];lim=source_position_domains(xml)
    hand=[.5767679153,-.3,.1296018628,cos(pi/8),0.,-sin(pi/8),0.]
    b,=[b for b in propose_release_midpoints(hand,lim['lower_bounds'],lim['upper_bounds'])
        if (b.wrist_index,b.branch)==(13,2)]
    row=dict(release=True,hand=hand,wrist=13,branch=2,joints=b.joints,
             position_error_m=0.,angle_error_rad=0.,clear=True)
    rec=dict(native_center_stock_pinch=True,native_model_palm_clearance=True,native_release_midpoints=True,
             grasp_candidate_policy='shared_palm_v1',**native_parameters(),
             start_scene_admission=dict(robot_description_sha256=sha256(xml.encode()).hexdigest()),
             controlled_target_snapshot=dict(body=dict(selected_pose=dict(position=dict(x=.54,y=.10,z=.04)))),
             native_outside_branches=[row],final_state='FAILED')
    assert len(check(rec,xml)[True])==1
    measured=dict(row,calibrated_loaded_check=True,loaded_gap_m=.005)
    assert len(check(dict(rec,native_outside_branches=[measured]),xml)[True])==1
    for changed in (dict(loaded_gap_m=.001356),dict(loaded_gap_m=float('inf')),dict(nominal_open_check=True,open_gap_m=.01)):
        with pytest.raises(ValueError,match='calibrated loaded'):
            check(dict(rec,native_outside_branches=[dict(measured,**changed)]),xml)
    with pytest.raises(ValueError,match='unexpected midpoint'):check(dict(rec,native_release_midpoints=False),xml)
    with pytest.raises(ValueError):check(dict(rec,native_outside_branches=[dict(row,release=False)]),xml)
