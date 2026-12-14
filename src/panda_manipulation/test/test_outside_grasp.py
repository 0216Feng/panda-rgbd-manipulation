from copy import deepcopy
from hashlib import sha256
from math import dist
from pathlib import Path

import pytest
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3
from panda_manipulation.outside_grasp import branch_queue, geometry, POLICY
from panda_manipulation.placement_precheck import placement_object_goal
from panda_manipulation.shared_grasp_candidates import shared_payload
from panda_manipulation.shared_nominal_geometry import POLICY as NOMINAL
from panda_manipulation.start_scene_admission import HOME,NAMES


def contract():
    def pose(x,y,z):return PoseSpec('panda_link0',Vector3(x,y,z),Quaternion(0.,0.,0.,1.))
    return shared_payload(pose(.539,.097,.04055),pose(.50,-.30,.041),NOMINAL)['shared_grasp_contract']


def test_bisector_and_explicit_object_goal():
    c=contract(); row=geometry(c)
    xyz=lambda k:list(row[k]['position'].values())
    assert dist(xyz('grasp_pose'),xyz('object_pose'))==pytest.approx(.119)
    assert dist(xyz('pre_grasp_pose'),xyz('grasp_pose'))==pytest.approx(.08)
    assert xyz('pre_grasp_pose')[0]>xyz('grasp_pose')[0]
    row.update(candidate_id=POLICY+'_w1_b2',shared_grasp_policy=POLICY)
    assert placement_object_goal(row,0.,c,object_pose_goal=True)==c['place_center']
    row['place_pose']['position']['x']+=.01
    with pytest.raises(ValueError,match='differs'):placement_object_goal(row,0.,c)


def test_pivot_compensated_pose_matches_native_and_preserves_object_goal():
    from math import sin,cos,pi
    from panda_manipulation.outside_grasp import PITCHED
    c=contract();row=geometry(c,PITCHED)
    for hand,box in [('grasp_pose','target_center'),('place_pose','place_center')]:
        p=row[hand]['position'];center=c[box]['position']
        assert [p[k]-center[k] for k in 'xyz']==pytest.approx([.0698184902995415,0.,.09504038417388472],abs=1e-12)
        assert list(row[hand]['orientation'].values())==pytest.approx([cos(pi/9),0.,-sin(pi/9),0.],abs=1e-12)
    row.update(candidate_id=PITCHED+'_w5_b2',shared_grasp_policy=PITCHED)
    assert placement_object_goal(row,0.,c,object_pose_goal=True)==c['place_center']


def test_centered_stock_moves_pick_and_release_by_the_model_contact_lever_only():
    from panda_manipulation.outside_grasp import CENTERED
    from panda_manipulation.stock_pinch_support import support
    c=contract();original=geometry(c);corrected=geometry(c,CENTERED)
    shift=support()['shift_base_x_m']
    assert -.008<shift<-.007
    for k in ('grasp_pose','pre_grasp_pose','lift_pose','place_pose','retreat_pose'):
        p=deepcopy(original[k]);p['position']['x']+=shift
        assert corrected[k]['orientation']==p['orientation']
        assert corrected[k]['position']==pytest.approx(p['position'])
    corrected.update(candidate_id=CENTERED+'_w6_b2',shared_grasp_policy=CENTERED)
    assert placement_object_goal(corrected,0.,c,object_pose_goal=True)==c['place_center']


def test_upright_checkpoint_checks_tilt_not_yaw_and_fails_closed():
    from math import cos,radians,sin
    from panda_manipulation.outside_grasp import upright_checkpoint
    assert upright_checkpoint((1.,[0.,0.,1.,0.]),1.1)['accepted']
    for tilt,accepted in ((19.99,True),(20.01,False),(42.,False)):
        h=radians(tilt/2)
        assert upright_checkpoint((1.,[0.,sin(h),0.,cos(h)]),1.1)['accepted'] is accepted
    for sample in (None,(0.,[0.,0.,0.,1.]),(1.2,[0.,0.,0.,1.]),(1.,[0.,0.,0.,0.])):
        with pytest.raises(ValueError):upright_checkpoint(sample,1.1)


def test_palm_clearance_keeps_pinch_axis_and_object_goal():
    from panda_manipulation.outside_grasp import CLEAR_PALM,CENTERED
    from panda_manipulation.stock_pinch_support import palm_clearance,verify_palm
    from panda_manipulation.admission_model import installed_descriptions
    xml=installed_descriptions('stock')[0]
    verify_palm(xml)
    with pytest.raises(ValueError):verify_palm(xml.replace('collision/hand.stl','collision/finger.stl'))
    c=contract();old=geometry(c,CENTERED);new=geometry(c,CLEAR_PALM);proof=palm_clearance()
    assert proof['final_gap_bound_m']>=.005 and proof['finger_support_margin_to_box_top_m']>.02
    for key in ('grasp_pose','pre_grasp_pose','lift_pose','place_pose','retreat_pose'):
        p=deepcopy(old[key]);p['position']['z']+=proof['shift_base_z_m']
        assert new[key]['position']==pytest.approx(p['position'])
        assert new[key]['orientation']==p['orientation']
    new.update(candidate_id=CLEAR_PALM+'_w5_b2',shared_grasp_policy=CLEAR_PALM)
    assert placement_object_goal(new,0.,c,object_pose_goal=True)==c['place_center']


def test_upright_readback_requires_all_stage_receipts_for_success():
    from panda_manipulation.outside_grasp import upright_checkpoint,upright_readback_errors
    row=upright_checkpoint((1.,[0.,0.,0.,1.]),1.05)
    t=dict(final_state='SUCCESS',pre_place_transfer_stage_count=1,place_descent_stage_count=1,
        outside_upright_checks=[dict(stage=s,**row) for s in ('pre_place_transfer_stage_1_pose',
            'place_descent_stage_1_pose','place_feedback')])
    assert not upright_readback_errors(t)
    t['outside_upright_checks'].pop(0)
    assert upright_readback_errors(t)
    t['outside_upright_checks'][0]['tilt_deg']=15.
    assert upright_readback_errors(t)


def test_generation_uses_source_model_and_open_side():
    from ament_index_python.packages import get_package_share_directory
    xml=(Path(get_package_share_directory('moveit_resources_panda_description'))/'urdf/panda.urdf').read_text()
    admission=dict(robot_description_sha256=sha256(xml.encode()).hexdigest(),world_sha256='world',
        joint_state=dict(names=NAMES,positions=HOME,stamp_ns=123),
        expected_geometry=dict(boxes=[dict(id=k,size=[.05,.05,.08],pose_xyz=[.25,0.,0.])
            for k in ('target_cube','obstacle_block','static_auxiliary_obstacle')]))
    rows,receipt=branch_queue(contract(),admission,xml)
    assert rows and receipt['candidate_ids']==[r['candidate_id'] for r in rows]
    assert len(set(receipt['candidate_ids']))==len(rows)
    assert all(len(r['outside_pregrasp_joints'])==7 and 0<len(r['outside_release_seeds'])<=3 for r in rows)
    assert not receipt['collision_checked']
    with pytest.raises(ValueError,match='model differs'):branch_queue(contract(),admission,xml+' ')
    invalid=deepcopy(admission);invalid['expected_geometry']['boxes'][1]['pose_xyz'][0]=.49
    with pytest.raises(ValueError,match='open positive-X'):branch_queue(contract(),invalid,xml)


def test_rank_only_complete_outside_branches():
    from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE, select_eligible_result
    a=dict(candidate=dict(candidate_id=POLICY+'_w6_b2',shared_grasp_policy=POLICY,grasp_pitch_offset_deg=45.),
           score=101.,feasible=True,preclose_approach_valid=True,place_endpoint_valid=True,loaded_path_valid=True)
    b=deepcopy(a);b['candidate']['candidate_id']=POLICY+'_w6_b3';b['score']=103.
    chosen,audit=select_eligible_result([a,b],OUTSIDE_SCORE)
    assert chosen is b and audit['selected_candidate_id']==b['candidate']['candidate_id']
    for key in ('feasible','preclose_approach_valid','place_endpoint_valid','loaded_path_valid'):
        with pytest.raises(ValueError):select_eligible_result([dict(b,**{key:False})],OUTSIDE_SCORE)


def test_refined_release_is_bounded_and_only_retries_private_geometry():
    from panda_manipulation.outside_grasp import retry_release_seed
    reason='descent_6: outside segment below 5 mm clearance'
    assert retry_release_seed(reason,0,3) and retry_release_seed(reason,1,3)
    for idx,count in ((2,3),(0,1),(-1,3),(0,4)):
        assert not retry_release_seed(reason,idx,count)
    for refusal in ('execution_status=6','private prediction source unavailable','outside segment joint start differs',
                    'transfer: outside segment scene budget exhausted'):
        assert not retry_release_seed(refusal,0,3)


def test_verified_calibration_binds_nominal_and_measured_grasp(monkeypatch):
    from panda_manipulation import attachment_calibration as cal
    c=contract();row=geometry(c);nominal=deepcopy(row['object_in_hand_pose'])
    row.update(candidate_id=POLICY+'_w6_b2',shared_grasp_policy=POLICY)
    measured=deepcopy(nominal);measured['position']['z']+=.001
    event=dict(calibration=dict(policy=cal.FULL_POSE_POLICY,nominal_object_pose=row['object_pose'],
               nominal_object_in_hand_pose=nominal,measured_object_in_hand_pose=measured))
    row['object_in_hand_pose']=deepcopy(measured)
    monkeypatch.setattr(cal,'event_errors',lambda _:[])
    assert placement_object_goal(row,0.,c,object_pose_goal=True,calibration_event=event)==c['place_center']
    with pytest.raises(ValueError):placement_object_goal(row,0.,c)
    monkeypatch.setattr(cal,'event_errors',lambda _:['scene readback differs'])
    with pytest.raises(ValueError):placement_object_goal(row,0.,c,calibration_event=event)
