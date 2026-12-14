from copy import deepcopy

import pytest

from panda_manipulation.authoritative_candidate_clearance import ENDPOINT, FIELD, POLICY, verify_selected_receipts
from panda_manipulation.shared_payload_contact import phase_acm


def evidence():
    pose = dict(position=dict(x=0., y=0., z=0.), orientation=dict(x=0., y=0., z=0., w=1.))
    target = dict(id='target_cube', operation=0, header=dict(frame_id='world'), pose=pose,
        primitives=[dict(type=1, dimensions=[.05,.05,.08])], primitive_poses=[pose],
        meshes=[], mesh_poses=[], planes=[], plane_poses=[], subframe_names=[], subframe_poses=[])
    acl = phase_acm(dict(entry_names=['table'], entry_values=[dict(enabled=[False])],
        default_entry_names=[], default_entry_values=[]), 'APPROACH_WORLD')
    scope = dict(world=dict(collision_objects=[target]),
        robot_state=dict(attached_collision_objects=[]), allowed_collision_matrix=acl)
    event = dict(phase='APPROACH_WORLD', sequence=1, expected=scope, apply_acknowledged=True, errors=[])
    statics = [dict(id='table', shape='box', dimensions=[.6,.8,.05], position=[.6,0.,0.],
                    orientation=[0.,0.,0.,1.])]
    initial = dict(model_name='panda', signature=dict(objects=statics,link_padding=[],link_scale=[]))
    receipt = dict(policy=POLICY,service=ENDPOINT,candidate_id='chosen',full=True,sequence=1,
        model_name='panda',statics=deepcopy(statics),ownership=deepcopy(scope),link_padding=[],link_scale=[])
    return dict(payload_contact_events=[event],start_scene_admission=dict(active_scene=initial),
        selected_grasp_candidate_id='chosen',**{FIELD:[receipt]})


def test_selected_candidate_requires_the_authoritative_phase_receipt():
    task=evidence()
    verify_selected_receipts(task)
    task['selected_grasp_candidate_id']='not-scored'
    with pytest.raises(ValueError,match='no authoritative clearance receipt'):
        verify_selected_receipts(task)


def test_stale_phase_receipt_is_rejected():
    task=evidence()
    task['payload_contact_events'][0]['phase']='READY_WORLD'
    with pytest.raises(ValueError,match='outside its admitted approach phase'):
        verify_selected_receipts(task)


def test_geometry_record_is_not_accepted_with_another_world():
    task=evidence()
    task[FIELD][0]['statics'][0]['position'][0]+=.01
    with pytest.raises(ValueError,match='different static geometry'):
        verify_selected_receipts(task)


def test_more_permissive_candidate_acm_is_rejected():
    task=evidence()
    matrix=task[FIELD][0]['ownership']['allowed_collision_matrix']
    matrix['default_entry_names']=['target_cube']
    matrix['default_entry_values']=[True]
    with pytest.raises(ValueError,match='positive payload default'):
        verify_selected_receipts(task)
