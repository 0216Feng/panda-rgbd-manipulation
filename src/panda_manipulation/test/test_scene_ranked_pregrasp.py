from copy import deepcopy

import pytest

from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3
from panda_manipulation.grasp_standoff import adjust
from panda_manipulation.ordered_lazy_pregrasp import probe_inventory
from panda_manipulation.scene_ranked_pregrasp import FRAME, OBSERVATION, rank, replay
from panda_manipulation.shared_grasp_candidates import shared_payload
from panda_manipulation.shared_nominal_geometry import POLICY as GEOMETRY
from test_ordered_lazy_pregrasp import event


def pose(x=0., y=0., z=0., frame=FRAME):
    return PoseSpec(frame, Vector3(x, y, z), Quaternion(0., 0., 0., 1.))


def fixture(obstacle_y=0., target_y=0., *, world=False):
    payload = shared_payload(pose(.55, target_y, .04), pose(.5, -.3, .04), GEOMETRY)
    scene = event(1, 'READY_WORLD')
    obstacle = dict(id='obstacle_block', header=dict(frame_id='world' if world else FRAME), operation=0,
                    primitives=[dict(type=1, dimensions=[.12, .18, .36])],
                    primitive_poses=[pose(.37, obstacle_y, .90 if world else .18).as_dict()],
                    pose=pose().as_dict(), meshes=[], planes=[], subframe_names=[])
    scene[OBSERVATION] = dict(obstacle=obstacle,
                              base_from_world=pose(z=-.72).as_dict() if world else None)
    queue = [(c['orientation_yaw_offset_deg'], c) for c in adjust(payload['candidates'])]
    task = dict(shared_grasp_contract=payload['shared_grasp_contract'], payload_contact_events=[scene],
                enable_tilted_grasp_standoff=True, enable_lazy_pregrasp=True, enable_scene_ranked_pregrasp=True)
    return queue, scene, task


def test_rank_is_a_complete_stable_permutation_and_can_replay_world_frame():
    queue, scene, task = fixture(world=True)
    ordered, receipt = rank(queue, scene)
    ids = [c['candidate_id'] for _, c in ordered]
    assert len(ids) == len(set(ids)) == 24
    assert set(ids) == {c['candidate_id'] for _, c in queue}
    assert ids[0] == 'shared_palm_v1_pitch-20_yaw00'
    assert receipt['scores'][0]['minimum_um'] > receipt['scores'][-1]['minimum_um']
    assert replay(task, receipt) == ids
    task['scene_pregrasp_ranking'] = receipt
    assert probe_inventory(task) == ids
    base_queue, base_scene, _ = fixture()
    assert rank(base_queue, base_scene)[1] == receipt


@pytest.mark.parametrize('direction', (-1, 1))
def test_side_geometry_can_change_the_first_candidate(direction):
    queue, scene, _ = fixture(direction * .09, -direction * .15)
    ordered, _ = rank(queue, scene)
    first = ordered[0][1]
    assert first['candidate_id'] != 'shared_palm_v1_pitch-20_yaw00'
    assert first['grasp_pose']['position']['y'] * direction < -.15


def test_paired_order_holds_scores_but_executes_centered_geometry():
    from panda_manipulation.scene_ranked_pregrasp import from_contract,paired_rank,PAD_ORDER
    queue,scene,task=fixture()
    contract=task['shared_grasp_contract'];centered=from_contract(contract,'centered')
    original,control=rank(queue,scene)
    shifted,receipt=paired_rank(centered,scene,contract,'centered')
    assert receipt['scores']==control['scores'] and receipt['geometry_basis']==PAD_ORDER
    assert [v['candidate_id'] for _,v in shifted]==[v['candidate_id'] for _,v in original]
    assert shifted[0][1]['grasp_pose']!=original[0][1]['grasp_pose']
    task['center_pad_case']='centered'
    assert replay(task,rank(centered,scene)[1])[0]!=original[0][1]['candidate_id']
    task['center_pad_rank_basis']=PAD_ORDER
    assert replay(task,receipt)[0]==original[0][1]['candidate_id']
    with pytest.raises(ValueError):replay(task,rank(centered,scene)[1])


@pytest.mark.parametrize('damage', ('score', 'world', 'scene_ack', 'sequence', 'prior'))
def test_readback_rejects_a_tampered_or_unacknowledged_rank(damage):
    queue, scene, task = fixture()
    _, receipt = rank(queue, scene)
    task['scene_pregrasp_ranking'] = deepcopy(receipt)
    if damage == 'score':
        task['scene_pregrasp_ranking']['scores'][0]['minimum_um'] += 1
    if damage == 'world':
        scene[OBSERVATION]['obstacle']['primitive_poses'][0]['position']['x'] += .03
    if damage == 'scene_ack':
        scene['apply_acknowledged'] = False
    if damage == 'sequence':
        task['scene_pregrasp_ranking']['ready_scene_sequence'] = 0
    if damage == 'prior':
        task['grip_compare_ik_prior'] = {'unexpected': True}
    with pytest.raises(ValueError):
        probe_inventory(task)
