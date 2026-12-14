from copy import deepcopy

import pytest

from panda_manipulation.execution_profiles import readback_errors as formal_errors
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3, compose_pose, pose_from_dict
from panda_manipulation.grasp_standoff import OFFSET_M, POSE_KEYS, adjust, readback_errors
from panda_manipulation.placement_precheck import placement_object_goal
from panda_manipulation.shared_grasp_candidates import shared_payload
from panda_manipulation.shared_nominal_geometry import POLICY


def inputs():
    q = Quaternion(0., 0., 0., 1.)
    target = PoseSpec('panda_link0', Vector3(.55, 0., .041), q)
    place = PoseSpec('panda_link0', Vector3(.5, -.3, .041), q)
    return shared_payload(target, place, POLICY)


def values(v):
    return (v.x, v.y, v.z)


def test_center_comparison_translates_only_screened_hand_and_keeps_both_object_goals():
    from panda_manipulation.grasp_standoff import PAD_CASE_ID,CENTER_SHIFT_X_M
    src=inputs()
    original=adjust(src['candidates'],pad_case='original')
    centered=adjust(src['candidates'],pad_case='centered')
    assert original==adjust(src['candidates'])
    assert [c['candidate_id'] for c,b in zip(centered,original,strict=True) if c!=b]==[PAD_CASE_ID]
    changed,=[c for c in centered if c['candidate_id']==PAD_CASE_ID]
    base,=[c for c in original if c['candidate_id']==PAD_CASE_ID]
    for k in POSE_KEYS:
        a,b=map(pose_from_dict,(base[k],changed[k]))
        assert a.orientation==b.orientation
        assert values(b.position)==pytest.approx((a.position.x+CENTER_SHIFT_X_M,a.position.y,a.position.z))
    for key,target in [('grasp_pose','target_center'),('place_pose','place_center')]:
        box=compose_pose(pose_from_dict(changed[key]),pose_from_dict(changed['object_in_hand_pose']),'panda_link0')
        assert values(box.position)==pytest.approx(values(pose_from_dict(src['shared_grasp_contract'][target]).position))
        assert box.orientation.w==pytest.approx(1.)
    with pytest.raises(ValueError):adjust(src['candidates'],pad_case='other')


def test_standoff_preserves_object_goals_waypoint_travel_and_canonical_inventory():
    source = inputs()
    baseline = deepcopy(source)
    modified = adjust(source['candidates'])
    assert source == baseline
    assert [c['candidate_id'] for c in modified] == source['shared_grasp_contract']['shared_grasp_ids']
    assert modified[:8] == source['candidates'][:8]
    for raw, updated in zip(source['candidates'][8:], modified[8:]):
        assert updated['tilted_grasp_standoff_m'] == OFFSET_M
        original = pose_from_dict(raw['object_in_hand_pose'])
        adjusted = pose_from_dict(updated['object_in_hand_pose'])
        assert values(adjusted.position) == pytest.approx((0., 0., original.position.z + OFFSET_M), abs=1e-12)
        shift = None
        for key in POSE_KEYS:
            a, b = pose_from_dict(raw[key]), pose_from_dict(updated[key])
            assert a.orientation == b.orientation
            delta = tuple(y - x for x, y in zip(values(a.position), values(b.position)))
            if shift is None:
                shift = delta
            assert delta == pytest.approx(shift, abs=1e-12)
        desired = placement_object_goal(updated, .001, source['shared_grasp_contract'], object_pose_goal=True)
        assert desired == source['shared_grasp_contract']['place_center']
        for key, target in (('grasp_pose', updated['object_pose']), ('place_pose', desired)):
            placed = compose_pose(pose_from_dict(updated[key]), adjusted, 'panda_link0')
            expected = pose_from_dict(target)
            assert values(placed.position) == pytest.approx(values(expected.position), abs=1e-12)
            assert abs(placed.orientation.w) == pytest.approx(1.)


def evidence():
    source = inputs()
    candidate = adjust(source['candidates'])[8]
    goals = [candidate[k] for k in ('pre_grasp_pose', 'grasp_pose')]
    waypoints = [dict(position=p['position'], orientation=p['orientation']) for p in goals]
    transform = {k: candidate['object_in_hand_pose'][k] for k in ('position', 'orientation')}
    check = dict(private_prediction_sequence=1, success=True)
    return dict(enable_tilted_grasp_standoff=True, enable_continuous_loaded_descent=True,
        shared_grasp_contract=source['shared_grasp_contract'],
        selected_grasp_candidate_id=candidate['candidate_id'],
        grasp_candidate_prevalidation_results=[dict(candidate_id=candidate['candidate_id'],
            preclose_approach_check=check, loaded_path_checks=[dict(stage='lift', private_prediction_sequence=2)])],
        private_prediction_events=[dict(sequence=1, mode=1, phase='READY_WORLD', executed=False,
            request=dict(header=dict(frame_id='panda_link0'), waypoints=waypoints)),
            dict(request=dict(payload=dict(id='target_cube', header=dict(frame_id='panda_hand'),
                                           primitive_poses=[transform])))])


@pytest.mark.parametrize('damage', [None, 'option', 'unguarded', 'target', 'waypoint', 'payload', 'unchecked'])
def test_standoff_binds_used_geometry_without_promoting_to_formal_cohort(damage):
    result = evidence()
    if damage == 'option':
        result['enable_tilted_grasp_standoff'] = False
    elif damage == 'unguarded':
        result['enable_continuous_loaded_descent'] = False
    elif damage == 'target':
        result['shared_grasp_contract']['target_center']['position']['x'] += .01
    elif damage == 'waypoint':
        result['private_prediction_events'][0]['request']['waypoints'][0]['position']['z'] -= OFFSET_M
    elif damage == 'payload':
        result['private_prediction_events'][1]['request']['payload']['primitive_poses'][0]['position']['z'] -= OFFSET_M
    elif damage == 'unchecked':
        result['grasp_candidate_prevalidation_results'][0]['preclose_approach_check']['success'] = False
    assert bool(readback_errors(result, True)) is (damage is not None)
    assert 'tilted grasp standoff' in formal_errors({'enable_tilted_grasp_standoff': True}, result, 'python')[0]


def test_pad_pair_replay_checks_the_placement_hand_not_only_the_pick_waypoints():
    task=evidence();task['center_pad_case']='original'
    hand=adjust(inputs()['candidates'])[8]['place_pose']
    goal={k:deepcopy(hand[k]) for k in ('position','orientation')}
    task['grasp_candidate_prevalidation_results'][0]['place_endpoint_checks']=[dict(private_prediction_sequence=3)]
    task['private_prediction_events'].append(dict(sequence=3,executed=False,mode=0,phase='ATTACHED_DESCENT',
        request=dict(header=dict(frame_id=hand['frame_id']),waypoints=[goal])))
    assert not readback_errors(task,True)
    goal['position']['x']-=.004
    assert readback_errors(task,True)


def test_historical_or_disabled_runs_do_not_require_standoff_records():
    assert readback_errors({}, False) == []
