import itertools
import json
from pathlib import Path

import pytest

from panda_manipulation.geometry import compose_pose, pose_from_dict, rotate_vector, Vector3
from panda_manipulation.shared_grasp_candidates import shared_payload


def test_frozen_endpoint_contact_agrees_with_observed_wrong_attachment_rotation():
    root = Path(__file__).resolve().parents[3]
    result = json.loads((root / 'artifacts/baselines/execution_descent_diagnostic_20261003/capture'
                        '/shared_hand_python_descent_diagnostic_20261003/result.json').read_text())
    pipeline = result['pipeline_result']
    report = pipeline['rejected_execution_descent_diagnostics'][0]
    assert result['final_state'] == 'FAILED' and report['endpoint_valid'] is False
    assert report['executed'] is report['collision_policy_modified'] is False
    assert report['contacts'][0]['body_1'] == 'table'
    assert report['contacts'][0]['body_2'] == 'target_cube'
    obj = report['scene_snapshot']['attached_objects'][0]['object']
    observed = dict(frame_id='panda_hand', **obj['pose'])
    contract = pipeline['shared_grasp_contract']
    candidates = shared_payload(pose_from_dict(contract['target_center']), pose_from_dict(contract['place_center']))['candidates']
    candidate = next(c for c in candidates if c['candidate_id'] == pipeline['selected_grasp_candidate_id'])
    hand = pose_from_dict(report['target_hand_pose'])
    dims = obj['primitives'][0]['dimensions']

    def minimum_z(local):
        center = compose_pose(hand, pose_from_dict(local), 'panda_link0')
        corners = [rotate_vector(Vector3(*[s * d / 2 for s, d in zip(signs, dims)]), center.orientation).z
                   + center.position.z for signs in itertools.product((-1, 1), repeat=3)]
        return min(corners), center

    wrong_z, wrong_center = minimum_z(observed)
    correct_z, correct_center = minimum_z(candidate['object_in_hand_pose'])
    assert -wrong_z == pytest.approx(report['contacts'][0]['depth_m'], abs=1e-6)
    assert correct_z > .001
    assert wrong_center.position.as_dict() == pytest.approx(correct_center.position.as_dict(), abs=1e-12)
