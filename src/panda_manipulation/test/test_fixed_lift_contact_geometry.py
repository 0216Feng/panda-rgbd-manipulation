"""A shifted point cloud must not make physical-frame claims."""
from copy import deepcopy

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from diagnostics.audit_fixed_lift_contact_geometry import audit_samples, project_pad_faces, stock_tip_centers


def pose(frame, xyz, rot):
    return dict(frame_id=frame, position=dict(zip('xyz', xyz)),
                orientation=dict(zip('xyzw', rot.as_quat())))


def fixture():
    r0 = Rotation.identity()
    hand = pose('world', [0., 0., 0.], r0)
    local = pose('panda_hand', [0., 0., 1.], r0)
    event = dict(nominal_object_in_hand_pose=local, measured_object_in_hand_pose=local,
                 observation=dict(fk_sampling=dict(response_poses=[hand]),
                                  sample=dict(pose=pose('world', [0., 0., 1.], r0))))
    rows = []
    for i, (phase, degrees) in enumerate([('before', 0.)]*3 + [('during', 1.2)] + [('after', 1.2)]*3, 1):
        q = Rotation.from_euler('y', degrees, degrees=True)
        object_xyz = [0., 0., 1.]
        pairs = q.apply([[.002 if phase == 'after' else 0., -.025, 0.], [0., .025, 0.]]) + object_xyz
        rows.append(dict(stamp_ns=i, phase=phase, relative_deg=degrees, hand_world=hand,
                         object_world=pose('world', object_xyz, q), force=dict(bilateral=True,
                             left=dict(centroid_reported=pairs[0].tolist()),
                             right=dict(centroid_reported=pairs[1].tolist()))))
    return rows, event


def test_rotation_around_reported_chord_and_patch_change_timeline():
    rows, event = fixture()
    result = audit_samples(rows, event, 4)
    assert result['world_frame_attested'] is False
    assert result['world_hypothesis']['fit'] is True
    record = result['conditioned_projection']
    assert record['post_lift_rotation_along_chord_deg'] == pytest.approx(-1.2)
    assert record['post_lift_rotation_across_chord_deg'] == pytest.approx(0.)
    assert record['first_patch_displacement_over_marker_ns'] == [5, None]
    assert record['centroid_displacement_at_crossing_hand_mm'] == pytest.approx([0., 0.])


def test_failed_face_fit_preserves_frame_invariant_observations_only():
    rows, event = fixture()
    for row in rows:
        for side in ('left', 'right'):
            row['force'][side]['centroid_reported'][1] += .005
    result = audit_samples(rows, event, 4)
    assert result['median_reported_chord_mm'] == pytest.approx(50.)
    assert result['world_hypothesis']['fit'] is False
    assert result['conditioned_projection'] is None


def test_stock_contact_vertices_use_independent_finger_mounts_and_openings():
    modeled = stock_tip_centers((.008, -.0001, .05), (.025, .026))
    np.testing.assert_allclose(modeled, [[.008, .0249, .1084], [-.008, -.0259, .1084]])


def test_flat_pad_planes_lead_stock_and_stay_on_the_box_faces():
    r = Rotation.from_euler('x', 180., degrees=True)
    vertex = (.008, -.00013, .05)
    result = project_pad_faces(pose('panda_hand', [0., 0., .11], r), vertex)
    assert result['nominal_inward_lead_over_stock_mm'] == pytest.approx(.22)
    assert result['collision_checked'] is result['friction_predicted'] is False
    for face in result['faces']:
        assert face['nominal_footprint_fits'] is True
        assert face['opening_mm'] == pytest.approx(25.35)
        assert face['minimum_edge_margin_mm'] == pytest.approx(17.5)
    off_edge = project_pad_faces(pose('panda_hand', [.08, 0., .11], r), vertex)
    assert not any(face['nominal_footprint_fits'] for face in off_edge['faces'])
    with pytest.raises(ValueError, match='parallel'):
        project_pad_faces(pose('panda_hand', [0., 0., .11], Rotation.identity()), vertex)


@pytest.mark.parametrize('fault', ['duplicate', 'stale_rotation', 'missing_crossing', 'nonfinite'])
def test_inconsistent_evidence_refuses(fault):
    rows, event = fixture()
    rows = deepcopy(rows)
    if fault == 'duplicate':
        rows[1]['stamp_ns'] = rows[0]['stamp_ns']
    elif fault == 'stale_rotation':
        rows[3]['relative_deg'] = 0.
    elif fault == 'missing_crossing':
        rows[3]['force']['bilateral'] = False
    else:
        rows[3]['force']['left']['centroid_reported'][0] = np.nan
    with pytest.raises(ValueError):
        audit_samples(rows, event, 4)
