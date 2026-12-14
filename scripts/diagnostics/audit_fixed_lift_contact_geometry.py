#!/usr/bin/env python3
"""Relate the fixed lift rotation to its original calibration and contact geometry."""
import argparse
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'src/panda_manipulation')]
from diagnostics.audit_fixed_lift_drift import replay as replay_refusal
from panda_manipulation.attachment_calibration import FULL_POSE_POLICY
from panda_manipulation.finger_contact_geometry import PAD_CENTER_M, PAD_SIZE_M
from panda_manipulation.geometry import pose_from_dict, relative_pose
from panda_manipulation.lift_load_witness import replay as replay_load
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.stock_pinch_support import support, verify_mount


SIDES = ('left', 'right')
HALF_BOX = np.array([.025, .025, .04])
FACE_RESIDUAL_M = .0005
PATCH_MARKER_MM = 1.


def rotation(pose):
    q = np.array([pose['orientation'][a] for a in 'xyzw'])
    if not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1.) > 1e-5:
        raise ValueError('invalid pose orientation')
    return Rotation.from_quat(q)


def position(pose):
    return np.array([pose['position'][a] for a in 'xyz'])


def stock_tip_centers(vertex, openings):
    x, y, z = vertex
    left, right = openings
    return np.array([[x, left + y, .0584 + z], [-x, -right - y, .0584 + z]])


def project_pad_faces(nominal, vertex):
    """Screen the existing pad on this nominal closure, not an execution or force model."""
    box_r, box_p = rotation(nominal), position(nominal)
    if nominal['frame_id'] != 'panda_hand' or not np.isfinite(box_p).all():
        raise ValueError('expected nominal box pose in the hand frame')
    if np.linalg.norm(box_r.apply([0., 1., 0.]) - [0., -1., 0.]) > 1e-8:
        raise ValueError('requires opposing box faces parallel to the finger planes')
    x, y, z = PAD_CENTER_M
    hx, hy, hz = np.asarray(PAD_SIZE_M) / 2.
    leading = hy - y + vertex[1]
    faces = []
    for side, name in zip((1, -1), SIDES, strict=True):
        face = box_p[1] + side * HALF_BOX[1]
        opening = side * face - y + hy
        corners = [[side * (x + dx), face, .0584 + z + dz] for dx, dz in product((-hx, hx), (-hz, hz))]
        local = box_r.inv().apply(np.array(corners) - box_p)
        minimum_edge = min(HALF_BOX[axis] - np.max(np.abs(local[:, axis])) for axis in (0, 2))
        faces.append(dict(finger=name, opening_mm=1000. * opening, minimum_edge_margin_mm=1000. * minimum_edge,
                          face_corners_object_mm=(1000. * local).tolist(),
                          nominal_footprint_fits=bool(0. <= opening <= .04 and minimum_edge > 0. and leading > 0.)))
    return dict(pad_profile='flat_pad_v1', nominal_inward_lead_over_stock_mm=1000. * leading, faces=faces,
                collision_checked=False, friction_predicted=False, qualification=False)


def audit_samples(rows, calibration, first_crossing_ns, *, stock_support=None):
    """Keep contact projection conditional on consistency with the known box faces."""
    nominal, calibrated = (calibration[k] for k in
                           ('nominal_object_in_hand_pose', 'measured_object_in_hand_pose'))
    observation = calibration['observation']
    hand_reference = observation['fk_sampling']['response_poses'][0]
    measured = relative_pose(pose_from_dict(hand_reference), pose_from_dict(observation['sample']['pose']),
                             'panda_hand').as_dict()
    reference = rotation(measured)
    original_wrist = rotation(hand_reference)
    if (not rows or any(a['stamp_ns'] >= b['stamp_ns'] for a, b in zip(rows, rows[1:]))
            or not all(nominal['frame_id'] == p['frame_id'] == 'panda_hand' for p in (measured, calibrated))):
        raise ValueError('ordered samples and a single hand calibration frame required')
    raw_residuals, wrist, rotvecs, hand_centers, object_centers, chord_lengths, stamps, phases = (
        [], [], [], [], [], [], [], [])
    vertices = []
    for row in rows:
        hand, obj, contact = (row[k] for k in ('hand_world', 'object_world', 'force'))
        if any(p['frame_id'] != 'world' or not np.isfinite(position(p)).all() for p in (hand, obj)):
            raise ValueError('expected finite measured world poses')
        rh, ro = rotation(hand), rotation(obj)
        relative = rh.inv() * ro * reference.inv()
        if abs(np.degrees(relative.magnitude()) - row['relative_deg']) > 1e-6:
            raise ValueError('native rotation does not match original calibration reference')
        wrist.append(np.degrees((original_wrist.inv() * rh).magnitude()))
        if not contact['bilateral'] or not all(contact[side] for side in SIDES):
            continue
        points = np.array([contact[side]['centroid_reported'] for side in SIDES])
        if points.shape != (2, 3) or not np.isfinite(points).all():
            raise ValueError('invalid contact centroid')
        in_box = ro.inv().apply(points - position(obj))
        raw_residuals.append(float(np.max(np.abs(in_box[:, 1] - [-HALF_BOX[1], HALF_BOX[1]]))))
        if np.any(np.abs(in_box) > HALF_BOX + FACE_RESIDUAL_M):
            raw_residuals[-1] = max(raw_residuals[-1], float(np.max(np.abs(in_box) - HALF_BOX)))
        hand_centers.append(rh.inv().apply(points - position(hand)))
        if stock_support is not None:
            vertices.append(stock_tip_centers(stock_support['first_contact_finger_xyz_m'], row['finger_position_m']))
        object_centers.append(in_box)
        chord_lengths.append(float(np.linalg.norm(points[0] - points[1])))
        rotvecs.append(np.degrees(relative.as_rotvec()))
        stamps.append(row['stamp_ns'])
        phases.append(row['phase'])

    before, after = (np.array([p == phase for p in phases]) for phase in ('before', 'after'))
    if np.count_nonzero(before) < 3 or np.count_nonzero(after) < 3 or first_crossing_ns not in stamps:
        raise ValueError('complete contact patches around the lift and at the crossing required')
    raw_residuals = np.asarray(raw_residuals)
    result = dict(paired_patches=len(stamps), baseline_patches=int(before.sum()), post_lift_patches=int(after.sum()),
                  maximum_wrist_rotation_deg=max(wrist),
                  nominal_to_calibrated_deg=float(np.degrees((rotation(calibrated) * rotation(nominal).inv()).magnitude())),
                  raw_to_calibrated_deg=float(np.degrees((rotation(calibrated) * reference.inv()).magnitude())),
                  median_reported_chord_mm=float(1000. * np.median(chord_lengths)),
                  world_frame_attested=False, world_hypothesis=dict(
                      max_side_residual_mm=float(1000. * raw_residuals.max()),
                      checked_patches=len(stamps), fit=bool(np.all(raw_residuals <= FACE_RESIDUAL_M)),
                      max_allowed_residual_mm=1000. * FACE_RESIDUAL_M),
                  conditioned_projection=None)
    if not result['world_hypothesis']['fit']:
        return result

    centers = np.array(hand_centers)
    initial = np.median(centers[before], axis=0)
    chord = initial[0] - initial[1]
    length = np.linalg.norm(chord)
    if length < 1e-9:
        raise ValueError('degenerate baseline contact chord')
    chord /= length
    post = np.median(np.array(rotvecs)[after], axis=0)
    along = float(np.dot(post, chord))
    delta = 1000. * np.linalg.norm(centers - initial, axis=2)
    used = stamps.index(first_crossing_ns)
    crossing = next(row for row in rows if row['stamp_ns'] == first_crossing_ns)
    object_patches = np.asarray(object_centers)
    result['conditioned_projection'] = dict(
        model='positions_fit_opposed_object_faces_under_world_coordinate_hypothesis',
        baseline_chord_left_minus_right_hand=chord.tolist(),
        post_lift_rotation_vector_hand_deg=post.tolist(),
        post_lift_rotation_along_chord_deg=along,
        post_lift_rotation_across_chord_deg=float(np.linalg.norm(post - along * chord)),
        baseline_object_centroids_mm=(1000. * np.median(object_patches[before], axis=0)).tolist(),
        crossing_object_centroids_mm=(1000. * object_patches[used]).tolist(),
        centroid_displacement_at_crossing_hand_mm=delta[used].tolist(),
        maximum_centroid_displacement_hand_mm=delta.max(axis=0).tolist(),
        first_patch_displacement_over_marker_ns=[
            next((t for t, step in zip(stamps, delta[:, side], strict=True) if step > PATCH_MARKER_MM), None)
            for side in range(2)], descriptive_displacement_marker_mm=PATCH_MARKER_MM,
        crossing_sim_ns=first_crossing_ns, crossing_pose_bracket_ns=crossing.get('pose_gap_ns'))
    if stock_support is not None:
        errors = 1000. * np.linalg.norm(centers - vertices, axis=2)
        result['conditioned_projection']['stock_vertex_check'] = dict(
            mesh_sha256=stock_support['mesh_sha256'],
            median_baseline_distance_mm=np.median(errors[before], axis=0).tolist(),
            crossing_distance_mm=errors[used].tolist())
        result['existing_pad_closed_pose_projection'] = project_pad_faces(nominal,
            stock_support['first_contact_finger_xyz_m'])
    return result


def audit(directory):
    from panda_manipulation.admission_model import installed_descriptions

    task_dir = directory / 'python'
    result_path = task_dir / 'result.json'
    raw = result_path.read_bytes()
    result = json.loads(raw)
    task = result['pipeline_result']
    sealed = json.loads((directory / 'diagnostic.json').read_bytes())
    guard = replay_refusal(task_dir)
    load, rows = replay_load(directory / 'lift-native.jsonl', task, task_dir / 'world.sdf')
    event, = (e['calibration'] for e in task['payload_contact_events'] if 'calibration' in e)
    box, = (b for b in task['start_scene_admission']['expected_geometry']['boxes'] if b['id'] == 'target_cube')
    if (guard != sealed['drift'] or load != sealed['contact_load'] or sealed['formal_slots'] != 0
            or sealed['task']['integrity_errors'] or load['classification'] != 'persistent_at_lift_end'
            or load['first_crossing'] is None or result['strict_shutdown_verified'] is not True
            or task['finger_contact_profile'] != 'stock' or event['policy'] != FULL_POSE_POLICY
            or box['size'] != (2. * HALF_BOX).tolist()):
        raise ValueError('expected the sealed stock fixed lift refusal without transfer dispatch')
    urdf, _ = installed_descriptions('stock')
    verify_mount(urdf)
    return dict(policy='fixed_lift_contact_geometry_v1', result_sha256=sha256(raw).hexdigest(),
                trace_sha256=load['trace_sha256'], source_commit=guard['source_commit'],
                candidate=guard['selected_branch'], first_transfer_dispatched=False, formal_slots=0,
                causal_claim=False, wrench_frame_assumed=False,
                geometry=audit_samples(rows, event, load['first_crossing']['stamp_ns'], stock_support=support()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT / 'artifacts/runs'):
        parser.error('expected a new private output in artifacts/runs')
    output = audit(args.capture)
    atomic(args.output, output)
    print(json.dumps(output, indent=2))
