"""Compare endpoint contact geometry and reported wrench magnitudes."""
import argparse
from math import dist, isfinite
from pathlib import Path
from statistics import median

from audit_overhead_reference import digest, read
from gazebo_closure_probe import FINGERS, contact_fingers
from panda_manipulation.resumable_experiment import atomic


def xyz(value):
    values = [value[k] for k in 'xyz']
    if not all(isfinite(v) for v in values):
        raise ValueError('nonfinite contact vector')
    return values


def contact_frame(row):
    by_finger = {finger:dict(points=[], magnitudes=[], paired_force_error=[]) for finger in FINGERS}
    missing_force = 0
    frames = set()
    for contact in row['contacts']:
        fingers = contact_fingers([contact])
        if len(fingers)!=1:
            continue
        finger = by_finger[next(iter(fingers))]
        positions = [xyz(p) for p in contact['positions']]
        finger['points'].extend(positions)
        if not positions or len(positions)!=len(contact['wrenches']):
            missing_force += 1
            continue
        for wrench in contact['wrenches']:
            a,b = (xyz(wrench[f'body_{i}_wrench']['force']) for i in (1,2))
            finger['magnitudes'].append(dist(a,(0.,0.,0.)))
            finger['paired_force_error'].append(dist(a,[-x for x in b]))
            frames.add(wrench['header']['frame_id'])
    if any(not finger['points'] for finger in by_finger.values()):
        return None
    left,right = (by_finger[k] for k in ('panda_leftfinger','panda_rightfinger'))
    centers = [[sum(p[i] for p in finger['points'])/len(finger['points']) for i in range(3)]
               for finger in (left,right)]
    result = dict(centroid_z_difference_m=centers[0][2]-centers[1][2],
                  centroid_separation_m=dist(*centers),
                  point_counts=[len(finger['points']) for finger in (left,right)],
                  force_frames=sorted(frames),force_array_mismatches=missing_force)
    if not missing_force and all(f['magnitudes'] for f in (left,right)):
        force = [sum(f['magnitudes']) for f in (left,right)]
        result.update(sum_point_force_magnitudes=force,
                      normalized_magnitude_imbalance=abs(force[0]-force[1])/sum(force) if sum(force) else None,
                      maximum_pair_antisymmetry_error=max(left['paired_force_error']+right['paired_force_error']))
    return result


def summarize(rows):
    frames = []
    seen = set()
    for row in rows:
        if row['stamp_ns'] in seen:
            continue
        seen.add(row['stamp_ns'])
        value = contact_frame(row)
        if value is not None:
            frames.append(value)
    forces = [f for f in frames if 'sum_point_force_magnitudes' in f]
    nonzero = [f['normalized_magnitude_imbalance'] for f in forces
               if f['normalized_magnitude_imbalance'] is not None]
    return dict(bilateral_geometry_frames=len(frames),complete_force_frames=len(forces),
                median_signed_centroid_z_gap_m=median(f['centroid_z_difference_m'] for f in frames)
                    if frames else None,
                median_absolute_centroid_z_gap_m=median(abs(f['centroid_z_difference_m']) for f in frames)
                    if frames else None,
                median_centroid_separation_m=median(f['centroid_separation_m'] for f in frames)
                    if frames else None,
                median_sum_point_force_magnitudes=[median(f['sum_point_force_magnitudes'][i] for f in forces)
                    for i in range(2)] if forces else None,
                median_normalized_magnitude_imbalance=median(nonzero) if nonzero else None,
                maximum_pair_antisymmetry_error=max((f['maximum_pair_antisymmetry_error'] for f in forces),
                    default=None),
                force_frames=sorted({frame for f in forces for frame in f['force_frames']}))


def cohort_ranges(runs):
    result = {}
    for passed in (True,False):
        rows = [row for row in runs.values() if row['translation_verified'] is passed]
        group = result['translation_pass' if passed else 'translation_refused'] = dict(runs=len(rows))
        for stage in ('close','lift_endpoint'):
            summaries = [row['stages'][stage]['summary'] for row in rows]
            stage_result = group[stage] = dict(
                complete_force_frames=sum(s['complete_force_frames'] for s in summaries))
            for name in ('median_absolute_centroid_z_gap_m','median_normalized_magnitude_imbalance'):
                values = [s[name] for s in summaries if s[name] is not None]
                stage_result[name+'_range'] = [min(values),max(values)] if values else None
    return result


def audit(runs):
    from audit_gazebo_probe_lift import audit as audit_lift

    output = {}
    for run in runs:
        audited = audit_lift(run)
        close, lift = (run/f'gazebo_{stage}_result.json' for stage in ('close','lift'))
        data = read(lift)
        if run.name in output or not audited['closure']['contact_verified']:
            raise ValueError('expected unique verified closures')
        output[run.name] = dict(translation_verified=audited['verified'],
            coupling_error_m=dist(audited['hand_delta_m'],audited['object_delta_m']),
            stages={name:dict(summary=summarize(read(path)['contacts']),sha256=digest(path))
                    for name,path in (('close',close),('lift_endpoint',lift))},
            sampled_lift_attitude=data.get('attitude'))
    return dict(policy='archived_lift_contact_distribution_v1',runs=output,
                cohort_ranges=cohort_ranges(output),
                forces_are_reported_point_magnitudes_not_net_normal_force=True,
                endpoint_only=True,causal_claim=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs',type=Path,nargs='+',required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.runs)
    atomic(args.output,result)
    for name,row in result['runs'].items():
        print(name,row['translation_verified'],
              row['stages']['close']['summary'],row['stages']['lift_endpoint']['summary'])
