"""Check whether recorded payload rotation aligns with the pinch axis."""
import argparse
from math import atan2, dist, isfinite
from pathlib import Path
from statistics import mean

from audit_lift_motion_trace import audit as audit_trace
from audit_overhead_reference import digest, read
from gazebo_closure_probe import contact_fingers
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.geometry import Quaternion, Vector3, pose_from_dict, quaternion_multiply, rotate_vector
from panda_manipulation.resumable_experiment import atomic


def dot(a, b):
    return sum(x*y for x,y in zip(a,b,strict=True))


def unit(vector):
    length = dist(vector, [0.]*3)
    if not isfinite(length) or length <= 1e-12:
        raise ValueError('invalid contact or rotation axis')
    return [x/length for x in vector]


def conjugate(q):
    return Quaternion(-q.x,-q.y,-q.z,q.w)


def motion_axis(before, after):
    if min(dist([0.]*4, list(vars(q).values())) for q in (before,after)) < 1e-12:
        raise ValueError('invalid orientation')
    delta = quaternion_multiply(after.normalized(),conjugate(before.normalized())).normalized()
    if delta.w < 0.:
        delta = Quaternion(-delta.x,-delta.y,-delta.z,-delta.w)
    v = [delta.x,delta.y,delta.z]
    sine = dist(v,[0.]*3)
    return (unit(v),2.*atan2(sine,delta.w)) if sine > 1e-12 else (None,0.)


def xyz(vector):
    values = [vector[k] for k in 'xyz']
    if not all(isfinite(v) for v in values):
        raise ValueError('nonfinite contact vector')
    return values


def contact_geometry(row):
    if 'contact_witness' not in row:
        return None
    now = pose_from_dict(row['pose'])
    fingers = {name: ([],[]) for name in ('panda_leftfinger','panda_rightfinger')}
    for contact in row['contact_witness']['contacts']:
        labels = contact_fingers([contact])
        if len(labels) == 1:
            points,normals = fingers[next(iter(labels))]
            points.extend(xyz(p) for p in contact['positions'])
            normals.extend(unit(xyz(n)) for n in contact['normals'])
    if any(not points or len(points)!=len(normals) for points,normals in fingers.values()):
        return None
    centroid = [[mean(axis) for axis in zip(*points,strict=True)] for points,_ in fingers.values()]
    pinch = unit([a-b for a,b in zip(*centroid,strict=True)])
    def object_point(p):
        shift = Vector3(*(a-b for a,b in zip(p,now.position.as_dict().values(),strict=True)))
        return rotate_vector(shift,conjugate(now.orientation))

    local,face_errors,normal_alignment = [],[],[]
    normals = [normal for _,group in fingers.values() for normal in group]
    oriented = [[(-x if dot(pinch,n)<0. else x) for x in n] for n in normals]
    normal_axis = unit([mean(axis) for axis in zip(*oriented,strict=True)])
    for center,(points,group) in zip(centroid,fingers.values(),strict=True):
        local.append(list(object_point(center).as_dict().values()))
        face_errors.append(max(abs(abs(object_point(p).x)-.025) for p in points))
        normal_alignment.append(min(abs(dot(normal_axis,n)) for n in group))
    return dict(centroid_axis_from_right_to_left=pinch,mean_contact_normal_axis=normal_axis,
                world_centroids_m=centroid,
                reconstructed_object_local_centroids_m=local,
                maximum_side_plane_residual_m=max(face_errors),
                minimum_alignment_with_mean_normal_axis=min(normal_alignment))


def audit_run(run):
    audit = audit_trace(run)
    path = run/'gazebo_lift_motion_trace.json'
    trace = read(path)
    if digest(path)!=audit['trace_sha256']:
        raise ValueError('lift trace changed after source audit')
    reference = trace['object_reference']['pose']
    before = pose_from_dict(reference).orientation
    samples = trace['samples']
    peak = max(samples,key=lambda row: rotation_distance(reference,row['pose']))
    crossing = next((row for row in samples if row['elapsed_ns']==
        audit['motion']['first_rotation_over_5deg_ns']),None)
    initial = next((row for row in samples if contact_geometry(row) is not None),None)
    selected = {}
    for label,row in (('first_contact',initial),('rotation_crossing',crossing),('peak',peak)):
        if row is None:
            continue
        axis,angle = motion_axis(before,pose_from_dict(row['pose']).orientation)
        geometry = contact_geometry(row)
        if geometry is not None:
            geometry['contact_age_ns'] = trace['dispatch_ns']+row['elapsed_ns']-row['contact_witness']['stamp_ns']
        selected[label] = dict(elapsed_ns=row['elapsed_ns'],axis_in_world=axis,rotation_rad=angle,
            rotation_axis_alignment_with_normal=abs(dot(axis,geometry['mean_contact_normal_axis']))
                if axis is not None and geometry is not None else None, geometry=geometry)
    return dict(trace_sha256=audit['trace_sha256'],samples=selected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path,nargs='+',required=True)
    parser.add_argument('--output', type=Path,required=True)
    args = parser.parse_args()
    data = dict(policy='sampled_pinch_axis_alignment_v1',causal_claim=False,qualification=False,
                runs={run.name:audit_run(run) for run in args.runs})
    atomic(args.output,data)


if __name__ == '__main__':
    main()
