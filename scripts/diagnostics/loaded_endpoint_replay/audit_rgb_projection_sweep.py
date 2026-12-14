"""Regrade static projection records with a target-top counterfactual."""
import argparse
from itertools import product
from math import dist
from pathlib import Path
from statistics import median
from xml.etree import ElementTree as ET

import numpy as np

from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.rgbd_target_pose_estimator import largest_red_region, ray_plane_intersection


def image_projection(point, k, t, r):
    camera = r.T @ (point-t)
    if camera[2] <= 0:
        raise ValueError('target top center is behind camera')
    homogeneous = k @ camera
    return homogeneous[:2] / homogeneous[2]


def same_layout(source, world, y):
    original, derived = (ET.parse(path).getroot() for path in (source,world))
    before, after = (tree.find("./world/model[@name='target_cube']/pose") for tree in (original,derived))
    first, second = (pose.text.split() for pose in (before,after))
    if len(first)!=6 or len(second)!=6 or float(second[1])!=y:
        return False
    first[1] = second[1]
    before.text = ' '.join(first)
    return ET.tostring(original)==ET.tostring(derived)


def decompose(uv, top, k, t, r, bias, seed_plane):
    ideal = image_projection(top,k,t,r)
    if not np.allclose(ray_plane_intersection(ideal,k,t,r,top[2]),top,rtol=0,atol=1e-10):
        raise ValueError('nominal top projection does not round-trip')
    projected_top = np.asarray(ray_plane_intersection(uv,k,t,r,top[2]))
    projected_plane = np.asarray(ray_plane_intersection(uv,k,t,r,seed_plane))
    segmentation = (projected_top-top)[:2]
    plane = (projected_plane-projected_top)[:2]
    return dict(ideal_top_uv=ideal.tolist(), centroid_minus_ideal_uv=(uv-ideal).tolist(),
                uncorrected_seed_m=projected_plane.tolist(), observed_ray_at_true_top_m=projected_top.tolist(),
                observed_pixel_term_xy_m=segmentation.tolist(), plane_term_xy_m=plane.tolist(),
                configured_bias_xy_m=bias.tolist(), total_seed_residual_xy_m=(segmentation+plane+bias).tolist())


def silhouette_hull(center, size, k, t, r):
    import cv2

    half = np.asarray(size)/2.
    corners = [image_projection(center+half*sign,k,t,r) for sign in product((-1.,1.),repeat=3)]
    return cv2.convexHull(np.asarray(corners,dtype=np.float32))


def silhouette_centroid(center, size, k, t, r):
    import cv2

    moments = cv2.moments(silhouette_hull(center,size,k,t,r))
    if moments['m00']<=0:
        raise ValueError('degenerate box silhouette')
    return np.array([moments['m10']/moments['m00'],moments['m01']/moments['m00']])


def silhouette_center(uv, size, k, t, r, top_plane):
    """Invert the upright box centroid using an assumed top plane, not Gazebo pose."""
    uv = np.asarray(uv)
    xy = np.asarray(ray_plane_intersection(uv,k,t,r,top_plane)[:2])
    z = top_plane-size[2]/2.

    def project(position):
        return silhouette_centroid(np.r_[position,z],size,k,t,r)

    for _ in range(8):
        prediction = project(xy)
        residual = uv-prediction
        if np.linalg.norm(residual) <= .01:
            return np.r_[xy,z]
        eps = .0001
        jacobian = np.column_stack([(project(xy+d)-prediction)/eps for d in np.eye(2)*eps])
        if not np.isfinite(jacobian).all() or np.linalg.cond(jacobian)>100:
            raise ValueError('silhouette Jacobian is ill-conditioned')
        step = np.linalg.solve(jacobian,residual)
        if np.linalg.norm(step)>.025:
            raise ValueError('silhouette inversion exceeded bounded step')
        xy += step
    raise ValueError('silhouette inversion did not converge')


def verify_sample(path, index, plan, floor):
    import cv2

    stem = f'sample_{index:02}'
    row = read(path/f'{stem}.json')
    for file in (f'{stem}_rgb.png',f'{stem}_mask.png',f'{stem}_base_depth.npy'):
        if row['artifacts'][file] != digest(path/file):
            raise ValueError(f'changed sample bytes: {path/file}')
    obs = row['observation']
    det = obs['detection']
    lineage = det['input_lineage']
    rgb_ns,depth_ns = lineage['rgb_stamp_ns'],lineage['points_stamp_ns']
    if (not floor < min(rgb_ns,depth_ns) <= max(rgb_ns,depth_ns) <= obs['publication_stamp_ns']
            or abs(rgb_ns-depth_ns)>100_000_000 or row['used_for_control'] is not False):
        raise ValueError(f'ineligible sample: {path}/{stem}')
    rgb = cv2.imread(str(path/f'{stem}_rgb.png'),cv2.IMREAD_COLOR)
    mask = cv2.imread(str(path/f'{stem}_mask.png'),cv2.IMREAD_GRAYSCALE)
    region, recomputed_mask = largest_red_region(rgb)
    uv = np.asarray(det['pixel_centroid'])
    if (region is None or not np.array_equal(mask,recomputed_mask)
            or dist(uv,(region.centroid_u,region.centroid_v))>1e-8):
        raise ValueError(f'RGB segmentation differs: {path}/{stem}')
    info = row['camera_info']
    if (rgb.shape[:2] != (info['height'],info['width']) or info['frame'] != lineage['rgb_frame']
            or any(abs(x)>1e-10 for x in info['d'])):
        raise ValueError('unsupported or mismatched live intrinsics')
    k = np.asarray(info['k']).reshape(3,3)
    t,r = (np.asarray(row['rgb_tf'][key]) for key in ('translation_m','rotation'))
    truth = np.asarray(row['gazebo_center_offline_m'])
    top = truth + (0.,0.,plan['nominal_target']['size'][2]/2.)
    bias = np.asarray([lineage['rgb_x_bias_m'],lineage['rgb_y_bias_m']])
    values = decompose(uv,top,k,t,r,bias,lineage['object_height_m'])
    # The perspective silhouette includes side walls, unlike the projected top center.
    size = plan['nominal_target']['size']
    hull_uv = silhouette_centroid(truth,size,k,t,r)
    ideal = np.asarray(values['ideal_top_uv'])
    estimated = silhouette_center(uv,size,k,t,r,lineage['object_height_m'])
    values.update(predicted_silhouette_centroid_uv=hull_uv.tolist(),
                  silhouette_minus_top_uv=(hull_uv-ideal).tolist(),
                  observed_minus_silhouette_uv=(uv-hull_uv).tolist(),
                  experimental_silhouette_center_m=estimated.tolist(),
                  experimental_silhouette_xy_error_m=dist(estimated[:2],truth[:2]))
    actual_residual = np.asarray(det['rgb_seed_base'][:2])-truth[:2]
    if dist(actual_residual,values['total_seed_residual_xy_m'])>1e-8:
        raise ValueError('replayed projection residual differs')
    points = np.load(path/f'{stem}_base_depth.npy',allow_pickle=False)
    nearby = points[(abs(points[:,:2]-truth[:2]) <= .035).all(axis=1)
                    & (abs(points[:,2]-top[2]) <= .004)]
    bounds = None if not len(nearby) else [nearby.min(axis=0).tolist(),nearby.max(axis=0).tolist()]
    return dict(values, rgb_ns=rgb_ns, depth_ns=depth_ns, publication_ns=obs['publication_stamp_ns'],
                segmentation_area_px=region.area_px, top_geometry_points=len(nearby),
                top_geometry_bounds_m=bounds, sample_sha256=digest(path/f'{stem}.json'),
                camera_k=k.tolist(), camera_rotation=r.tolist(), camera_translation=t.tolist())


def audit(root, source):
    scenes = {}
    calibration = None
    for name,y in (('negative',-.10),('center',0.),('positive',.10)):
        path = root/name
        plan,result = (read(path/f'{n}.json') for n in ('plan','result'))
        if (not result['strict_shutdown'] or result['errors'] or len(result['sample_publication_ns'])!=3
                or result['commands'] or result['qualification']
                or plan['source_sha256']!=digest(source) or plan['world_sha256']!=digest(path/'world.sdf')
                or plan['nominal_target']['pose_xyz'][1]!=y or not same_layout(source,path/'world.sdf',y)):
            raise ValueError(f'failed or unbound static run: {path}')
        rows = [verify_sample(path,i,plan,result['floor_ns']) for i in range(3)]
        for field in ('rgb_ns','depth_ns','publication_ns'):
            if len({row[field] for row in rows})!=3:
                raise ValueError('sample reused a camera acquisition or publication')
        if [row['publication_ns'] for row in rows]!=result['sample_publication_ns']:
            raise ValueError('sample schedule differs')
        for row in rows:
            key = [row[k] for k in ('camera_k','camera_rotation','camera_translation')]
            if calibration is not None and key!=calibration:
                raise ValueError('calibration or TF changed across sweep')
            calibration = key
        stages = ('observed_pixel_term_xy_m','plane_term_xy_m','configured_bias_xy_m','total_seed_residual_xy_m')
        medians = {key:[median(row[key][i] for row in rows) for i in range(2)] for key in stages}
        scenes[name] = dict(y_m=y, rows=rows, median_xy_terms_m=medians,
                            result_sha256=digest(path/'result.json'), world_sha256=plan['world_sha256'])
    return dict(policy='static_rgb_projection_decomposition_v1', source_sha256=digest(source), scenes=scenes,
                # The pixel term also includes any mismatch between render projection and recorded K/TF.
                pixel_term_proves_segmentation_only=False, truth_used_offline_only=True,
                silhouette_model_qualified=False,
                used_for_control=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('root','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.root,args.source)
    atomic(args.output,report)
    for name,scene in report['scenes'].items():
        print(name,{k:[round(1000*x,3) for x in v] for k,v in scene['median_xy_terms_m'].items()})
