"""Test a fixed, observation-only upright-box visibility check."""
import argparse
from itertools import chain
from math import dist
from pathlib import Path
from statistics import median

import cv2
import numpy as np

from audit_overhead_reference import digest, read
from audit_rgb_projection_sweep import same_layout, silhouette_center, silhouette_hull, verify_sample
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.rgbd_target_pose_estimator import largest_red_region


# Freeze before reviewing the held-out runs. These are diagnostic checks, not controller admission.
HOLDOUT = {'negative_outer': -.13, 'negative_inner': -.06, 'positive_inner': .06, 'positive_outer': .13}
LIMITS = {'min_area_ratio': .85, 'max_area_ratio': 1.15, 'min_iou': .80, 'image_margin_px': 2}
SCORE_XY_M = .002


def visibility(image, size, k, t, r, top_plane):
    region, red = largest_red_region(image)
    if region is None:
        return dict(accepted=False, reason='no_red_component')
    uv = [region.centroid_u,region.centroid_v]
    try:
        candidate = silhouette_center(uv,size,k,t,r,top_plane)
        hull = silhouette_hull(candidate,size,k,t,r)
    except (ValueError,TypeError,np.linalg.LinAlgError):
        return dict(accepted=False, reason='centroid_inversion_failed')
    h,w = red.shape
    margin = LIMITS['image_margin_px']
    vertices = hull.reshape(-1,2)
    x,y,bw,bh = region.bounding_box
    if (np.any(vertices < margin) or np.any(vertices > np.array([w-1,h-1])-margin)
            or min(x,y)<margin or x+bw>w-margin or y+bh>h-margin):
        return dict(accepted=False, reason='silhouette_at_image_border')
    contours, _ = cv2.findContours(red,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    observed = np.zeros_like(red)
    cv2.drawContours(observed,[max(contours,key=cv2.contourArea)],-1,1,cv2.FILLED)
    predicted = np.zeros_like(red)
    cv2.fillConvexPoly(predicted,np.rint(vertices).astype(np.int32),1)
    area_ratio = region.area_px/cv2.contourArea(hull)
    iou = np.count_nonzero(observed & predicted)/np.count_nonzero(observed | predicted)
    failed = []
    if not LIMITS['min_area_ratio'] <= area_ratio <= LIMITS['max_area_ratio']:
        failed.append('area_ratio')
    if iou < LIMITS['min_iou']:
        failed.append('shape_iou')
    metrics = dict(observed_area_px=region.area_px, predicted_area_px=cv2.contourArea(hull),
                   area_ratio=area_ratio, iou=iou, centroid_uv=uv, failed_checks=failed)
    if failed:
        return dict(metrics, accepted=False, reason='incomplete_or_incompatible_silhouette')
    return dict(metrics, accepted=True, center_m=candidate.tolist())


def camera(row):
    info = row['camera_info']
    k = np.asarray(info['k']).reshape(3,3)
    t,r = (np.asarray(row['rgb_tf'][key]) for key in ('translation_m','rotation'))
    return k,t,r


def score_scene(path, source, y, calibration):
    plan,result = (read(path/f'{n}.json') for n in ('plan','result'))
    if (result['strict_shutdown'] is not True or result['errors'] or result['commands'] or result['qualification']
            or plan['cohort'] != 'visibility_holdout' or plan['planned_y_positions_m'] != list(HOLDOUT.values())
            or plan['source_sha256'] != digest(source) or plan['world_sha256'] != digest(path/'world.sdf')
            or not same_layout(source,path/'world.sdf',y) or plan['nominal_target']['pose_xyz'][1]!=y):
        raise ValueError(f'unbound held-out scene: {path}')
    samples = []
    for index in range(3):
        checked = verify_sample(path,index,plan,result['floor_ns'])
        stem = f'sample_{index:02}'
        row = read(path/f'{stem}.json')
        k,t,r = camera(row)
        if not all(np.array_equal(a,b) for a,b in zip((k,t,r),calibration)):
            raise ValueError(f'calibration differs: {path}')
        size = plan['nominal_target']['size']
        plane = row['observation']['detection']['input_lineage']['object_height_m']
        image = cv2.imread(str(path/f'{stem}_rgb.png'))
        prediction = visibility(image,size,k,t,r,plane)
        truth = row['gazebo_center_offline_m']
        xy = dist(prediction['center_m'][:2],truth[:2]) if prediction['accepted'] else None
        original = dist(row['observation']['position_m'][:2],truth[:2])
        samples.append(dict(prediction, offline_xy_error_m=xy, original_xy_error_m=original,
                            scored_pass=xy is not None and xy<=SCORE_XY_M,
                            **{key:checked[key] for key in ('sample_sha256','rgb_ns','depth_ns','publication_ns')}))
    if ([s['publication_ns'] for s in samples] != result['sample_publication_ns']
            or any(len({s[key] for s in samples}) != 3 for key in ('rgb_ns','depth_ns','publication_ns'))):
        raise ValueError(f'held-out acquisition schedule differs: {path}')
    return dict(y_m=y,samples=samples,world_sha256=plan['world_sha256'],result_sha256=digest(path/'result.json'))


def historical_images(run, calibration_row, size, source):
    # Historical images did not retain CameraInfo. Use only as a diagnostic
    # replay with later calibration from the unchanged overhead configuration.
    binding = read(run/'independent_view_audit.json')
    run_result = read(run/'result.json')
    if (binding['physical_grasp'] or binding['qualification']
            or binding['result_sha256'] != digest(run/'result.json')
            or read(run/'plan.json')['world_sha256'] != digest(source)
            or not run_result['strict_shutdown'] or not run_result['approach_executed']
            or not run_result['execution']['approach']['reached']):
        raise ValueError('historical run is not bound to the open-approach audit')
    output = {}
    for stage in ('pre_approach','endpoint'):
        file = f'{stage}_views.json'
        if binding['source_receipts'][file] != digest(run/file):
            raise ValueError('historical view metadata differs')
        views = read(run/file)
        first = views['first_images']['overhead']
        expected = f'{stage}_overhead.png'
        if (first['file'] != expected or first['sha256'] != digest(run/expected)
                or binding['source_receipts'][expected] != first['sha256']):
            raise ValueError('historical overhead image differs')
        image = cv2.imread(str(run/expected))
        info = calibration_row['camera_info']
        if image.shape[:2] != (info['height'],info['width']):
            raise ValueError('historical image dimensions differ')
        plane = calibration_row['observation']['detection']['input_lineage']['object_height_m']
        result = visibility(image,size,*camera(calibration_row),plane)
        witnessed = next(row for row in views['samples']['overhead'] if row['stamp_ns']==first['stamp_ns'])
        if (result['observed_area_px'] != witnessed['area_px']
                or dist(result['centroid_uv'],witnessed['centroid_uv'])>1e-8):
            raise ValueError('historical image does not replay archived segmentation')
        output[stage] = dict(result, image_sha256=first['sha256'], stamp_ns=first['stamp_ns'])
    return output


def audit(root, source, calibration_capture, history, startup_retry=()):
    row = read(calibration_capture/'sample_00.json')
    if not same_layout(source,calibration_capture/'world.sdf',.10):
        raise ValueError('later calibration was not recorded in the same static layout')
    initial = read(calibration_capture/'plan.json')
    if initial['world_sha256'] != digest(calibration_capture/'world.sdf'):
        raise ValueError('later calibration world does not match its plan')
    verify_sample(calibration_capture,0,initial,read(calibration_capture/'result.json')['floor_ns'])
    calibration = camera(row)
    scenes, failed_starts = {}, {}
    for name,y in HOLDOUT.items():
        path = root/name
        if name in startup_retry:
            result = read(path/'result.json')
            if (not result['strict_shutdown'] or not result['errors'] or result['floor_ns'] is not None
                    or result['commands'] or result['qualification'] or result['sample_publication_ns']):
                raise ValueError('retry requires an archived clean stop before observations')
            failed_starts[name] = dict(result_sha256=digest(path/'result.json'), errors=result['errors'])
            path = root/f'{name}_retry'
        scenes[name] = score_scene(path,source,y,calibration)
    history_results = {path.name:historical_images(path,row,initial['nominal_target']['size'],source)
                       for path in history}
    samples = list(chain.from_iterable(scene['samples'] for scene in scenes.values()))
    return dict(policy='silhouette_visibility_holdout_diagnostic_v1', limits=LIMITS, score_xy_m=SCORE_XY_M,
                calibration_sha256=digest(calibration_capture/'sample_00.json'), scenes=scenes,
                failed_starts=failed_starts,
                held_out_pose_count=len(scenes), sample_count=len(samples),
                accepted_and_within_2mm=sum(s['scored_pass'] for s in samples),
                original_within_2mm=sum(s['original_xy_error_m']<=SCORE_XY_M for s in samples),
                historical_rgb_only=history_results, historical_calibration_contemporaneous=False,
                depth_compared_at_live_endpoint=False, used_for_control=False, closure_authorized=False,
                qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('root','source','calibration-capture','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--history',type=Path,nargs='+',required=True)
    parser.add_argument('--startup-retry',choices=HOLDOUT,nargs='*',default=[])
    args = parser.parse_args()
    report = audit(args.root,args.source,args.calibration_capture,args.history,args.startup_retry)
    atomic(args.output,report)
    for name,scene in report['scenes'].items():
        print(name, [s['accepted'] for s in scene['samples']],
              median(s['original_xy_error_m'] for s in scene['samples']),
              median(s['offline_xy_error_m'] for s in scene['samples'] if s['accepted'])
              if any(s['accepted'] for s in scene['samples']) else 'no admitted center')
    print({key:{stage:row['accepted'] for stage,row in scene.items()}
           for key,scene in report['historical_rgb_only'].items()})
