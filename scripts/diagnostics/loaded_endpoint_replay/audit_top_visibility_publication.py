"""Compare occluded pose publication before and after the overhead visibility guard."""
import argparse
from pathlib import Path
from statistics import median

import cv2
import numpy as np

from audit_overhead_reference import digest, read
from audit_rgb_projection_sweep import verify_sample
from panda_manipulation.rgbd_target_pose_estimator import (
    largest_red_region, ray_plane_intersection, usable_top_footprint)
from panda_manipulation.resumable_experiment import atomic


def visible_controls(root):
    rows = []
    for label in ('negative_outer','negative_inner','positive_inner_retry','positive_outer'):
        path = root/label
        plan,result = (read(path/f'{k}.json') for k in ('plan','result'))
        if (not result['strict_shutdown'] or result['errors'] or result['commands']
                or result['qualification'] or plan['cohort']!='visibility_holdout'):
            raise ValueError('invalid static visibility control')
        for i in range(3):
            verify_sample(path,i,plan,result['floor_ns'])
            data = read(path/f'sample_{i:02}.json')
            img = cv2.imread(str(path/f'sample_{i:02}_rgb.png'))
            region,_ = largest_red_region(img)
            k = np.asarray(data['camera_info']['k']).reshape(3,3)
            t,r = (data['rgb_tf'][key] for key in ('translation_m','rotation'))
            size = plan['nominal_target']['size']
            centroid = ray_plane_intersection((region.centroid_u,region.centroid_v),k,t,r,size[2])
            prediction = usable_top_footprint(region,img.shape,k,t,r,centroid,size[:2],.5)
            if not prediction['accepted']:
                raise ValueError('guard rejected a historical clear-view control')
            rows.append(dict(label=label,area_ratio=prediction['area_ratio'],
                source_sha256=digest(path/f'sample_{i:02}.json')))
    return rows


def audit(run,legacy,holdout):
    windows = [read(path/'rgbd_post_approach.json') for path in (legacy,run)]
    old,new = windows
    old_result,new_result = (read(path/'result.json') for path in (legacy,run))
    for result in (old_result,new_result):
        state = result['execution']['approach']
        if (not result['strict_shutdown'] or result['qualification'] or not state['reached']
                or state['gazebo_translation_m']>.002 or state['gazebo_rotation_rad']>.0174533):
            raise ValueError('expected a stopped approach with no physical target movement')
    plan = read(run/'plan.json')
    if (plan['rgbd_top_visibility_gate']!=.5 or plan.get('gazebo_close_probe')
            or new_result['physical_grasp'] or new['compatible'] or old['compatible']
            or new['samples'] or len(old['samples'])<3
            or not all(s['visibility']=='LOW_VISIBLE_AREA' for s in old['samples'])):
        raise ValueError('expected legacy fragment publication and guarded no-pose refusal')
    reference = new['reference']['detection']['top_visibility']
    diagnostics = new['visibility_refusals']
    log = (run/'launch.log').read_text()
    if (not reference['accepted'] or len(diagnostics)<3
            or log.count('[panda_arm_controller]: Received new action goal')!=2
            or '[panda_hand_controller]: Received new action goal' in log):
        raise ValueError('missing clear-view control, refusal evidence, or open-only command scope')
    rgb = set()
    for status in diagnostics:
        lineage = status['input_lineage']
        guard = status['top_visibility']
        if (status['state']!='LOW_VISIBLE_AREA' or lineage['pose_publication_stamp_ns']!=0
                or lineage['rgb_stamp_ns']<=new['settled_ros_ns'] or lineage['rgb_stamp_ns'] in rgb
                or lineage['points_stamp_ns']!=0 or guard['accepted'] or not 0.<=guard['area_ratio']<.5
                or guard['observed_area_px']!=status['segmentation_area_px']
                or guard['area_ratio']!=guard['observed_area_px']/guard['expected_top_area_px']
                or guard['minimum_ratio']!=.5 or status.get('position') is not None):
            raise ValueError('refused visibility frame acquired an inconsistent pose or lineage')
        rgb.add(lineage['rgb_stamp_ns'])
    return dict(policy='overhead_top_visibility_publication_v1',
        visible_reference_ratio=reference['area_ratio'],
        guarded_post_stop_refusals=len(diagnostics),guarded_post_stop_poses=len(new['samples']),
        guarded_minimum_area_ratio=min(s['top_visibility']['area_ratio'] for s in diagnostics),
        guarded_maximum_area_ratio=max(s['top_visibility']['area_ratio'] for s in diagnostics),
        legacy_post_stop_poses=len(old['samples']),legacy_median_position_delta_m=median(
            s['delta_m'] for s in old['samples']),legacy_median_area_ratio=median(
            s['area_ratio'] for s in old['samples']),guarded_target_motion_m=new_result['execution']['approach']['gazebo_translation_m'],
        legacy_target_motion_m=old_result['execution']['approach']['gazebo_translation_m'],
        source_shas={name:digest(path/'rgbd_post_approach.json') for name,path in (('legacy',legacy),('guard',run))},
        clear_view_controls=visible_controls(holdout),
        commands_after_approach=False,recoveries_verified=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','legacy','holdout','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run,args.legacy,args.holdout)
    atomic(args.output,result)
    print(result)
