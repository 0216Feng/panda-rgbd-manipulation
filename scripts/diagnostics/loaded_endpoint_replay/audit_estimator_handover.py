"""Verify that dual-view recovery used a refusal of the exact estimator image."""
import argparse
from math import dist
from pathlib import Path

import cv2
import numpy as np

from audit_online_reference import audit as audit_lease
from audit_overhead_reference import digest, read
from live_reference_lease import refusal_matches
from panda_manipulation.rgbd_target_pose_estimator import (
    largest_red_region, ray_plane_intersection, usable_top_footprint)
from panda_manipulation.resumable_experiment import atomic


def audit(run,source,*,with_closure=False,with_full_chain=False):
    plan,result = (read(run/f'{f}.json') for f in ('plan','result'))
    if (plan.get('estimator_refusal_handover') is not True or plan.get('rgbd_top_visibility_gate')!=.5
            or plan.get('gazebo_close_probe') and not with_closure
            or plan.get('gazebo_lift_probe') and not with_full_chain
            or with_full_chain and not plan.get('estimator_bound_full_diagnostic')
            or result['physical_grasp'] or not result['strict_shutdown']):
        raise ValueError('expected an open-only guarded handover')
    lease = audit_lease(run,source)
    witness = read(run/'endpoint_silhouette_witness.json')
    frames = {row['stamp_ns']:row for row in witness['rows']}
    reviewed = []
    reference = read(run/'live_reference_lease.json')['reference_m']
    for event in lease['events']:
        if event['event']!='observation':
            continue
        stamp = event['stamps_ns'][0]
        row = frames[stamp]
        refusal = event.get('estimator_refusal')
        if (not refusal_matches(refusal,stamp,row['frame'],row['source_sha256'])
                or not event['overhead_refused'] or event['used_for_control'] or event['closure_authorized']):
            raise ValueError('lease observation lacks the exact estimator refusal')
        file = run/row['file']
        if digest(file)!=row['sha256']:
            raise ValueError('estimator refusal image changed')
        image = cv2.imread(str(file))
        region,_ = largest_red_region(image)
        k,t,r = np.asarray(row['k']).reshape(3,3),row['translation_m'],row['rotation']
        plane = refusal['input_lineage']['object_height_m']
        center = ray_plane_intersection((region.centroid_u,region.centroid_v),k,t,r,plane)
        actual = usable_top_footprint(region,image.shape,k,t,r,center,(.05,.05),.5)
        guard = refusal['top_visibility']
        if (actual['accepted'] or actual['reason']!=guard.get('reason')
                or abs(actual['area_ratio']-guard['area_ratio'])>1e-9):
            raise ValueError('refusal does not replay from the recorded estimator image')
        reviewed.append(dict(rgb_stamp_ns=stamp,depth_stamps_ns=event['stamps_ns'][1:],
            rgb_sha256=row['source_sha256'],area_ratio=actual['area_ratio'],
            center_m=event['center_m'],center_delta_m=dist(reference,event['center_m'])
                if reference is not None and event['center_m'] is not None else None,
            disposition=event['state'],reason=event['reason']))
    log = (run/'launch.log').read_text()
    hands = log.count('[panda_hand_controller]: Received new action goal')
    arms = log.count('[panda_arm_controller]: Received new action goal')
    if (not reviewed or (not with_full_chain and (arms!=2
            or hands not in ((0,1) if with_closure and plan.get('gazebo_close_probe') else (0,))))
            or (with_full_chain and not 2<=arms<=8)):
        raise ValueError('expected paired refusal evidence and only two open arm motions')
    return dict(policy='estimator_refusal_dual_view_handover_v1',refusal_bound_observations=reviewed,
        summary=lease['summary'],target_displacement_m=lease['target_displacement_m'],
        lease_sha256=lease['record_sha256'],strict_shutdown=True,used_for_control=False,
        closure_authorized=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('run','source','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run,args.source)
    atomic(args.output,result)
    print(result['summary'])
