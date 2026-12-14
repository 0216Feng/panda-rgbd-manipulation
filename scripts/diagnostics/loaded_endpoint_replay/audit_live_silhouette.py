"""Check contemporaneous RGB and dual depth without authorizing a handover."""
import argparse
from math import dist, isfinite
from pathlib import Path
from statistics import median

import cv2
import numpy as np

from audit_fused_side_depth import audit as audit_depth
from audit_overhead_reference import digest, read
from audit_silhouette_visibility import LIMITS, visibility
from fuse_side_depth import MAX_RGB_SKEW_NS, MAX_SKEW_NS
from panda_manipulation.resumable_experiment import atomic


MIN_PAIRS = 3
GATE_M = .002
SIZE_M = [.05,.05,.08]
TOP_PLANE_M = .08


def sync(rgb, depth):
    """Match distinct acquisitions by order and measured simulator time."""
    right = iter(depth)
    pair = next(right,None)
    for row in rgb:
        while pair and max(pair['stamps_ns']) < row['stamp_ns']-MAX_RGB_SKEW_NS:
            pair = next(right,None)
        if pair and all(abs(row['stamp_ns']-t)<=MAX_RGB_SKEW_NS for t in pair['stamps_ns']):
            yield row,pair
            pair = next(right,None)


def check_phase(rgb, depth):
    def increasing(stamps):
        return all(type(t) is int and t>0 for t in stamps) and stamps==sorted(set(stamps))
    if not increasing([row['stamp_ns'] for row in rgb]):
        raise ValueError('RGB acquisition reuse or invalid order')
    if (any(len(pair['stamps_ns'])!=2 for pair in depth)
            or any(not increasing([pair['stamps_ns'][i] for pair in depth]) for i in range(2))
            or any(abs(a-b)>MAX_SKEW_NS for a,b in (pair['stamps_ns'] for pair in depth))):
        raise ValueError('invalid dual-depth acquisition pairing')
    for rows,flag in ((rgb,'accepted'),(depth,'valid')):
        for row in rows:
            if type(row[flag]) is not bool:
                raise ValueError('invalid observation validity flag')
            if row[flag] and (len(row['center_m'])!=3 or not all(isfinite(x) for x in row['center_m'])):
                raise ValueError('invalid observation center')


def compare(pre_rgb, pre_depth, end_rgb, end_depth):
    check_phase(pre_rgb,pre_depth)
    check_phase(end_rgb,end_depth)
    pre = list(sync(pre_rgb,pre_depth))
    end = list(sync(end_rgb,end_depth))
    full = [rgb['center_m'] for rgb,_ in pre if rgb['accepted']]
    ref = [median(p[i] for p in full) for i in range(3)] if len(full)>=MIN_PAIRS else None
    def rows(samples):
        return [dict(rgb_stamp_ns=rgb['stamp_ns'], depth_stamps_ns=pair['stamps_ns'],
                     rgb_accepted=rgb['accepted'], depth_valid=pair['valid'],
                     distance_to_pre_rgb_m=dist(ref,pair['center_m']) if ref and pair['valid'] else None)
                for rgb,pair in samples]
    first,last = rows(pre),rows(end)
    stable = ref is not None and all(dist(ref,p)<=GATE_M for p in full)
    def compatible(selected,accept_rgb):
        return len(selected)>=MIN_PAIRS and all(
            r['rgb_accepted'] is accept_rgb and r['distance_to_pre_rgb_m'] is not None
            and r['distance_to_pre_rgb_m']<=GATE_M for r in selected)
    reasons = []
    if len(first)<MIN_PAIRS or len(last)<MIN_PAIRS:
        reasons.append('insufficient_synchronized_observations')
    if not stable:
        reasons.append('no_stable_pre_approach_reference')
    if any(not row['rgb_accepted'] for row in first):
        reasons.append('pre_approach_silhouette_refused')
    if any(row['rgb_accepted'] for row in last):
        reasons.append('endpoint_silhouette_not_refused')
    if any(not row['depth_valid'] for row in first+last):
        reasons.append('incomplete_depth_fit')
    if any(row['distance_to_pre_rgb_m'] is not None and row['distance_to_pre_rgb_m']>GATE_M
           for row in first+last):
        reasons.append('reference_disagreement')
    return dict(pre_approach_rgb_reference_m=ref, pre_approach_rgb_stable=stable,
                pre_approach_pairs=first, endpoint_pairs=last,
                comparison_passed=stable and compatible(first,True) and compatible(last,False),
                refusal_reasons=reasons,
                used_for_control=False, closure_authorized=False)


def witness(run,stage,depth,previous_calibration):
    meta = run/f'{stage}_silhouette_witness.json'
    report = read(meta)
    floor = report['floor_ns']
    if report['used_for_control'] or floor != depth['pairing']['floor_ns']:
        raise ValueError('RGB and depth do not share a stationary window')
    rows, last = [],floor
    for index,row in enumerate(report['rows']):
        name = f'{stage}_overhead_{index:02}.png'
        ns, info_ns = row['stamp_ns'],row['camera_info_stamp_ns']
        if (row['file']!=name or digest(run/name)!=row['sha256'] or last>=ns or info_ns<=floor
                or abs(ns-info_ns)>100_000_000 or row['frame']!='overhead_camera_optical_frame'
                or any(abs(x)>1e-10 for x in row['d'])):
            raise ValueError('unbound image or camera info')
        last = ns
        calibration = [row[k] for k in ('k','translation_m','rotation','d','width','height')]
        if previous_calibration is not None and calibration!=previous_calibration:
            raise ValueError('overhead calibration changed')
        previous_calibration = calibration
        k,t,r = np.asarray(row['k']).reshape(3,3),np.asarray(row['translation_m']),np.asarray(row['rotation'])
        if (not all(isfinite(x) for x in k.flat) or min(k[0,0],k[1,1])<=0
                or not np.isfinite(t).all() or not np.allclose(r.T@r,np.eye(3),atol=1e-8)):
            raise ValueError('invalid overhead calibration')
        image = cv2.imread(str(run/name))
        if image is None or image.shape[:2]!=(row['height'],row['width']):
            raise ValueError('invalid image dimensions')
        rows.append(dict(visibility(image,SIZE_M,k,t,r,TOP_PLANE_M),stamp_ns=ns,
                         camera_info_stamp_ns=info_ns, image_sha256=row['sha256']))
    return rows,previous_calibration,digest(meta)


def audit(run,source,*,expect_shift=False):
    depth = audit_depth(run,source)
    original = read(run/'result.json')
    original_window = read(run/'rgbd_post_approach.json')
    expected_error = ('ValueError: independent Gazebo target moved after open approach' if expect_shift
                      else 'ValueError: target observation changed after the open approach')
    if (expected_error not in original['errors'] or original_window['used_for_control']
            or (not expect_shift and original_window['compatible'])):
        raise ValueError('expected the existing open-approach RGB-D refusal')
    pre,end = (depth['stages'][stage] for stage in ('pre_approach','endpoint'))
    pre_rgb,calibration,pre_hash = witness(run,'pre_approach',pre,None)
    end_rgb,_,end_hash = witness(run,'endpoint',end,calibration)
    end_floor = end['pairing']['floor_ns']
    if (pre['pairing']['floor_ns']>=end_floor
            or any(row['stamp_ns']>=end_floor for row in pre_rgb)
            or any(max(row['stamps_ns'])>=end_floor for row in pre['report']['pairs'])):
        raise ValueError('overlapping pre-approach and endpoint witnesses')
    result = compare(pre_rgb,pre['report']['pairs'],end_rgb,end['report']['pairs'])
    return dict(policy='live_silhouette_dual_depth_comparison_v1',score_gate_m=GATE_M,
                min_pairs=MIN_PAIRS,max_rgb_depth_skew_ns=MAX_RGB_SKEW_NS,visibility_limits=LIMITS,
                depth=depth,pre_approach_rgb=pre_rgb,endpoint_rgb=end_rgb,
                rgb_witness_sha256=[pre_hash,end_hash],qualification=False,
                original_observation_refused=True, **result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.source)
    atomic(args.output,report)
    for key in ('pre_approach_pairs','endpoint_pairs','comparison_passed'):
        print(key,report[key])
