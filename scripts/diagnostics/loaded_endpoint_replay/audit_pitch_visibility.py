"""Distinguish absent selected depth support from a failed plane fit."""
import argparse
from pathlib import Path

import numpy as np

from audit_overhead_reference import digest, read
from fuse_side_depth import evaluate
from panda_manipulation.planning_world import collision_world_scene
from panda_manipulation.resumable_experiment import atomic


def audit(run):
    plan,result = (read(run/f'{name}.json') for name in ('plan','result'))
    phase = 'pre_approach'
    side,top = (read(run/f'{phase}_{name}_side_metric.json') for name in ('oblique','near_top'))
    pairing = read(run/f'{phase}_pairing.json')
    mount = read(run/'near_top_binding.json')
    side_mount = read(run/'side_world_binding.json')
    mount_xacro = Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro')
    first,final = (run/name for name in ('side_metric_world.sdf','dual_camera_world.sdf'))
    if (mount['profile']!=plan.get('near_top_mount','near_top')
            or mount['source_sha256']!=side_mount['derived_sha256'] or mount['source_sha256']!=digest(first)
            or mount['derived_sha256']!=digest(final)
            or collision_world_scene(first,mount_xacro)!=collision_world_scene(final,mount_xacro)
            or mount['derived_sha256']!=plan['world_sha256'] or not mount['collision_geometry_unchanged']):
        raise ValueError('near-top mounting evidence differs')
    if (not result['strict_shutdown'] or not result['execution']['reached'] or result['qualification']
            or side['floor_ns']!=pairing['floor_ns'] or top['floor_ns']!=pairing['floor_ns']
            or side['reference_m']!=top['reference_m']
            or not len(side['rows'])==len(top['rows'])==pairing['selected_pairs']):
        raise ValueError('expected matched pregrasp evidence after a verified transit')
    fused = evaluate(run,side['rows'],top['rows'],side['reference_m'])
    if fused!=read(run/f'{phase}_fused_depth.json'):
        raise ValueError('depth fit does not replay')
    top_counts = []
    for row in top['rows']:
        path = run/row['top_points']
        if digest(path)!=row['top_sha256']:
            raise ValueError('top support changed')
        top_counts.append(len(np.load(path,allow_pickle=False)))
    log = (run/'launch.log').read_text()
    tilt = 20
    if 'pitch_candidate_sha256' in plan:
        path = run/'pitch_candidate.json'
        pitch = read(path)
        if (digest(path)!=plan['pitch_candidate_sha256']
                or pitch['pregrasp_joints_rad']!=plan['goals'][0]['joints']):
            raise ValueError('pitch endpoint does not bind the measured transit')
        tilt = pitch['tilt_deg']
    return dict(tilt_deg=tilt, near_top_profile=mount['profile'],
                near_top_sensor_world_pose=mount['world_sensor_pose_xyzrpy'],
                paired_depth=len(fused['pairs']),valid_fused_depth=sum(p['valid'] for p in fused['pairs']),
                top_counts=top_counts,near_top_red_counts=[row['points'] for row in top['rows']],
                fusion_reasons=[p.get('reason') for p in fused['pairs']],
                approach_commanded=result['approach_executed'],
                hand_goals=log.count('[panda_hand_controller]: Received new action goal'),
                errors=result['errors'],result_sha256=digest(run/'result.json'),
                qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for k in ('run','output'):
        parser.add_argument('--'+k,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    print(report)
