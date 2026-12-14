"""Check that the executed open approach used newly observed corrected geometry."""
import argparse
from math import dist
from pathlib import Path

from audit_live_transit import inspect
from audit_online_reference import audit as audit_online
from audit_overhead_reference import digest, read
from audit_reference_geometry import target, xyz
from audit_live_silhouette import sync
from panda_manipulation.resumable_experiment import atomic


def audit(run,source,survey,edge):
    motion = inspect(run,survey,edge)
    online = audit_online(run,source)
    result = motion['result']
    if (not motion['plan'].get('live_corrected_approach') or not result['strict_shutdown']
            or not result['execution']['approach']['reached'] or not online['summary']['acquired']):
        raise ValueError('expected independently verified open approach and fresh endpoint candidate')
    record = read(run/'live_corrected_scene.json')
    lease = read(run/'live_reference_lease.json')
    correction = [b-a for a,b in zip(record['position_before_m'],record['corrected_center_m'],strict=True)]
    rgb = read(run/'pre_approach_silhouette_witness.json')['rows']
    depth = read(run/'pre_approach_fused_depth.json')['pairs']
    latest = max((min(image['stamp_ns'],*pair['stamps_ns']) for image,pair in sync(rgb,depth)),default=0)
    if (record['corrected_center_m']!=lease['reference_m'] or record['translation_m']!=correction
            or latest!=record['latest_acquisition_ns'] or latest<=0
            or not 0<=record['admitted_ros_ns']-record['latest_acquisition_ns']<500_000_000
            or record['closure_authorized']):
        raise ValueError('corrected scene is not bound to a fresh observation')
    old = target(read(run/'goal-1.json')['planning_options']['planning_scene_diff']['world']['collision_objects'])
    installed = target(record['scene']['world']['collision_objects'])
    used = target(read(run/'approach_retime.json')['source_scope']['world']['collision_objects'])
    center = xyz(installed['pose'])
    if installed['header']['frame_id']=='world':
        center[2] -= .72
    elif installed['header']['frame_id']!='panda_link0':
        raise ValueError('unknown corrected scene target frame')
    end = read(run/'approach_plan_request.json')['waypoints'][-1]
    if (xyz(old['pose'])!=record['position_before_m'] or dist(center,record['corrected_center_m'])>1e-9
            or used!=installed or end!=record['corrected_hand_endpoint']):
        raise ValueError('executed retiming or endpoint differs from corrected scene')
    return dict(policy='live_corrected_open_approach_v1',target_correction_m=dist(
        record['position_before_m'],record['corrected_center_m']),
        reference_age_at_update_ns=record['admitted_ros_ns']-record['latest_acquisition_ns'],
        approach_clearance_m=result['execution']['approach']['clearance_m'],
        endpoint_measured_joint_error_rad=result['execution']['approach']['maximum_target_error_rad'],
        online_summary=online['summary'],original_refusal=result['errors'],
        record_sha256=digest(run/'live_corrected_scene.json'),
        result_sha256=digest(run/'result.json'),closure_authorized=False,physical_grasp=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','survey','edge','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.source,args.survey,args.edge)
    atomic(args.output,report)
    print(report)
