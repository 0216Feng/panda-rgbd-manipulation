"""Inject offline faults into retained endpoint inputs, never into ROS or Gazebo."""
import argparse
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from audit_live_silhouette import audit, compare
from audit_overhead_reference import digest, read
from fuse_side_depth import evaluate
from panda_manipulation.resumable_experiment import atomic


FAULTS = {
    'missing_oblique': 'insufficient_synchronized_observations',
    'missing_near_top': 'insufficient_synchronized_observations',
    'old_depth_with_fresh_rgb': 'insufficient_synchronized_observations',
    'oblique_only_y_shift': 'reference_disagreement',
    'both_depth_views_y_shift': 'reference_disagreement',
}
SHIFT_Y_M = .006


def change_cloud(run, temporary, rows, shift):
    rows = deepcopy(rows)
    for row in rows:
        for name, hash_key in (('selected_points','selected_sha256'),('top_points','top_sha256')):
            if name not in row:
                continue
            filename = row[name]
            if digest(run/filename) != row[hash_key]:
                raise ValueError('source cloud digest differs')
            points = np.load(run/filename,allow_pickle=False)
            np.save(temporary/filename,points+shift,allow_pickle=False)
            row[hash_key] = digest(temporary/filename)
    return rows


def inject(run, temporary, left, right, reference, name, rgb_ns):
    if name not in FAULTS:
        raise ValueError('unknown replay fault')
    if name == 'missing_oblique':
        left = []
    elif name == 'missing_near_top':
        right = []
    elif name == 'old_depth_with_fresh_rgb':
        left,right = deepcopy((left,right))
        shift = max(row['stamp_ns'] for row in left+right)-min(rgb_ns)+1_000_000_000
        for row in left+right:
            row['stamp_ns'] -= shift
    else:
        shift = np.array([0.,SHIFT_Y_M,0.])
        left = change_cloud(run,temporary,left,shift)
        right = change_cloud(run,temporary,right,shift if name=='both_depth_views_y_shift' else np.zeros(3))
        run = temporary
    return evaluate(run,left,right,reference)['pairs']


def replay(run,source):
    original = audit(run,source)
    if not original['comparison_passed'] or original['closure_authorized']:
        raise ValueError('fault replay requires passing observation-only control')
    phases = original['depth']['stages']
    pre = phases['pre_approach']['report']['pairs']
    left,right = [read(run/f'endpoint_{camera}_side_metric.json')['rows']
                  for camera in ('oblique','near_top')]
    pre_rgb,end_rgb = original['pre_approach_rgb'],original['endpoint_rgb']
    reference = phases['endpoint']['report']['reference_m']
    failures = {}
    for name,expected in FAULTS.items():
        with TemporaryDirectory() as directory:
            pairs = inject(run,Path(directory),left,right,reference,name,[r['stamp_ns'] for r in end_rgb])
            result = compare(pre_rgb,pre,end_rgb,pairs)
        if result['comparison_passed'] or result['closure_authorized'] or expected not in result['refusal_reasons']:
            raise ValueError(f'wrong refusal for {name}: {result["refusal_reasons"]}')
        failures[name] = dict(expected_reason=expected, valid_depth_pairs=sum(p['valid'] for p in pairs),
                              matched_endpoint_pairs=len(result['endpoint_pairs']), **result)
    return dict(policy='silhouette_endpoint_offline_fault_replay_v1',
                original_result_sha256=digest(run/'result.json'),
                original_witness_sha256=original['rgb_witness_sha256'],
                source_world_sha256=digest(source), signed_y_shift_m=SHIFT_Y_M,
                faults=failures, physical_displacement_tested=False,
                used_for_control=False, closure_authorized=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = replay(args.run,args.source)
    atomic(args.output,report)
    for name,row in report['faults'].items():
        print(name,row['refusal_reasons'],row['matched_endpoint_pairs'])
