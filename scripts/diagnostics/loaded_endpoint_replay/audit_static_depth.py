"""Recompute static camera window coverage from retained all-color points."""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from audit_vertical import digest, read
from panda_manipulation.planning_world import collision_world_scene
from side_rgbd_metric import fit


def audit(run, source):
    plan, result = (read(run / name) for name in ('plan.json','result.json'))
    assert result['strict_shutdown'] and not result['errors'] and not result['commands']
    assert not result['endpoint_visibility_verified'] and not result['qualification']
    assert plan['source'] == digest(source) and plan['world'] == digest(run/'dual_camera_world.sdf')
    mount = Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro')
    assert collision_world_scene(source,mount) == collision_world_scene(run/'dual_camera_world.sdf',mount)
    assert 'Received new action goal' not in (run/'launch.log').read_text()
    ref = np.array(read(run/'reference.json')['position_m'])
    profiles = {}
    for name, b in plan['profile_bindings'].items():
        value = read(run/f'{name}_side_metric.json')
        assert value['reference_m'] == list(ref) and not value['used_for_control']
        rows, last = [], value['floor_ns']
        assert 0 <= len(value['rows']) <= 8
        for row in value['rows']:
            assert row['stamp_ns'] > last and row['frame'] == b['frame']
            last = row['stamp_ns']
            original = {}
            for file, hashkey in (('selected_points','selected_sha256'),('top_points','top_sha256'),
                                  ('local_all_colors','local_all_sha256')):
                path = run/row[file]
                assert digest(path) == row[hashkey]
                original[file] = np.load(path,allow_pickle=False)
            local = original['local_all_colors']
            assert len(local) == row['local_count']
            central = local[(abs(local[:,:2]-ref[:2]) <= .020).all(axis=1)]
            assert len(central) == row['central_count']
            quantiles = np.quantile(central[:,2],[0.,.1,.5,.9,1.]).tolist() if len(central) else []
            assert quantiles == row['central_z_quantiles_m']
            top = central[abs(central[:,2]-ref[2]-.04) <= .008]
            assert fit(original['selected_points'],ref,original['top_points']) == row['fit']
            rows.append(dict(stamp_ns=last, local_count=len(local), central_count=len(central),
                central_z_quantiles_m=quantiles, all_color_top_window_points=len(top),
                nonred_top_window_points=len(original['top_points']), result=row['fit'],
                source_sha256=row['input_sha256'], local_sha256=row['local_all_sha256']))
        profiles[name] = dict(rows=rows, complete=len(rows)==8, counts=dict(Counter(
            'valid' if r['result']['valid'] else r['result']['reason'] for r in rows)))
    return dict(plan=plan, profiles=profiles, reference_m=list(ref), result_sha256=digest(run/'result.json'),
        launch_sha256=digest(run/'launch.log'), endpoint_visibility_verified=False, commands=False,qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','source','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.source)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print({k:(v['counts'],v['complete'],v['rows'][0]['all_color_top_window_points'] if v['rows'] else None)
           for k,v in report['profiles'].items()})
