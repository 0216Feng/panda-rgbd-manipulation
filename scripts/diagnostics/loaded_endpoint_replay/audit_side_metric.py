"""Regrade immutable side cloud samples, keeping failed initial estimates."""
import argparse
import json
from math import dist
from pathlib import Path

import numpy as np
from audit_vertical import digest, read
from side_rgbd_metric import fit


def audit(run, world, survey):
    binding = read(run/'side_world_binding.json')
    assert binding['source_sha256'] == digest(world)
    assert binding['derived_sha256'] == digest(run/'side_metric_world.sdf')
    assert binding['collision_geometry_unchanged'] and not binding['used_for_control']
    from panda_manipulation.planning_world import collision_world_scene
    mount = Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro')
    original = collision_world_scene(world,mount)
    assert original == collision_world_scene(run/'side_metric_world.sdf',mount)
    assert original == read(survey)['pipeline_result']['start_scene_admission']['expected_geometry']
    result = read(run/'result.json')
    assert result['strict_shutdown'] and result['execution']['approach']['reached']
    assert not result['physical_grasp'] and not result['qualification']
    assert '[panda_hand_controller]: Received new action goal' not in (run/'launch.log').read_text()
    physical = result['execution']['approach']
    data = {}
    for stage, key in (('pre_approach','gazebo_before'), ('endpoint','gazebo_after')):
        path = run/f'{stage}_side_metric.json'
        witness = read(path)
        truth = [physical[key]['pose']['position'][k]-original['base_translation_world'][i] for i,k in enumerate('xyz')]
        assert not witness['used_for_control'] and not witness['pose_admitted']
        assert 0 <= len(witness['rows']) <= 8
        rows, last = [], witness['floor_ns']
        for row in witness['rows']:
            assert row['stamp_ns'] > last and row['frame'] == 'side_metric_camera_frame'
            last = row['stamp_ns']
            points = run/row['selected_points']
            assert digest(points) == row['selected_sha256']
            selected = np.load(points,allow_pickle=False)
            assert selected.shape == (row['points'],3)
            top = None
            if 'top_points' in row:
                raw_top = run/row['top_points']
                assert digest(raw_top) == row['top_sha256']
                top = np.load(raw_top,allow_pickle=False)
            refined = fit(selected,witness['reference_m'],top)
            previous = row['fit']
            rows.append(dict(stamp_ns=last,input_sha256=row['input_sha256'],
                selected_sha256=row['selected_sha256'], top_sha256=row.get('top_sha256'),
                points=row['points'], top_points=len(top) if top is not None else None, initial_fit=previous,
                normal_checked_fit=refined, initial_error_m=dist(previous['center_m'],truth) if previous['valid'] else None,
                normal_checked_error_m=dist(refined['center_m'],truth) if refined['valid'] else None))
        data[stage] = dict(raw_observation_sha256=digest(path), comparison_truth_base_m=truth, rows=rows,
            complete=len(rows)==8,
            initial_within_2mm=sum(r['initial_error_m'] is not None and r['initial_error_m'] <= .002 for r in rows),
            checked_within_2mm=sum(r['normal_checked_error_m'] is not None and r['normal_checked_error_m'] <= .002 for r in rows))
    return dict(sensor_world=binding, stages=data, result_sha256=digest(run/'result.json'),
                used_for_control=False, closure_authorized=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','world','survey','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.world,args.survey)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print({k: (v['initial_within_2mm'],v['checked_within_2mm'],
               len(v['rows']),v['rows'][0]['normal_checked_fit'] if v['rows'] else None)
           for k,v in report['stages'].items()})
