"""Independently regrade synchronized complementary depth evidence."""
import argparse
import json
from math import dist
from pathlib import Path

from audit_vertical import digest, read
from fuse_side_depth import evaluate, MAX_SKEW_NS
from panda_manipulation.planning_world import collision_world_scene


def audit(run, source):
    base = read(run/'side_world_binding.json')
    top = read(run/'near_top_binding.json')
    assert base['source_sha256'] == digest(source)
    assert base['derived_sha256'] == digest(run/'side_metric_world.sdf') == top['source_sha256']
    assert top['derived_sha256'] == digest(run/'dual_camera_world.sdf')
    mount = Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro')
    geometry = collision_world_scene(source,mount)
    assert geometry == collision_world_scene(run/'dual_camera_world.sdf',mount)
    result = read(run/'result.json')
    assert result['strict_shutdown'] and result['execution']['approach']['reached']
    assert not result['physical_grasp'] and not result['qualification']
    log = (run/'launch.log').read_text()
    arms = log.count('[panda_arm_controller]: Received new action goal')
    hands = log.count('[panda_hand_controller]: Received new action goal')
    plan = read(run/'plan.json')
    if plan.get('estimator_bound_full_diagnostic'):
        from audit_gazebo_closure import audit as audit_contact, allowed_hand_goals
        assert plan.get('estimator_refusal_handover') and 2<=arms<=8
        assert hands==0 or hands in allowed_hand_goals(run,plan)
        audit_contact(run)
    else:
        assert arms==2
        assert hands == 0 or (hands == 1 and plan.get('estimator_refusal_handover') is True
            and plan.get('gazebo_close_probe') is True and not plan.get('gazebo_lift_probe')
            and (run/'gazebo_close_dispatch.json').is_file())
    stages = {}
    for stage, truth_name in (('pre_approach','gazebo_before'),('endpoint','gazebo_after')):
        paths = [run/f'{stage}_{name}_side_metric.json' for name in ('oblique','near_top')]
        a,b = [read(path) for path in paths]
        assert a['floor_ns'] == b['floor_ns'] and a['reference_m'] == b['reference_m']
        for witness, camera in ((a,base),(b,top)):
            stamps = [r['stamp_ns'] for r in witness['rows']]
            assert stamps == sorted(set(stamps)) and all(x > witness['floor_ns'] for x in stamps)
            assert all(r['frame']==camera['frame'] for r in witness['rows'])
            assert not witness['used_for_control']
        expected = evaluate(run,a['rows'],b['rows'],a['reference_m'])
        assert expected == read(run/f'{stage}_fused_depth.json')
        assert not expected['closure_authorized'] and not expected['used_for_control']
        truth = result['execution']['approach'][truth_name]['pose']['position']
        offline = [truth[k]-geometry['base_translation_world'][i] for i,k in enumerate('xyz')]
        errors = [dist(pair['center_m'],offline) for pair in expected['pairs'] if pair['valid']]
        assert all(abs(x-y) <= MAX_SKEW_NS for x,y in (p['stamps_ns'] for p in expected['pairs']))
        pairing = run/f'{stage}_pairing.json'
        receipt = read(pairing) if pairing.exists() else None
        if receipt:
            assert receipt['floor_ns'] == a['floor_ns']
            assert receipt['max_skew_ns'] == MAX_SKEW_NS
            assert receipt['selected_pairs'] == len(a['rows']) == len(b['rows']) == len(expected['pairs'])
            assert all(n >= receipt['selected_pairs'] for n in receipt['observed_frames'])
        stages[stage] = dict(report=expected, source_frames=[len(a['rows']),len(b['rows'])], pairing=receipt,
            truth_base_offline_m=offline, valid_errors_m=errors, within_2mm_offline=sum(x<=.002 for x in errors),
            observation_hashes={p.name:digest(p) for p in paths})
    return dict(stages=stages, bindings=[base,top], run_result_sha256=digest(run/'result.json'),
                closure_authorized=False, used_for_control=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','source','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.source)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print({k:dict(frames=v['source_frames'],pairs=len(v['report']['pairs']), valid=len(v['valid_errors_m']),
                  within_2mm=v['within_2mm_offline'], agrees_reference=v['report']['benchmark_reference_compatible'])
           for k,v in report['stages'].items()})
