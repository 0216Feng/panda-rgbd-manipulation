"""Reconcile the November release-grid development runs and orientation-only counterfactuals."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from audit_native_outside_run import audit as native
from audit_online_connected_tasks import audit as python
from panda_manipulation.fixed_regression import physical_arithmetic_errors,physical_errors
from panda_manipulation.start_scene_admission import paired_admission_errors


def read(p):return json.loads(p.read_text())
def require(condition,msg):
    if not condition:raise ValueError(msg)


def audit(runs):
    states={};pairs={}
    for folder,backends in [('negative_native_midpoints_adf23b6f',['native']),
            ('center_python_start_probe_2a293abd',['python']),('negative_native_loaded_floor_2a293abd',['native','python']),
            ('negative_python_seeds_04198292',['native','python'])]:
        d=runs/folder;records={}
        for b in backends:
            rc=read(d/b/'result.json');cfg=read(d/b/'experiment_config.json')
            t=rc['native_result' if b=='native' else 'pipeline_result'];records[b]=t
            replay=(native if b=='native' else python)(d)
            success=rc['final_state']=='SUCCESS'
            physics=rc['physical_validation' if b=='native' else 'physical_row']
            wall=rc['elapsed_s'] if b=='native' else physics['elapsed_s']
            entry=dict(source_commit=cfg['source_commit'],snapshot_id=replay['snapshot_id'],world_sha256=replay['world_sha256'],
                result_sha256=sha256((d/b/'result.json').read_bytes()).hexdigest(),outcome=rc['final_state'],
                reason=t.get('failure_reason',t.get('reason')),wall_s=wall,compute_s=t['computation_budget']['consumed_s'],
                clean_exit=replay.get('strict_shutdown'),lift_m=physics['lift_delta_m'],place_error_m=physics['place_error_m'],
                upright_tilt_deg=physics['final_tilt_deg'])
            if b=='native':
                entry.update(commands=replay['controller_commands'],nominal_release=t['native_outside_nominal_release_id'],
                    calibrated_release=t['native_outside_release_id'] if 'lower object' in replay['controller_commands'] else None,
                    loaded_commands=[{k:a[k] for k in ('stage','minimum_world_clearance_m','controller_commanded','robot_body','world_object')}
                        for a in t['command_clearance_events'] if a['stage'] in ('move to place','lower object')])
            else:
                entry.update(commands=replay['arm_and_hand_commands'],release=t['outside_live_events'][0]['release_branch'] if t['outside_live_events'] else None,
                    suffixes=[dict(candidate=c['candidate_id'],passed=c.get('loaded_path_valid'),
                        reasons=[p['suffix_attempt']['reason'] for p in c.get('place_endpoint_checks',[]) if 'suffix_attempt' in p])
                        for c in t['grasp_candidate_prevalidation_results']])
            if success:
                goal=cfg['explicit_object_placement_goal']['settled_center_world']
                require(not physical_errors(physics,wall) and not physical_arithmetic_errors(physics,b=='native',goal),'physical arithmetic differs')
                h=rc['independent_home_feedback'] if b=='native' else physics['home_feedback'];samples=h['samples']
                require(h['final_state']=='SUCCESS' and len(samples)>=3 and all(s['valid'] and len(s['positions'])==9 for s in samples),'nine-joint Home missing')
                arm=max(abs(s['positions'][i]-h['expected_home'][i]) for s in samples for i in range(7))
                fingers=max(abs(s['positions'][i]-.035) for s in samples for i in (7,8))
                require(arm<=h['home_tolerance_rad'] and fingers<=.001,'final Home feedback differs')
                entry.update(home_samples=len(samples),arm_error_rad=arm,finger_error_m=fingers)
            states[folder+'/'+b]=entry
        if len(records)==2:
            err=paired_admission_errors(records['native']['start_scene_admission'],records['python']['start_scene_admission'])
            require(not err,'paired starts differ: '+str(err))
            pairs[folder]=dict(matched_admission=True,both_passed=all(states[folder+'/'+b]['outcome']=='SUCCESS' for b in backends))
    maps={}
    for k,name,role,rot in [('AA','calibrated_native_grid_2a293abd','negative_native_loaded_floor_2a293abd',None),
            ('BB','calibrated_native_grid_04198292','negative_python_seeds_04198292',None),
            ('AB','calibrated_wrist_pose_Apos_Brot','negative_native_loaded_floor_2a293abd','negative_python_seeds_04198292'),
            ('BA','calibrated_wrist_pose_Bpos_Arot','negative_python_seeds_04198292','negative_native_loaded_floor_2a293abd')]:
        path=runs/name/'result.json';m=read(path);rows=m['rows']
        require(m['raw_sha256']==states[role+'/native']['result_sha256'] and
                m.get('orientation_donor_sha256')==(states[rot+'/native']['result_sha256'] if rot else None)
                and m['wrist_samples']==129 and m['bounded_ik_slots']==len(rows) and
                m['admitted']==sum((r['gap_m'] or 0)>=.005 for r in rows) and
                m['best']==max((r for r in rows if r['gap_m'] is not None),key=lambda r:r['gap_m']),'grid replay differs')
        maps[k]={j:m[j] for j in ('world_sha256','checker_sha256','bounded_ik_slots','admitted','best','measured_rows_reproduced')}
        maps[k]['result_sha256']=sha256(path.read_bytes()).hexdigest()
    motion=read(runs/'native_midpoint_motion_07369a95/result.json')
    return dict(physical_tasks=states,matched_development_pairs=pairs,nominal_motion=motion['midpoint_motion'],
                fixed_goal_orientation_comparison=maps,qualification=False,stable_acceptance_completed=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('runs',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();data=audit(a.runs)
    with a.output.open('x') as f:json.dump(data,f,indent=2,allow_nan=False);f.write('\n')
    print([(k,v['outcome']) for k,v in data['physical_tasks'].items()])
