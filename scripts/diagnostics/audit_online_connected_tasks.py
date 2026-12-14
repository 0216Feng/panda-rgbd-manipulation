"""Replay the measured central online route attempts without changing any stored verdict."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from panda_manipulation.admission_model import verify_terminal
from panda_manipulation.controlled_target_snapshot import load_snapshot,validate_live_guard
from panda_manipulation.outside_route import verify_nominal,readback_errors
from panda_manipulation.outside_grasp import upright_readback_errors
from panda_manipulation.physical_pose_trace import trace_errors
from panda_manipulation.fixed_regression import physical_arithmetic_errors,physical_errors
from panda_manipulation.grasp_selection_bias import python_readback_errors as ranking,OUTSIDE_SCORE

def read(p):return json.loads(p.read_text())
def require(ok,msg):
    if not ok:raise ValueError(msg)

def audit(root):
    folder=root/'python';cfg=read(folder/'experiment_config.json');path=folder/'result.json';r=read(path);t=r['pipeline_result']
    snap=load_snapshot(root/'source/snapshot.json');src=read(root/'source/result.json')
    require(src['final_state']=='SUCCESS' and not src['manipulation_action_commanded'] and src['strict_shutdown_verified']
            and snap==src['source_snapshot']==t['controlled_target_snapshot'] and cfg['source_commit']==snap['body']['source_commit']
            and cfg['online_outside_connection'] and cfg['model_palm_clearance'] and t['online_outside_connection']
            and r['strict_shutdown_verified'],'source or task identity differs')
    validate_live_guard(t['controlled_live_guard'],snap)
    require(verify_terminal(t,folder/'world.sdf','stock')==r['fk_replay'],'initial measured/model FK differs')
    events=t['private_prediction_events'];refs=[e for e in events if 'outside_reference' in e]
    feasible=[v for v in t['grasp_candidate_prevalidation_results'] if v['feasible']]
    replay=[]
    for c in feasible:
        try:verify_nominal(c['loaded_path_checks'],events);outcome='connected'
        except ValueError as err:outcome=str(err)
        replay.append(dict(candidate=c['candidate_id'],outcome=outcome))
    if t['grasp_selection_audit']:
        require(not ranking(t,OUTSIDE_SCORE),'selected outside branch does not replay')
    errs=readback_errors(t,folder/'outside_timing')
    if r['final_state']=='SUCCESS':require(not errs,'success with missing outside command evidence')
    arm=t['arm_timing_events'];loaded=[a for a in arm if a['step'].startswith(('cartesian_pre_place_transfer_stage_','cartesian_place_descent_stage_'))]
    trace_file=folder/'validator_physical_pose_trace.json';trace=read(trace_file)
    require(not trace_errors(trace),'physical trace incomplete')
    p=r['physical_row'];steps={v['step']:v for v in t['steps']}
    if r['final_state']=='SUCCESS':
        require(not r['errors'] and not upright_readback_errors(t) and not physical_errors(p,p['elapsed_s']) and
                not physical_arithmetic_errors(p,False,cfg['explicit_object_placement_goal']['settled_center_world']),'physical success not reproduced')
    return dict(source_commit=cfg['source_commit'],snapshot_id=snap['snapshot_id'],world_sha256=snap['body']['world_sha256'],
        raw_sha256=sha256(path.read_bytes()).hexdigest(),trace_sha256=sha256(trace_file.read_bytes()).hexdigest(),
        verdict=r['final_state'],pipeline=t['final_state'],reason=t['failure_reason'],nominal=replay,
        checked_private_segments=dict(Counter(e['phase'] for e in refs if e['source_phase']=='APPROACH_WORLD' and not e['errors'])),
        transfer_checks=[dict(step=a['step'],sent=a['controller_commanded'],errors=a['errors'],
            duration_s=a.get('outside_final_duration_s'),dilation=a.get('outside_dilation',{}).get('scale'),
            curve_bound_rad=a.get('outside_shape_time_law',{}).get('joint_curve_bound_rad'),
            canonical_sha256=a.get('outside_canonical_sha256'),command_sha256=a.get('execution_trajectory_sha256')) for a in loaded],
        trace_peak_lift_m=max(s['position'][2] for s in trace['samples'])-trace['samples'][0]['position'][2],
        successful_probe=steps.get('physical_grasp_check'),physical_final_state=p['final_state'],
        place_error_m=p['place_error_m'],final_tilt_deg=p['final_tilt_deg'],home=p['home_feedback']['final_state'],
        arm_and_hand_commands=[len(t['arm_action_deadline_events']),len(t['gripper_command_history'])],
        computation_s=t['computation_budget']['consumed_s'],wall_s=p['elapsed_s'],strict_shutdown=True,
        replay_errors=errs,qualification=False)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('out',type=Path);p.add_argument('runs',nargs='+',type=Path)
    args=p.parse_args();result={r.name:audit(r) for r in args.runs}
    with args.out.open('x') as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print([(k,row['verdict'],row['reason']) for k,row in result.items()])
