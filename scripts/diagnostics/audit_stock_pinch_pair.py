"""Independently compare matched negative-Y physical outcomes; never awards qualification."""
import argparse
from hashlib import sha256
from math import isfinite
from pathlib import Path
import json
from panda_manipulation.controlled_target_snapshot import load_snapshot,python_readback_errors as snapshot_errors
from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE,python_readback_errors
from panda_manipulation.start_scene_admission import paired_admission_errors
from panda_manipulation.outside_grasp import upright_checkpoint
from audit_outside_contact_points import audit,read


def require(value,message):
    if not value:raise ValueError(message)


def compare(root):
    configs=[read(root/k/'python/experiment_config.json') for k in ('control','centered')]
    diff={k for k in configs[0].keys()|configs[1].keys() if configs[0].get(k)!=configs[1].get(k)}
    require(diff=={'center_stock_pinch'} and [c['center_stock_pinch'] for c in configs]==[False,True],
            'more than the declared stock pinch intervention changed')
    snapshot=load_snapshot(root/'source/snapshot.json');source=read(root/'source/result.json')
    require(source['source_snapshot']==snapshot and source['final_state']=='SUCCESS' and source['strict_shutdown_verified']
            and not source['manipulation_action_commanded'],'RGB-D source incorrect')
    rows={};starts=[]
    for role,cfg in zip(('control','centered'),configs):
        folder=root/role/'python';r=read(folder/'result.json');t=r['pipeline_result'];p=r['physical_row']
        contact=audit(root/role)
        require(not python_readback_errors(t,OUTSIDE_SCORE) and not snapshot_errors(t,snapshot) and
                cfg['source_commit']==snapshot['body']['source_commit'] and
                t['controlled_target_snapshot']==snapshot and r['strict_shutdown_verified'] and
                t['final_state']=='SUCCESS' and t['payload_contact_events'][-1]['phase']=='FINISHED_WORLD','task incomplete')
        starts.append(t['start_scene_admission'])
        matched=contact['stages']['closed_before_probe']
        require(matched['box_consistent']==matched['distinct_source_stamps'] and matched['box_consistent']>=5,
                'insufficient opposite-face samples')
        home=p['home_feedback'];samples=home['samples'];ref=home['expected_home']
        require(home['joint_names']==[f'panda_joint{i}' for i in range(1,8)]+['panda_finger_joint1','panda_finger_joint2'] and
                len(ref)==7 and len(samples)>=3 and all(s['valid'] and len(s['positions'])==9 for s in samples),'joint feedback differs')
        arm=max(abs(s['positions'][j]-ref[j]) for s in samples for j in range(7))
        fingers=max(abs(s['positions'][j]-t['gripper_open_position']) for s in samples for j in (7,8))
        require(arm<=home['home_tolerance_rad'] and fingers<=t['gripper_endpoint_acceptance_tolerance_m']
                and home['final_state']=='SUCCESS','post-terminal arm or finger feedback differs')
        trace=read(folder/'validator_physical_pose_trace.json')['samples']
        endpoints=[]
        for e in t['arm_action_deadline_events']:
            if not e['stage'].startswith(('cartesian_pre_place_transfer_stage_','cartesian_place_descent_stage_')):continue
            end=e['terminal_monotonic_s']
            s=next(s for s in reversed(trace) if s['receipt_steady_ns']*1e-9<=end)
            v=upright_checkpoint((s['receipt_steady_ns']*1e-9,s['quaternion']),end)
            endpoints.append(dict(stage=e['stage'],receipt_age_s=end-v['receipt_monotonic_s'],tilt_deg=v['tilt_deg'],within_limit=v['accepted']))
        require(len(endpoints)==10,'missing completed stages')
        require((not r['errors'] and r['final_state']==p['final_state']=='SUCCESS') if role=='centered' else
                (r['final_state']==p['final_state']=='FAILED' and len(r['errors'])==1 and 'final_tilt' in r['errors'][0]),
                'physical verdict differs')
        rows[role]=dict(source=contact['raw_sha256'],physical_state=r['final_state'],physical_errors=r['errors'],
            pipeline_state=t['final_state'],branch=t['selected_grasp_candidate_id'],arm_commands=len(t['arm_action_deadline_events']),
            hand_commands=len(t['gripper_command_history']),lift_delta_m=p['lift_delta_m'],place_error_m=p['place_error_m'],
            final_tilt_deg=p['final_tilt_deg'],arm_home_max_error_rad=arm,released_finger_max_error_m=fingers,
            post_terminal_joint_samples=len(samples),physical_trial_wall_s=p['elapsed_s'],computation_s=t['computation_budget']['consumed_s'],
            strict_shutdown=True,contact_stages=contact['stages'],retrospective_stage_tilts=endpoints,
            branch_support=t['outside_branch_receipt'].get('stock_support'))
    require(not paired_admission_errors(*starts),'admitted scenes differ')
    return dict(source_commit=configs[0]['source_commit'],snapshot_id=snapshot['snapshot_id'],
        world_sha256=snapshot['body']['world_sha256'],only_changed_config='center_stock_pinch',
        rows=rows,qualification=False,sample_size_per_role=1)

def guarded(root):
    from panda_manipulation.outside_grasp import upright_readback_errors
    folder=root/'python';r=read(folder/'result.json');t=r['pipeline_result'];p=r['physical_row'];cfg=read(folder/'experiment_config.json')
    snap=load_snapshot(root/'source/snapshot.json')
    require(not snapshot_errors(t,snap) and cfg['source_commit']==snap['body']['source_commit'] and
            r['final_state']==p['final_state']==t['final_state']=='SUCCESS' and r['strict_shutdown_verified']
            and not r['errors'] and cfg['center_stock_pinch'] and not upright_readback_errors(t)
            and not python_readback_errors(t,OUTSIDE_SCORE),'guarded verification failed')
    home=p['home_feedback'];samples=home['samples'];ref=home['expected_home']
    require(home['final_state']=='SUCCESS' and len(samples)>=3 and all(s['valid'] and len(s['positions'])==9 for s in samples),
            'guarded Home missing')
    arm=max(abs(s['positions'][i]-ref[i]) for s in samples for i in range(7))
    fingers=max(abs(s['positions'][i]-t['gripper_open_position']) for s in samples for i in (7,8))
    require(arm<=home['home_tolerance_rad'] and fingers<=t['gripper_endpoint_acceptance_tolerance_m'],'guarded final feedback differs')
    return dict(source_commit=cfg['source_commit'],snapshot_id=snap['snapshot_id'],source_sha256=sha256((folder/'result.json').read_bytes()).hexdigest(),
        physical_state=p['final_state'],branch=t['selected_grasp_candidate_id'],lift_delta_m=p['lift_delta_m'],
        place_error_m=p['place_error_m'],final_tilt_deg=p['final_tilt_deg'],home_max_error_rad=arm,
        released_finger_max_error_m=fingers,post_terminal_samples=len(samples),computation_s=t['computation_budget']['consumed_s'],
        wall_s=p['elapsed_s'],clean_exit=True,qualification=False,checkpoint_receipts=t['outside_upright_checks'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--guarded',type=Path);a=p.parse_args();out=compare(a.root)
    if a.guarded:out['independent_guarded_run']=guarded(a.guarded)
    with a.output.open('x') as stream:json.dump(out,stream,indent=2,allow_nan=False);stream.write('\n')
    print({k:r['physical_state'] for k,r in out['rows'].items()})
