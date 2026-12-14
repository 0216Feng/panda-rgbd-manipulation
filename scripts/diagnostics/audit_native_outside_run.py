"""Summarize a registered native centered-task capture without promoting failed motion."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from panda_manipulation.admission_model import installed_descriptions,verify_terminal
from panda_manipulation.controlled_target_snapshot import load_snapshot,native_readback_errors as snapshot_errors
from panda_manipulation.native_outside import check
from panda_manipulation.start_scene_admission import replay_readback


def read(path):return json.loads(path.read_text())


def audit(root):
    snap=load_snapshot(root/'source/snapshot.json');source=read(root/'source/result.json')
    folder=root/'native';cfg=read(folder/'experiment_config.json');r=read(folder/'result.json');t=r['native_result']
    world=folder/'world.sdf';digest=lambda f:sha256(f.read_bytes()).hexdigest()
    if (source['final_state']!='SUCCESS' or not source['strict_shutdown_verified'] or source['manipulation_action_commanded']
            or snap!=source['source_snapshot'] or t['controlled_target_snapshot']!=snap or
            cfg['source_commit']!=snap['body']['source_commit'] or cfg['world_sha256']!=digest(world)
            or snap['body']['world_sha256']!=digest(world) or not cfg['native_center_stock_pinch']
            or not cfg['verify_workcell_fk'] or cfg['grasp_selection_policy']!='none'):
        raise ValueError('source, stock model or frozen task binding differs')
    admission=replay_readback(t['start_scene_admission'])
    fk=verify_terminal(t,world,'stock')
    viable=check(t,installed_descriptions('stock')[0]);rows=t['native_outside_branches']
    commands=[e for e in t['execution_events'] if e.get('event')=='controller_command']
    health=read(folder/'shutdown_health.json');cleanup=read(folder/'cleanup.json')
    if cleanup['residual_owned_group']:raise ValueError('owned group still present')
    result=dict(source_commit=cfg['source_commit'],snapshot_id=snap['snapshot_id'],world_sha256=digest(world),
        raw_sha256={p.name:digest(p) for p in (folder/'result.json',folder/'experiment_config.json',folder/'shutdown_health.json')},
        model_sha256=admission['robot_description_sha256'],initial_fk_error_m=fk['position_error_m'],
        task=t['final_state'],verdict=r['final_state'],stage=t['execution_stage'],reason=t['reason'],
        counts={kind:{'rows':sum(r['release']==release for r in rows),'clear':sum(r['release']==release and r['clear'] for r in rows),
                'viable_ids':sorted(viable[release])} for kind,release in [('pick',False),('place',True)]},
        planned_solution_count=t.get('solution_count'),planned_motion_names=t.get('motion_names'),
        selected_pick=t['shared_grasp_selected_id'],selected_release=t['native_outside_release_id'],
        controller_commands=[e['stage'] for e in commands],completed=t['executed_stage_names'],
        physical_validation=r.get('physical_validation'),calibrated=t['native_payload_calibration_applied'],
        native_upright_checks=t['native_outside_upright'],computation_s=t['computation_budget']['consumed_s'],
        wall_s=r['elapsed_s'],strict_shutdown=health['verified'],no_residual_owned_group=True,
        physical_success_awarded=r['final_state']=='SUCCESS',qualification=False)
    if result['physical_success_awarded'] and (not health['verified'] or r['errors'] or t['final_state']!='SUCCESS'
            or snapshot_errors(t,snap) or not result['calibrated'] or not t['executed_home_verified']):
        raise ValueError('incomplete nominal, calibrated or physical evidence')
    return result


def pair(root):
    from audit_stock_pinch_pair import guarded
    from panda_manipulation.fixed_regression import physical_errors,physical_arithmetic_errors
    from panda_manipulation.start_scene_admission import paired_admission_errors
    from panda_manipulation.outside_grasp import CENTERED,CLEAR_PALM,PITCHED
    n=read(root/'native/result.json');p=read(root/'python/result.json')
    a=audit(root);b=guarded(root);nt=n['native_result'];pt=p['pipeline_result']
    if (a['snapshot_id']!=b['snapshot_id'] or a['source_commit']!=b['source_commit'] or
            paired_admission_errors(nt['start_scene_admission'],pt['start_scene_admission'])):
        raise ValueError('peer inputs or admission differ')
    raised=nt.get('native_model_palm_clearance',False);pitched=nt.get('stock_pitch_compensation',False)
    if raised!=pt.get('model_palm_clearance',False) or pitched!=pt.get('stock_pitch_compensation',False):
        raise ValueError('peer grasp geometry differs')
    policy=PITCHED if pitched else CLEAR_PALM if raised else CENTERED
    if pitched:
        from panda_manipulation.stock_obstacle_qualification import native_loaded_clearance_errors
        from panda_manipulation.outside_route import readback_errors
        if (not nt.get('native_release_midpoints') or not pt.get('outside_release_midpoints') or
                native_loaded_clearance_errors(nt['command_clearance_events']) or readback_errors(pt,root/'python/outside_timing')):
            raise ValueError('peer pitched release or dispatch checks differ')
    for name,phys,w in [('native',n['physical_validation'],n['elapsed_s']),
                         ('python',p['physical_row'],p['physical_row']['elapsed_s'])]:
        goal=read(root/name/'experiment_config.json')['explicit_object_placement_goal']['settled_center_world']
        if physical_errors(phys,w) or physical_arithmetic_errors(phys,name=='native',goal):
            raise ValueError('physical peer did not pass')
    h=n['independent_home_feedback'];samples=h['samples']
    if h['final_state']!='SUCCESS' or len(samples)<3 or not all(s['valid'] for s in samples):raise ValueError('native Home differs')
    arm=max(abs(s['positions'][i]-h['expected_home'][i]) for s in samples for i in range(7))
    fingers=max(abs(s['positions'][i]-.035) for s in samples for i in (7,8))
    if arm>h['home_tolerance_rad'] or fingers>.001:raise ValueError('nine-joint Home/released fingers differ')
    ids={f"{policy}_w{r['wrist']}_b{r['branch']}" for r in nt['native_outside_branches'] if not r['release'] and r.get('pregrasp_matched',True)}
    if ids!=set(pt['outside_branch_receipt']['candidate_ids']):raise ValueError('intrinsic pickup inventory differs')
    b.update(arm_commands=len(pt['arm_action_deadline_events']),hand_commands=len(pt['gripper_command_history']))
    return dict(native=a,python=b,pick_inventory=sorted(ids),nine_joint_feedback=dict(samples=len(samples),
                arm_max_rad=arm,finger_max_m=fingers),qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--pair',action='store_true')
    a=p.parse_args();report=(pair if a.pair else audit)(a.root)
    with a.output.open('x') as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print(a.output)
