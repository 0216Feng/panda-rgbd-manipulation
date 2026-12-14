"""Verify center peer evidence without combining interrupted, development, and formal slots."""
import argparse
from math import degrees
from pathlib import Path
from audit_ranked_pregrasp_pair import frozen_benchmark_files
from run_center_pad_pair import ROOT,SCENE,grade,read,sha,atomic
from run_center_candidate import grade_capture,grade_source_capture,profiles,protocol,load_snapshot
from run_fixed_regression import verify_source
from panda_manipulation.home_feedback import verify_home_feedback


def require(ok,msg):
    if not ok:raise ValueError(msg)


def home_error(home,terminal):
    verify_home_feedback(home,terminal)
    require(home['final_state']=='SUCCESS','post-terminal home refusal')
    return max(abs(q-ref) for s in home['samples'] if s['valid']
               for q,ref in zip(s['positions'][:7],home['expected_home'],strict=True))


def run(root,previous,peer):
    spec=read(root/'pair.json');runtime=spec['runtime'];commit=runtime['source_commit']
    first=read(previous/'plan.json');plan=read(peer/'plan.json')
    require(plan['previous_plan_sha256']==sha(previous/'plan.json') and not plan['replacement'] and
            not any((previous/k).exists() for k in ('native/result.json','exit.json','grade.json')),'interruption boundary differs')
    a,b=first['command'][:],plan['command'][:];i=a.index('--output-dir')+1
    require(a[i]==str(previous/'native') and b[i]==str(peer/'native') and a[:i]+a[i+1:]==b[:i]+b[i+1:] and
            plan['commit']==first['commit']==commit and not plan['qualification'],'peer protocol changed')
    files=frozen_benchmark_files(commit)
    def verify(m,c,s):
        require(s==commit,'source commit differs');verify_source(m,c,s,required_files=files)
    source=grade_source_capture(root/'input',dict(scene_id=SCENE),commit,runtime,acquisition_plan=read(root/'acquisition_plan.json'),
        acquisition_protocol=protocol,source_check=verify,return_code=int((root/'source.exit').read_text()))
    require(source==read(root/'source_grade.json') and source['passed'],'RGB-D source not admitted')
    snap=load_snapshot(root/'input/snapshot.json')
    summary=read(root/'summary.json')
    for row in summary['cases']:
        require(grade(root,row['case'],commit)==row==read(root/row['case']/'grade.json'),'Python grade changed')
    stock,effort=summary['cases']
    require(stock['case']=='stock' and stock['state']=='FAILED' and effort['case']=='effort' and effort['state']=='SUCCESS'
            and summary['qualification'] is False and summary['formal_slots_added']==0,'Python scope differs')
    py=root/'effort/ranked';nd=peer/'native';p=read(py/'result.json');n=read(nd/'result.json')
    model=effort['urdf_sha256'];g=grade_capture(nd,'native',commit,snap,return_code=read(peer/'exit.json')['code'],
        expected_runtime=runtime,scene_context=source['input_binding']['context'],execution_profile=profiles.FULL_RESET,
        placement_goal_xy=list(protocol.PLACEMENT_XY),expected_native_peer_urdf=model,source_check=verify)
    require(g==read(peer/'grade.json') and g['passed'] and g['integrity_verified'],'peer success not verified')
    pt,nt=p['pipeline_result'],n['native_result']
    pa,na=(t['start_scene_admission'] for t in (pt,nt))
    pc,nc=(read(d/'experiment_config.json') for d in (py,nd))
    require(pa['robot_description_sha256']==na['robot_description_sha256']==plan['model_sha256']==model and
            pa['robot_description_semantic_sha256']==na['robot_description_semantic_sha256'] and
            sha(py/'world.sdf')==sha(nd/'world.sdf')==pa['world_sha256']==na['world_sha256']==plan['world_sha256'] and
            pc['explicit_object_placement_goal']==nc['explicit_object_placement_goal'] and
            pc['controlled_target_snapshot']==nc['controlled_target_snapshot']==snap and
            snap['snapshot_id']==plan['snapshot_id']==effort['snapshot_id'] and p['strict_shutdown_verified']
            and n['shutdown_health_verified'],'model, scene, goal, source or shutdown differs')
    ca=pt['calibrated_suffix_audit'];steps=[e['step'] for e in pt['arm_timing_events'] if e['controller_commanded'] and e['executed']]
    require(steps[steps.index('ompl_to_pre_place')+1:]==[*(f'cartesian_place_descent_stage_{i}_of_6' for i in range(1,7)),
            'cartesian_retreat','return_home'] and ca['post_transfer_attachment_check']['passed']
            and not ca['measured_transfer_endpoint']['positions_rewritten'] and not ca['measured_transfer_endpoint']['timestamps_rewritten']
            and pt['tactile_release_verified'] and 'preview_joint_refresh' not in ca,'actual measured suffix differs')
    s=read(root/'stock/ranked/result.json')['pipeline_result']['post_lift_refresh_events'][-1]
    require(not s['model_written'] and not s['correction_measurement']['admitted'] and not stock['carry'],'failed lift regraded')
    def outcome(row,home,t,terminal):
        return dict(**{k:row[k] for k in ('lift_delta_m','place_error_m','final_tilt_deg')},
                    worst_observed_home_error_rad=home_error(home,terminal),gripper=t['gripper_execution_policy'],selection=t['grasp_selection_policy'])
    return dict(commit=commit,snapshot_id=snap['snapshot_id'],world_sha256=plan['world_sha256'],urdf_sha256=model,
                srdf_sha256=pa['robot_description_semantic_sha256'],qualification=False,framework_ranking=False,
                interrupted_peer='INTERRUPTED_NO_TERMINAL',stock_refusal=s['correction_measurement'],
                python=outcome(p['physical_row'],p['physical_row']['home_feedback'],pt,pt),
                native=outcome(g['metrics'],n['independent_home_feedback'],nt,dict(final_state=nt['final_state'],
                    execute_trajectories=nt['execute_task_requested'] is True and nt['execution_performed'] is True,
                    visualize_only_execution=False)),
                python_carry_peak_deg=degrees(effort['carry'][0]['peak_rotation_rad']),joint_refresh_triggered=False,
                evidence_sha256=dict(source=sha(root/'source_grade.json'),python=sha(py/'result.json'),stock=stock['result_sha256'],
                                     interrupted_plan=sha(previous/'plan.json'),peer=sha(nd/'result.json'),peer_grade=sha(peer/'grade.json')))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('pair','interrupted','peer','out'):p.add_argument(k,type=Path)
    a=p.parse_args();paths=[v.resolve() for v in (a.pair,a.interrupted,a.peer,a.out)]
    require(all(v.is_relative_to(ROOT/'artifacts/runs') for v in paths) and not paths[-1].exists(),'fresh private output required')
    result=run(*paths[:3]);atomic(paths[-1],result);print(result)
