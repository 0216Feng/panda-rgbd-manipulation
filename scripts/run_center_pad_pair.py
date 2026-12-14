"""One controlled center input, two fresh-world trials; no formal slots."""
import argparse
import subprocess
import sys
import uuid
from pathlib import Path

from audit_ranked_pregrasp_pair import audit,sha
from run_center_candidate import ROOT,SCENE,atomic,grade_source_capture,protocol,read,runtime_identity,task_command,verify_candidate
from panda_manipulation.grasp_standoff import readback_errors,PAD_CASE_ID
from panda_manipulation.loaded_transfer_watch import readback_errors as watch_errors

CASES=('original','centered')
HAND_CASES=('stock','effort')
HAND_PAIR='center_live_hand_profile_pair_v1'


def command(root,case,*,clearance_search=False):
    if case not in CASES:raise ValueError('undeclared pad case')
    cmd=task_command(root/case,select_reference=True)
    cmd[cmd.index('--controlled-target-snapshot-file')+1]=str(root/'input/snapshot.json')
    return cmd+['--center-pad-case',case]+(['--private-bounded-joint-clearance-screen'] if clearance_search else [])


def hand_command(root,case,clock_profile):
    if case not in HAND_CASES:raise ValueError('unknown hand profile')
    cmd=command(root,'centered',clearance_search=True)
    cmd[cmd.index('--output-dir')+1]=str(root/case/'ranked')
    if case=='effort':cmd[cmd.index('--gripper-execution-policy')+1]='shared_hand_effort_execution_v2'
    return cmd+['--controller-clock-profile',str(clock_profile)]


def invoke(cmd,log):
    with log.open('x') as stream:
        return subprocess.run(cmd,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT).returncode


def grade(root,case,commit):
    base=root/case;capture=base/'ranked'
    report=audit(base,commit,SCENE,ranked_only=True,input_dir=root/'input')
    verify_candidate(capture,expected_selector=True)
    config=read(capture/'experiment_config.json');result=read(capture/'result.json');t=result['pipeline_result']
    spec=read(root/'pair.json');hand_pair=spec['policy']==HAND_PAIR
    if config.get('private_bounded_joint_clearance_screen',False)!=spec.get('clearance_search',False):
        raise ValueError('clearance planner profile differs')
    if any(r.get('enable_reachable_pre_place',False)!=spec.get('reachable_pre_place',False) for r in (t,config)):
        raise ValueError('requested pre-place service differs')
    if any(r.get('enable_release_first_pre_place',False)!=spec.get('release_first',False) for r in (t,config)):
        raise ValueError('requested release-first policy differs')
    pad='centered' if hand_pair else case
    if (pad!=config.get('center_pad_case') or pad!=t.get('center_pad_case') or readback_errors(t,True)
            or watch_errors(t) or t.get('selected_grasp_candidate_id') not in (None,'',PAD_CASE_ID)):
        raise ValueError('selected grasp, readback geometry or guard differs')
    row=report['variants']['ranked']
    if hand_pair:
        expected='shared_hand_effort_execution_v2' if case=='effort' else 'shared_hand_execution_v1'
        sdk=result['selected_sensor_runtime'];maps=sdk['observed_sdk']['diagnostic_maps']
        clock=config['controller_clock_diagnostic']
        if (not sdk['verified'] or not sdk['files_unchanged'] or maps['sha256']!=spec['controller_clock_sha256']
                or maps['mapped_paths']!=[clock['library']] or maps['sha256']!=clock['sha256']
                or t['gripper_execution_policy']!=expected or config['gripper_execution_policy']!=expected
                or t.get('stopped_prefix_sha256') or t.get('stopped_prefix_seeded')):
            raise ValueError('clock, hand profile or prior-free scope differs')
        if result['final_state']=='SUCCESS':
            from panda_manipulation.hand_effort_readback import python_readback_errors as effort_errors
            from panda_manipulation.shared_hand_execution import readback_errors as stock_errors
            errors=(effort_errors if case=='effort' else stock_errors)(t)
            if errors:raise ValueError('; '.join(errors))
        row.update(hand_policy=expected,mapped_clock_sha256=maps['sha256'])
    watched=[e for e in t['arm_action_deadline_events'] if 'loaded_transfer_watch' in e]
    row.update(case=case,result_sha256=sha(capture/'result.json'),snapshot_id=report['snapshot_id'],
               world_sha256=report['world_sha256'],urdf_sha256=t['start_scene_admission']['robot_description_sha256'],
               carry=[dict(outcome=e['outcome'],stop_unconfirmed=e['stop_unconfirmed'],
                           cancellation_verified=(e.get('cancellation') or {}).get('verified',False),
                           peak_rotation_rad=max((s['rotation_rad'] for s in e['loaded_transfer_watch']['samples']),default=None))
                      for e in watched])
    return row


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--offline-screen',type=Path,required=True)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--clearance-search',action='store_true',help='screen both arms with the existing bounded world-clearance planner')
    p.add_argument('--reachable-pre-place',action='store_true',help='use contact-aware nominal IK in both worlds')
    p.add_argument('--release-first',action='store_true',help='seed nominal transfer from the live place endpoint in both worlds')
    p.add_argument('--compare-hand-profiles',action='store_true',help='use centered geometry in both slots and compare complete grip profiles')
    p.add_argument('--clock-profile',type=Path,help='required common pinned SDK clock runtime for the hand profile pair')
    p.add_argument('--resume',action='store_true',help='resume only after an already graded source at an unstarted case boundary')
    a=p.parse_args(argv);root=a.output_dir.resolve()
    if not root.is_relative_to(ROOT/'artifacts/runs') or root.exists()!=a.resume:
        p.error('new run or explicit resume at the original local run required')
    screening=read(a.offline_screen)
    bound=read(ROOT/'artifacts/baselines/center_pad_midpoint_pair_20261118/screen.json')
    if (sha(a.offline_screen)!=bound['admitted_screen_sha256'] or screening['policy']!='fixed_center_pad_midpoint_pair_v1'
            or screening['cases']['centered']['shift_base_mm']!=bound['shift_base_mm']
            or not all(screening['cases'][k]['eligible'] for k in CASES)):
        p.error('both geometries must pass offline')
    if bool(a.clock_profile)!=a.compare_hand_profiles or a.compare_hand_profiles and not a.clearance_search:
        p.error('hand comparison requires clearance search and an explicit shared clock profile')
    cases=HAND_CASES if a.compare_hand_profiles else CASES
    clock=None
    if a.compare_hand_profiles:
        from controller_clock_diagnostic import freeze
        clock=freeze(a.clock_profile)
    commands={k:hand_command(root,k,a.clock_profile.resolve()) if clock else command(root,k,clearance_search=a.clearance_search)
              for k in cases}
    if a.reachable_pre_place:
        if not a.clearance_search:p.error('reachable pre-place requires clearance search')
        for cmd in commands.values():cmd.append('--enable-reachable-pre-place')
    if a.release_first:
        if a.reachable_pre_place or not a.clearance_search:p.error('release-first requires exclusive clearance search')
        for cmd in commands.values():cmd.append('--enable-release-first-pre-place')
    if not a.execute:
        print(protocol.canonical(commands));return 0
    runtime=runtime_identity();commit=runtime['source_commit']
    if runtime['dirty']:raise ValueError('clean committed source required')
    spec=dict(policy=HAND_PAIR if clock else 'paired_center_pad_shift_order_control_v2',runtime=runtime,screen_sha256=sha(a.offline_screen),
              commands=commands,case_order=list(cases),qualification=False)
    if clock:spec['controller_clock_sha256']=clock['sha256']
    if a.clearance_search:spec['clearance_search']=True
    if a.reachable_pre_place:spec['reachable_pre_place']=True
    if a.release_first:spec['release_first']=True
    if not a.resume:
        root.mkdir()
        atomic(root/'pair.json',spec);plan=protocol.plan(commit,'obstacle','qualification',uuid.uuid4().hex)
        atomic(root/'acquisition_plan.json',plan)
        source=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(root/'input'),'--regression-scene',SCENE,
                '--sensor-implementation','serialized','--sensor-binding','absolute_sdf','--acquisition-plan-file',str(root/'acquisition_plan.json')]
        print('Acquiring one shared center input',flush=True)
        code=invoke(source,root/'source.log');(root/'source.exit').write_text(str(code)+'\n')
    else:
        if read(root/'pair.json')!=spec or not (root/'source_grade.json').exists() or (root/'summary.json').exists():
            raise ValueError('source, scope or terminal differs; cannot resume')
        plan=read(root/'acquisition_plan.json');code=int((root/'source.exit').read_text())
    verdict=grade_source_capture(root/'input',dict(scene_id=SCENE),commit,runtime,acquisition_plan=plan,
                                 acquisition_protocol=protocol,return_code=code)
    if a.resume:
        if verdict!=read(root/'source_grade.json'):raise ValueError('source grade changed')
    else:atomic(root/'source_grade.json',verdict)
    if not verdict['passed']:return 1
    rows=[]
    for case in cases:
        folder=root/case
        if folder.exists():
            if not a.resume or not (folder/'grade.json').exists():raise ValueError('existing attempt cannot be replaced')
            row=grade(root,case,commit)
            if row!=read(folder/'grade.json'):raise ValueError('prior grade changed')
        else:
            if runtime_identity()!=runtime:raise ValueError('runtime changed before dispatch')
            folder.mkdir()
            print('Fresh Gazebo world:',case,flush=True)
            code=invoke(commands[case],folder/'ranked.log');(folder/'ranked.exit').write_text(str(code)+'\n')
            try:row=grade(root,case,commit)
            except (OSError,ValueError,KeyError,TypeError,IndexError) as error:
                atomic(folder/'grade_error.json',dict(collector_exit=code,reason=str(error),case=case,
                                                      state='READER_REFUSED',replacement_allowed=False))
                raise
            atomic(folder/'grade.json',row)
        rows.append(row);print(protocol.canonical(row),flush=True)
        prior=read(folder/'ranked/result.json')['pipeline_result']
        if (prior.get('shared_hand_stop_unconfirmed') or any(e.get('stop_unconfirmed') for e in prior['arm_action_deadline_events'])
                or any(e['stop_unconfirmed'] or e['outcome']!='SUCCESS' and not e['cancellation_verified'] for e in row['carry'])):
            raise ValueError('unverified transfer terminal; no further dispatch')
    cfg=[read(root/k/'ranked/experiment_config.json') for k in cases]
    ranks=[read(root/k/'ranked/result.json')['pipeline_result']['scene_pregrasp_ranking'] for k in cases]
    if ranks[0]!=ranks[1] or ranks[0].get('geometry_basis')!='paired_unshifted_scores_v1':
        raise ValueError('paired ranking order or original geometry scores differ')
    if any(rows[0][k]!=rows[1][k] for k in ('snapshot_id','world_sha256','urdf_sha256')) or {
        k for k in cfg[0].keys()|cfg[1].keys() if k not in cfg[0] or k not in cfg[1] or cfg[0][k]!=cfg[1][k]}!={
            'gripper_execution_policy' if clock else 'center_pad_case'}:
        raise ValueError('pair differs in more than the declared case')
    atomic(root/'summary.json',dict(cases=rows,formal_slots_added=0,qualification=False))
    return 0 if all(r['state']=='SUCCESS' for r in rows) else 1


if __name__=='__main__':raise SystemExit(main())
