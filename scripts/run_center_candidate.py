"""One fresh-world center candidate; never a qualification slot."""
import argparse
from pathlib import Path
import subprocess
import sys
import uuid

from audit_ranked_pregrasp_pair import audit
from panda_manipulation import execution_profiles as profiles, goal_scene_regression as protocol
from panda_manipulation import regression_scene as scene
from panda_manipulation import calibrated_suffix
from panda_manipulation.resumable_experiment import atomic
from run_random_regression import ROOT, grade_source_capture, runtime_identity
from run_fixed_regression import read,grade_capture
from panda_manipulation.controlled_target_snapshot import load_snapshot

POLICY='center_ranked_monitored_projection_v1'
SCENE='obstacle.center_tall_barrier.01'
EXTRAS=(
    '--pregrasp-probe-policy','shared_palm_pregrasp_1s_v1','--enable-continuous-loaded-descent',
    '--enable-transfer-duration-guard','--open-reverse-branch-policy','planned_open_reverse_seed_v1',
    '--enable-tilted-grasp-standoff','--enable-neutral-pre-place','--enable-lazy-pregrasp',
    '--enable-calibrated-suffix','--post-lift-refresh-policy','python_post_lift_owned_refresh_v1',
    '--finger-contact-profile','flat_pad_v1','--enable-low-attitude-transfer','--private-sparse-transfer-response',
    '--private-bounded-joint-search','--enable-scene-ranked-pregrasp','--loaded-transfer-watch-policy',
    'owned_loaded_transfer_watch_v1','--loaded-transfer-pose-clock','acquisition','--observe-carry-contacts',
    '--enable-flat-transfer-spline-projection')


def task_command(root,*,projection_replan=False,scene_id=SCENE,acceleration_repair=False,first_pass=False,select_reference=False):
    if sum((acceleration_repair,projection_replan,first_pass,select_reference))>1:raise ValueError('select one projection policy')
    command=profiles.command(scene.command('python',scene_id,root/'ranked',root/'input/snapshot.json',sys.executable),
                             'python',profiles.FULL_RESET)
    key=command.index('--grasp-selection-policy')+1
    if command[key]!='upright_cost_bias_v1' or set(command).intersection(x for x in EXTRAS if x.startswith('--')):
        raise ValueError('registered base changed; review candidate overrides')
    command[key]='first_complete_suffix_v1'
    return command+['--placement-goal-xy',*map(str,protocol.PLACEMENT_XY),*EXTRAS]+(
        ['--enable-projection-replan'] if projection_replan else ['--enable-acceleration-repair'] if acceleration_repair
        else ['--enable-first-pass-reference'] if first_pass else ['--select-projection-reference'] if select_reference else [])


def verify_candidate(folder,*,expected_retry=False,expected_repair=False,expected_first_pass=False,expected_selector=False):
    actual=read(folder/'result.json')['pipeline_result']
    config=read(folder/'experiment_config.json')
    errors=calibrated_suffix.readback_errors(actual,True)
    if any(r.get('select_projection_reference',False) is not expected_selector for r in (config,actual)):
        errors.append('requested geometry selection differs from config/terminal')
    if any(r.get('enable_acceleration_repair',False) is not expected_repair for r in (config,actual)):
        errors.append('requested acceleration repair differs from config/terminal')
    if any(r.get('enable_first_pass_reference',False) is not expected_first_pass for r in (config,actual)):
        errors.append('requested first-pass reference differs from config/terminal')
    if any(r.get('enable_projection_replan',False) is not expected_retry for r in (config,actual)):
        errors.append('requested projection replan differs from config/terminal')
    for key,value in (('enable_flat_transfer_spline_projection',True),
                      ('loaded_transfer_pose_clock','acquisition'),
                      ('loaded_transfer_watch_policy','owned_loaded_transfer_watch_v1')):
        if any(r.get(key)!=value for r in (actual,config)):errors.append('candidate readback differs: '+key)
    if config.get('calibrated_bridge_fixture_sha256') or 'bridge_probe' in (actual.get('calibrated_suffix_audit') or {}):
        errors.append('unexpected recorded bridge input')
    if errors:raise ValueError('; '.join(errors))
    return retry_summary(actual)


def retry_summary(task):
    """Report controller dispatch separately from admission and physical success."""
    events=task['arm_timing_events']
    evidence=(task.get('calibrated_suffix_audit') or {}).get('projection_replan')
    count=sum('projection_refused_reference' in e for e in events)
    if evidence is not None:
        from panda_manipulation.projection_replan import verify_retry
        verify_retry(task)
        sent=any(e['controller_commanded'] for e in events[evidence['timing_sequence']:]
                 if e['phase']=='ATTACHED_TRANSFER')
        return dict(enabled=True,refusals=count,admitted=True,alternative_sent=sent,
                    remaining_at_retry_s=evidence['remaining_s'])
    return dict(enabled=task.get('enable_projection_replan',False),refusals=count,admitted=False,
                alternative_sent=False,rejections=[e['projection_replan_rejection'] for e in events
                                                   if 'projection_replan_rejection' in e])


def main(argv,*,select_scene=False):
    p=argparse.ArgumentParser(description=__doc__)
    if select_scene:p.add_argument('--scene',choices=(SCENE,'obstacle.positive_y_barrier.01'),required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--matched-native-peer',action='store_true',help='run a separate MTC development task on the same input and URDF after Python passes')
    recovery=p.add_mutually_exclusive_group()
    recovery.add_argument('--projection-replan',action='store_true',help='allow one fully rechecked unsent projection retry')
    recovery.add_argument('--acceleration-repair',action='store_true',help='reconstruct one extreme interior derivative after an unsent refusal')
    recovery.add_argument('--first-pass-reference',action='store_true',help='project the checked preview only on matched straight joint paths')
    recovery.add_argument('--select-reference',action='store_true',help='select timing reference from geometry before projection')
    args=p.parse_args(argv)
    if args.matched_native_peer and not (select_scene and args.select_reference):
        p.error('a matched MTC peer requires the obstacle selector candidate')
    root=args.output_dir.resolve()
    if not root.is_relative_to(ROOT/'artifacts/runs') or root.exists():
        p.error('a new local run directory is required')
    scene_id=args.scene if select_scene else SCENE
    task=task_command(root,projection_replan=args.projection_replan,scene_id=scene_id,acceleration_repair=args.acceleration_repair,
                      first_pass=args.first_pass_reference,select_reference=args.select_reference)
    policy=POLICY if not args.projection_replan else 'center_ranked_projection_replan_v1'
    if select_scene:policy='obstacle_ranked_projection_replan_v1' if args.projection_replan else 'obstacle_ranked_projection_v1'
    if args.acceleration_repair:policy='ranked_isolated_acceleration_reconstruction_v1'
    if args.first_pass_reference:policy='ranked_matched_straight_preview_reference_v1'
    if args.select_reference:policy='ranked_geometry_selected_reference_v1'
    if not args.execute:
        print(protocol.canonical(dict(candidate=policy,command=task,matched_native_peer=args.matched_native_peer,
                                      formal_qualification_awarded=False)))
        return 0
    runtime=runtime_identity()
    if runtime['dirty']:raise ValueError('candidate requires a clean committed tree')
    commit=runtime['source_commit']
    plan=protocol.plan(commit,'obstacle','qualification',uuid.uuid4().hex)
    source=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(root/'input'),
            '--regression-scene',scene_id,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf',
            '--acquisition-plan-file',str(root/'acquisition_plan.json')]
    root.mkdir()
    atomic(root/'acquisition_plan.json',plan)
    atomic(root/'candidate.json',dict(policy=policy,runtime=runtime,scene=scene_id,source=source,task=task,
                                      qualification=False,physical_slots=2 if args.matched_native_peer else 1,
                                      matched_native_peer=args.matched_native_peer))
    def invoke(name,command):
        with (root/(name+'.log')).open('x') as stream:
            code=subprocess.run(command,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT).returncode
        (root/(name+'.exit')).write_text(str(code)+'\n')
        return code
    print('Acquiring fresh RGB-D snapshot:',scene_id,flush=True)
    code=invoke('source',source)
    verdict=grade_source_capture(root/'input',dict(scene_id=scene_id),commit,runtime,acquisition_plan=plan,
                                 acquisition_protocol=protocol,return_code=code)
    atomic(root/'source_grade.json',verdict)
    if not verdict['passed']:
        if args.matched_native_peer:atomic(root/'native_peer_status.json',dict(state='UNRUN',reason='source not admitted'))
        return 1
    if runtime_identity()!=runtime:raise ValueError('runtime changed after acquisition')
    print('Dispatching candidate in a fresh Gazebo world:',scene_id,flush=True)
    code=invoke('ranked',task)
    record=audit(root,commit,scene_id,ranked_only=True)
    record['variants']['ranked']['projection_replan']=verify_candidate(root/'ranked',expected_retry=args.projection_replan,
        expected_repair=args.acceleration_repair,expected_first_pass=args.first_pass_reference,expected_selector=args.select_reference)
    if args.select_reference:
        events=read(root/'ranked/result.json')['pipeline_result']['arm_timing_events']
        record['variants']['ranked']['reference_decisions']=[dict(
            choice=e['first_pass_reference']['selected'],reason=e['first_pass_reference']['selection_reason'],
            commanded=e['controller_commanded'],executed=e['executed']) for e in events if 'first_pass_reference' in e]
    if args.acceleration_repair:
        events=read(root/'ranked/result.json')['pipeline_result']['arm_timing_events']
        record['variants']['ranked']['derivative_repair']=[dict(sequence=e['sequence'],commanded=e['controller_commanded'],
            executed=e['executed']) for e in events if 'acceleration_repair' in e]
    record['candidate_policy']=policy
    atomic(root/'audit.json',record)
    print(protocol.canonical(record['variants']['ranked']))
    if args.matched_native_peer and code!=0:
        atomic(root/'native_peer_status.json',dict(state='UNRUN',reason='Python task did not pass',python_exit=code))
    if args.matched_native_peer and code==0:
        if runtime_identity()!=runtime:raise ValueError('runtime changed before MTC peer')
        binding=verdict['input_binding']
        snap=load_snapshot(root/'input/snapshot.json')
        if binding['snapshot_id']!=snap['snapshot_id']:raise ValueError('native peer snapshot changed')
        result=read(root/'ranked/result.json')['pipeline_result']
        model=result['start_scene_admission']['robot_description_sha256']
        peer=root/'native_peer';peer.mkdir()
        key='center' if scene_id==SCENE else 'positive'
        dest=peer/key
        command=profiles.command(scene.command('native',scene_id,dest,root/'input/snapshot.json',sys.executable),
                                 'native',profiles.FULL_RESET)+['--placement-goal-xy',*map(str,protocol.PLACEMENT_XY),
                                                               '--peer-flat-pad-urdf-sha256',model]
        case=dict(key=key,scene=scene_id,source=str(root),commit=commit,snapshot_id=snap['snapshot_id'],
                  command=command,peer_model_sha256=model)
        atomic(peer/'plan.json',dict(scope='matched flat-pad development peer only',cases=[case],qualification=False))
        print('Dispatching MTC with matched URDF:',model,flush=True)
        code=invoke('native_peer/'+key,command)
        graded=grade_capture(dest,'native',commit,snap,return_code=code,expected_runtime=runtime,scene_context=binding['context'],
                             execution_profile=profiles.FULL_RESET,placement_goal_xy=list(protocol.PLACEMENT_XY),
                             expected_native_peer_urdf=model)
        atomic(peer/(key+'_grade.json'),graded)
        atomic(root/'native_peer_status.json',dict(state='RECORDED',passed=graded['passed'],native_exit=code))
        print(protocol.canonical({k:graded[k] for k in ('passed','metrics','errors')}))
        if not graded['passed']:return 1
    return code
