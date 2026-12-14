#!/usr/bin/env python3
"""Compare two Gazebo finger surfaces under the nominal fixed task, not a release cohort."""
import argparse
from copy import deepcopy
import fcntl
from hashlib import sha256
import os
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from diagnostics.run_fixed_lift_load_witness import ENV, file_hash
from diagnostics.run_fixed_lift_time_study import job
from diagnostics.run_release_waveform_study import checkpoint, collect_once, replay
from run_bounded_hand_obstacle import runtime_identity
from run_fixed_regression import read, verify_source
from panda_manipulation import bounded_obstacle_qualification as bounded
from panda_manipulation.admission_model import installed_descriptions, verify_terminal
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import PauseSignals, owned_processes, ownership_scope, visibility_proof
from panda_manipulation.finger_contact_geometry import FIXED_PAD_SCENE as SCENE, FLAT, STOCK, configure
from panda_manipulation.late_held_diagnostic import DRIFT, replay_evidence
from panda_manipulation.lift_load_witness import SPEC, replay as replay_load
from panda_manipulation.resumable_experiment import digest
from panda_manipulation.start_scene_admission import paired_admission_errors
from panda_manipulation.stock_pinch_support import verify_mount


PROFILES = (STOCK, FLAT)
TRANSFER = 'cartesian_pre_place_transfer_stage_1_of_4'


def model_identity():
    stock, srdf = installed_descriptions(STOCK)
    flat, flat_srdf = installed_descriptions(FLAT)
    if flat != configure(stock, FLAT) or srdf != flat_srdf:
        raise ValueError('planning models differ beyond the registered pads')
    for model, profile in zip((stock,flat), PROFILES, strict=True):
        verify_mount(model, contact_profile=profile)
    return dict(urdf={name:sha256(xml.encode()).hexdigest() for name,xml in zip(PROFILES,(stock,flat),strict=True)},
                srdf=sha256(srdf.encode()).hexdigest())


def capture_once(out, profile, argv, tag, pause):
    archive = out/(profile+'-lift-native.jsonl')
    if (out/(profile+'-supervision.json')).exists():
        return collect_once(out,profile,argv,tag,pause)
    with TemporaryDirectory(prefix='panda-fixed-pad-',dir='/tmp') as staging:
        spool=Path(staging)/'lift-native.jsonl'
        os.environ[ENV]=str(spool)
        try:
            return collect_once(out,profile,argv,tag,pause)
        finally:
            os.environ.pop(ENV,None)
            if spool.is_file():
                with archive.open('xb') as dst, spool.open('rb') as src:
                    shutil.copyfileobj(src,dst)


def case(out, profile, runtime, snapshot, receipt):
    directory=out/profile
    base,start=replay(directory,'python',bounded.QUINTIC_RELEASE,runtime,snapshot,receipt,
                      worker_profile=bounded.EIGHT,fixed_pad_diagnostic=(profile==FLAT))
    result=read(directory/'result.json');task=result['pipeline_result']
    physical=result['physical_row']
    errors=base['integrity_errors']; boundary=load=prefix=None
    try:
        if result.get('strict_shutdown_verified') is not True or (
                verify_terminal(task,directory/'world.sdf',profile)!=result.get('fk_replay')):
            raise ValueError('measured model or strict shutdown did not replay')
        approval,=[a for a in task['arm_timing_events'] if a['step']==TRANSFER]
        held=approval['late_held_dispatch']
        replay_evidence(held,task)
        boundary=dict(commands=bool(approval['controller_commanded']),passed=held['attachment']['passed'],
                      physical=held['attachment']['physical'],reason=held.get('reason'))
        stamps=[r for r in task['arm_timing_events'] if r['controller_commanded']]
        lift,=[i for i,r in enumerate(stamps) if r['step']=='cartesian_lift']
        prefix=[dict(step=r['step'],phase=r['phase'],digest=r['execution_trajectory_sha256'],clearance=r['clearance'])
                for r in stamps[:lift+1]]
        if not all(isinstance(r['digest'],str) and len(r['digest'])==64 and r['clearance'] for r in prefix):
            raise ValueError('missing emitted prefix command hashes or checked scene distances')
    except (KeyError,TypeError,ValueError,IndexError,AttributeError) as error:
        errors.append('guard or collision-checked command did not replay: '+str(error))
    try:
        load,_=replay_load(out/(profile+'-lift-native.jsonl'),task,directory/'world.sdf')
    except (OSError,KeyError,TypeError,ValueError,IndexError,AttributeError,RuntimeError) as error:
        errors.append('native lift recorder did not replay: '+str(error))
    row=dict(base,profile=profile,selected_candidate=task.get('selected_grasp_candidate_id'),
             boundary=boundary,load=load,emitted_prefix=prefix,
             independent_physical_pass=(physical.get('final_state')=='SUCCESS'
                and (physical.get('home_feedback') or {}).get('final_state')=='SUCCESS'
                and result.get('strict_shutdown_verified') is True),
             collector_errors=result.get('errors',[]))
    return row,start


def paired_errors(rows,starts,models):
    errors=[f'{r["profile"]}: {error}' for r in rows for error in r['integrity_errors']]
    try:
        left,right=deepcopy(starts)
        key='robot_description_sha256'
        if [left[key],right[key]] != [models['urdf'][p] for p in PROFILES]:
            raise ValueError('actual models do not match the two pinned identities')
        right[key]=left[key]
        errors+=paired_admission_errors(left,right)
    except (AttributeError,KeyError,TypeError,ValueError) as error:
        errors.append('paired pre-motion admission: '+str(error))
    if not rows[0]['selected_candidate'] or rows[0]['selected_candidate']!=rows[1]['selected_candidate']:
        errors.append('different or missing nominal grasp branch')
    def command_keys(records):
        return [(row['step'],row['phase'],row['digest']) for row in (records or [])]
    a,b=(command_keys(case['emitted_prefix']) for case in rows)
    if not a or a!=b:
        errors.append('emitted commands through main lift were not byte-equivalent')
    return errors


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--resume',action='store_true')
    args=p.parse_args();out=args.output_dir.resolve()
    if (not out.is_relative_to(ROOT/'artifacts/runs') or out.exists()!=args.resume
            or args.resume==(args.controller_clock_profile is not None)
            or any(os.environ.get('PANDA_NATIVE_'+k+'_STREAM') for k in ('LIFT','PULSE','FINGER','CARRY'))):
        raise ValueError('use fresh output with a clock, or explicit same-source resume without one')
    clock=(Path(read(out/'plan.json')['runtime'][bounded.RUNTIME_KEY]['profile_path']) if args.resume
           else args.controller_clock_profile)
    runtime=runtime_identity(clock)
    if runtime['dirty']:raise ValueError('commit the comparison source first')
    observer=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/pulse_stream_witness'
    reader=observer.with_name('held_state_reader')
    source=out/'source';snapshot_path=source/'snapshot.json'
    capture=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(source),
             '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    commands={p:job('off',out/p,snapshot_path,runtime) for p in PROFILES}
    commands[FLAT]+= ['--finger-contact-profile',FLAT,'--fixed-pad-diagnostic']
    plan=dict(policy='fixed_same_snapshot_pad_pair_v1',scene=SCENE,runtime=runtime,models=model_identity(),
              source=capture,order=list(PROFILES),commands=commands,witness=SPEC,
              executable_sha256={binary.name:file_hash(binary) for binary in (observer,reader)},
              formal_slots=0,retries=0,question='Does replacing only the contact surface prevent the verified rotation refusal?')
    if not args.resume:out.mkdir(parents=True)
    checkpoint(out/'plan.json',plan);tag=digest(plan)
    rows=[];starts=[]
    with (out/'writer.lock').open('a') as lock,ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if owned_processes(tag):raise ValueError('study still has owned processes')
        def pause():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
        src=collect_once(out,'source',capture,tag,pause)
        if src['return_code'] or read(source/'result.json')['final_state']!='SUCCESS':
            raise ValueError('fresh fixed input did not pass')
        snapshot=load_snapshot(snapshot_path)
        verify_source(read(source/'source_manifest.json'),read(source/'experiment_config.json'),runtime['source_commit'])
        for profile in PROFILES:
            receipt=capture_once(out,profile,commands[profile],tag,pause)
            row,start=case(out,profile,runtime,snapshot,receipt)
            rows.append(row);starts.append(start)
            checkpoint(out/(profile+'-readback.json'),row)
            print(profile+': '+str(row['physical_success'])+' '+str(row['reason'])+' '+str(row['integrity_errors']),flush=True)
    if {b.name:file_hash(b) for b in (observer,reader)}!=plan['executable_sha256']:
        raise ValueError('observer or reader binary changed during physical capture')
    errors=paired_errors(rows,starts,plan['models'])
    reproduced=bool(rows[0]['boundary'] and rows[0]['boundary']['reason']==DRIFT
        and not rows[0]['boundary']['commands'] and (rows[0]['load'] or {}).get('classification')=='persistent_at_lift_end')
    promising=bool(rows[1]['boundary'] and rows[1]['boundary']['passed'] and rows[1]['boundary']['commands']
        and rows[1]['physical_success'] and (rows[1]['load'] or {}).get('complete_paired_force_samples',0)>0
        and not rows[1]['integrity_errors'])
    checkpoint(out/'diagnostic.json',dict(policy=plan['policy'],source_commit=runtime['source_commit'],
        snapshot_id=snapshot['snapshot_id'],cases=rows,comparison_errors=errors,baseline_reproduced=reproduced,
        pad_completed_with_native_contact=promising,geometry_only_improvement=not errors and reproduced and promising,
        formal_slots=0))
    print('Comparison errors:',errors,flush=True)
    return int(bool(errors))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError,AttributeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
