#!/usr/bin/env python3
"""Plan by default; qualify separately, freeze 30 visual inputs, then run 60 tasks."""
import argparse
from hashlib import sha256
from math import isfinite
from pathlib import Path
import re
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation import random_regression as protocol, regression_scene as scene, sensor_runtime, execution_profiles as profiles
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.capture_log import POLICY as LOG_POLICY, readback_errors as log_storage_errors
import capture_controlled_rgbd_snapshot as acquisition
import check_ros_graph_smoke as graph
import run_fixed_regression as reader
import run_sensor_fixed_regression as pinned


def runtime_identity():
    value = pinned.runtime_identity()
    value['base_runtime_reference_world_sha256'] = value.pop('derived_world_sha256')
    return value


def file_hashes(base):
    return {name:sha256((base/name).read_bytes()).hexdigest() for name in protocol.SOURCE_FILES}


def grade_source_capture(base, unit, commit, runtime, *, acquisition_plan,return_code=None, source_check=reader.verify_source, acquisition_protocol=protocol):
    errors=[];integrity=[];result={};binding=None
    try:
        result=reader.read(base/'result.json');config=reader.read(base/'experiment_config.json')
        source_check(reader.read(base/'source_manifest.json'),config,commit)
        expected_acquisition=acquisition_protocol.source_capture_binding(acquisition_plan,unit['scene_id'])
        if (expected_acquisition['source_commit']!=commit
                or protocol.canonical(config.get('acquisition_binding'))!=protocol.canonical(expected_acquisition)
                or protocol.canonical(result.get('acquisition_binding'))!=protocol.canonical(expected_acquisition)):
            integrity.append('source acquisition plan/mode/run binding differs')
        frozen=runtime['selected_sensor_runtime']
        options=scene.world_options(runtime)
        pose_plan_id=(scene.source_acquisition_plan(acquisition_plan,runtime)['plan_id']
                      if options['target_pose'] else None)
        if (config.get('target_pose_acquisition_plan_id')!=pose_plan_id or
                ('target_pose_acquisition_plan_id' in config)!=(pose_plan_id is not None)):
            integrity.append('source target pose acquisition plan differs')
        world,record=scene.prepare_world(reader.WORLD.read_bytes(),unit['scene_id'],**options)
        derived,plugin_binding,_=sensor_runtime.prepare_sensor_world(world,frozen['selected_sensor'],'absolute_sdf')
        if (config.get('source_commit')!=commit or result.get('source_commit')!=commit
                or protocol.canonical(config.get('regression_scene'))!=protocol.canonical(record)
                or (base/'world.sdf').read_bytes()!=derived
                or config.get('world_sha256')!=sha256(derived).hexdigest() or result.get('world_sha256')!=config['world_sha256']
                or config.get('base_world_sha256')!=sha256(world).hexdigest()
                or protocol.canonical(config.get('world_binding'))!=protocol.canonical(plugin_binding)):
            integrity.append('declared source/world binding differs')
        if (config.get('sensor_binding')!='absolute_sdf' or config.get('sensor_selection')!=frozen['selected_sensor']
                or config.get('sensor_runtime_before')!=frozen or result.get('sensor_runtime_before')!=frozen
                or result.get('sensor_files_unchanged') is not True):
            integrity.append('source sensor runtime differs or changed')
        if (type(config.get('acquisition_timeout_s')) is not int or config['acquisition_timeout_s']!=120
                or config.get('exception_provenance_policy')!=acquisition.EXCEPTION_POLICY
                or result.get('exception_provenance_policy')!=acquisition.EXCEPTION_POLICY):
            integrity.append('source deadline/exception policy differs')
        if any(result.get(key) is not False for key in ('physical_task_trial','manipulation_action_commanded','debugger_observer_interference')):
            integrity.append('source is instrumented or commands a task')
        log=(base/'launch.log').read_text();cleanup=reader.read(base/'cleanup.json')
        if config.get('capture_log_policy')!=LOG_POLICY:integrity.append('native source hot-log policy missing')
        integrity.extend(log_storage_errors(result.get('capture_log'),(base/'launch.log').read_bytes()))
        health=graph.shutdown_report(log,cleanup.get('graceful_launch_exit') is True)
        integrity.extend(acquisition.source_motion_errors(log))
        ordered_exit=acquisition.source_exit_contract(runtime)
        exit_field=acquisition.SOURCE_EXIT_RUNTIME_KEY
        if config.get(exit_field)!=ordered_exit or result.get(exit_field)!=ordered_exit:
            integrity.append('source exit policy differs from the frozen runtime')
        shutdown_errors=acquisition.source_shutdown_errors(health,cleanup,ordered_exit=ordered_exit,log=log)
        integrity.extend(shutdown_errors)
        if ordered_exit is not None:
            health['verified']=not shutdown_errors
        if result.get('strict_shutdown_verified') is not True:
            integrity.append('source producer strict exit failed')
        if any(result.get('shutdown_health',{}).get(key)!=value for key,value in health.items()):
            integrity.append('source shutdown log replay contradicts retained health')
        records=result['acquisition_exceptions']
        if not isinstance(records,list):raise ValueError('source exception records malformed')
        elapsed=result['elapsed_s']
        if type(elapsed) not in (int,float) or not isfinite(elapsed) or elapsed<=0:
            integrity.append('source elapsed time malformed')
        for value in records:
            if (set(value)!={'policy','operation','exception_type','message','errno','filename','filename2','elapsed_s','traceback','retries_added','scope'}
                    or value.get('policy')!=acquisition.EXCEPTION_POLICY or not value.get('operation') or not value.get('traceback')
                    or not value.get('exception_type') or type(value.get('retries_added')) is not int or value['retries_added']!=0
                    or type(value.get('elapsed_s')) not in (int,float) or not isfinite(value['elapsed_s'])
                    or not 0<=value['elapsed_s']<=elapsed
                    or value.get('errno') is not None and type(value['errno']) is not int
                    or any(value.get(key) is not None and not isinstance(value[key],str) for key in ('filename','filename2'))
                    or not isinstance(value.get('message'),str)):
                integrity.append('source exception provenance differs')
        if any(error.startswith('source acquisition: ') for error in result['errors']) and not records:
            integrity.append('handled source exception lacks provenance')
        if result.get('final_state')!='SUCCESS' or result.get('errors')!=[] or records:
            errors.append('original source acquisition failed')
        if return_code is not None and return_code!=(0 if result.get('final_state')=='SUCCESS' else 1):
            integrity.append('source exit contradicts producer result')
        if not errors:
            if result.get('initialization_verified') is not True or not acquisition.source_initialization_complete(log):
                integrity.append('source initialization not verified')
            snapshot=load_snapshot(base/'snapshot.json')
            if (snapshot!=result['source_snapshot'] or snapshot['snapshot_id']!=result['snapshot_id']
                    or snapshot['body']['source_commit']!=commit
                    or protocol.canonical(snapshot['body'].get('acquisition_binding'))!=protocol.canonical(expected_acquisition)):
                integrity.append('source snapshot/result identity differs')
            observed=result['actual_sdk_sensor'];identity=observed['identity']
            if (observed!=reader.read(base/'owned_sdk_sensor.json') or observed['policy']!='owned_sdk_sensor_maps_v1'
                    or observed['selected_sensor']!=frozen['selected_sensor'] or observed['sdk_sha256']!=frozen['sdk_sha256']
                    or observed['actual_process_maps'] is not True or observed['read_only'] is not True
                    or observed['debugger_involved'] is not False or observed['process_signals_sent'] is not False
                    or type(identity['tracer_pid']) is not int or identity['tracer_pid']!=0
                    or identity['state'] in ('Z','X','T','t') or identity['executable']!=frozen['sdk_path']
                    or identity['parent']!=identity['group']
                    or type(observed['observed_monotonic_s']) not in (int,float) or not isfinite(observed['observed_monotonic_s'])
                    or observed['observed_monotonic_s']<=0
                    or any(type(identity[key]) is not int or identity[key]<=0 for key in ('pid','parent','group','start_ticks'))
                    or re.findall(r'\[INFO\] \[gzserver-\d+\]: process started with pid \[(\d+)\]',log)!=[str(identity['pid'])]):
                integrity.append('actual owned untraced source SDK map not verified')
            context=scene.capture_context(unit['scene_id'],snapshot,reader.WORLD.read_bytes(),frozen,**options)
            binding=dict(scene_id=unit['scene_id'],snapshot_id=snapshot['snapshot_id'],world_sha256=sha256(derived).hexdigest(),
                         context=context,files_sha256=file_hashes(base),acquisition_binding=expected_acquisition)
            acquisition_protocol.validate_binding(binding,unit,commit,frozen,acquisition_plan)
    except (OSError,ValueError,KeyError,TypeError,AttributeError) as error:
        integrity.append('source replay: '+type(error).__name__+': '+str(error))
    return dict(passed=not errors and not integrity,integrity_verified=not integrity,
                original_state=result.get('final_state'),original_errors=result.get('errors'),
                acquisition_exceptions=result.get('acquisition_exceptions'),elapsed_s=result.get('elapsed_s'),
                input_binding=binding if not errors and not integrity else None,errors=errors+integrity)


def verify_inputs(base, corpus, runtime):
    for binding in corpus['body']['inputs']:
        directory=base/'sources'/binding['scene_id']
        if file_hashes(directory)!=binding['files_sha256']:raise ValueError('frozen source file changed: '+binding['scene_id'])
        snapshot=load_snapshot(directory/'snapshot.json')
        if protocol.canonical(snapshot['body'].get('acquisition_binding'))!=protocol.canonical(binding['acquisition_binding']):
            raise ValueError('frozen source acquisition binding changed')
        expected=scene.capture_context(binding['scene_id'],snapshot,reader.WORLD.read_bytes(),
                                       runtime['selected_sensor_runtime'],**scene.world_options(runtime))
        if protocol.canonical(expected)!=protocol.canonical(binding['context']):raise ValueError('frozen source context changed')
    return True


def grade_qualification(base, commit, runtime, *, execution_profile=profiles.LEGACY):
    try:
        frozen=reader.read(base/'plan.json');journal=reader.read(base/'journal.json')
        expected=protocol.plan(commit,'qualification',frozen['body']['run_id'],execution_profile=execution_profile)
        if protocol.canonical(frozen)!=protocol.canonical(expected):raise ValueError('qualification source/protocol/mode differs')
        protocol.validate_journal(frozen,journal)
        if protocol.canonical(reader.read(base/'runtime_identity.json'))!=protocol.canonical(runtime):raise ValueError('qualification runtime differs')
        if any(row['status']!='RECORDED' for row in journal['sources']+journal['tasks']):raise ValueError('qualification positions incomplete')
        corpus=protocol.make_corpus(frozen,journal,runtime)
        if (reader.read(base/'corpus.json')!=corpus or journal['corpus_id']!=corpus['corpus_id']):
            raise ValueError('qualification corpus differs')
        verify_inputs(base,corpus,runtime)
        results=[]
        for row in journal['sources']:
            value=grade_source_capture(base/'sources'/row['scene_id'],row,commit,runtime,acquisition_plan=frozen,return_code=row['collector_return_code'])
            if protocol.canonical(value)!=protocol.canonical(row['verdict']):raise ValueError('qualification source readback changed')
            results.append(value)
        by_scene={value['scene_id']:value for value in corpus['body']['inputs']}
        for row in journal['tasks']:
            snapshot=load_snapshot(base/'sources'/row['scene_id']/'snapshot.json')
            value=reader.grade_capture(base/'captures'/row['case_id'],row['backend'],commit,snapshot,
                return_code=row['collector_return_code'],expected_runtime=runtime,scene_context=by_scene[row['scene_id']]['context'],
                execution_profile=execution_profile)
            if protocol.canonical(value)!=protocol.canonical(row['verdict']):raise ValueError('qualification task readback changed')
            results.append(value)
        if not all(value['passed'] and value['integrity_verified'] and not value.get('controller_failure') for value in results):
            raise ValueError('qualification original/readback failure retained')
        result=dict(passed=True,source_commit=commit,visual_sources=3,physical_tasks=6,results=results,errors=[])
        if execution_profile!=profiles.LEGACY:result['execution_profile']=execution_profile
        return result
    except (OSError,ValueError,KeyError,TypeError,AttributeError) as error:
        return dict(passed=False,source_commit=commit,errors=[type(error).__name__+': '+str(error)])


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--mode',choices=['cohort','qualification'],default='cohort')
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--qualification-dir',type=Path)
    parser.add_argument('--execution-profile',choices=profiles.PROFILES,default=profiles.LEGACY)
    args=parser.parse_args(argv);out=args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT/'artifacts/runs'):parser.error('new ignored output required; no resume/replacement')
    if args.mode=='qualification' and args.qualification_dir is not None:parser.error('qualification mode takes no reused readiness input')
    commit=reader.git('rev-parse','HEAD')
    if reader.git('status','--porcelain'):parser.error('commit source before freezing random plan')
    machine_name=profiles.machine_filename(args.execution_profile)
    machine=reader.read(ROOT/'docs'/machine_name)
    if protocol.canonical(machine)!=protocol.canonical(protocol.protocol_manifest(args.execution_profile)):
        parser.error('committed random protocol differs from generator')
    frozen=protocol.plan(commit,args.mode,uuid.uuid4().hex,execution_profile=args.execution_profile);journal=protocol.initial_journal(frozen)
    out.mkdir(parents=True);reader.write(out/'plan.json',frozen)
    def persist(rows):
        reader.write(out/'journal.json',rows);reader.write(out/'summary.json',protocol.summary(frozen,rows))
        csv,markdown=protocol.reports(frozen,rows)
        reader.write_text(out/'attempts.csv',csv);reader.write_text(out/'report.md',markdown)
    persist(journal)
    if not args.execute:
        print(f"PLAN ONLY {args.mode}: {len(journal['sources'])} source and {len(journal['tasks'])} task positions UNRUN; no ROS dispatch.")
        return 0
    if args.mode=='cohort' and args.qualification_dir is None:
        journal['halt_reason']='same-source three-stratum qualification required';persist(journal);return 2
    try:
        runtime=runtime_identity()
        if runtime['source_commit']!=commit or runtime['dirty']:raise ValueError('source changed during admission')
        if args.mode=='cohort':
            readiness=grade_qualification(args.qualification_dir.resolve(),commit,runtime,execution_profile=args.execution_profile)
            reader.write(out/'readiness.json',readiness)
            if readiness['passed'] is not True:raise ValueError('same-source qualification failed; no dispatch')
        reader.write(out/'runtime_identity.json',runtime)
    except Exception as error:
        journal['halt_reason']='readiness: '+type(error).__name__+': '+str(error);persist(journal);return 2
    plan_sha=sha256((out/'plan.json').read_bytes()).hexdigest()
    frozen_identity=dict(runtime=runtime,plan_file_sha256=plan_sha)
    def identity():
        return dict(runtime=runtime_identity(),plan_file_sha256=sha256((out/'plan.json').read_bytes()).hexdigest())
    corpus_hash=None
    def freeze(corpus):
        nonlocal corpus_hash
        if (out/'corpus.json').exists():raise ValueError('corpus cannot be replaced')
        reader.write(out/'corpus.json',corpus);corpus_hash=sha256((out/'corpus.json').read_bytes()).hexdigest()
    def verify(corpus):
        if sha256((out/'corpus.json').read_bytes()).hexdigest()!=corpus_hash:raise ValueError('corpus file changed')
        if protocol.canonical(reader.read(out/'corpus.json'))!=protocol.canonical(corpus):raise ValueError('corpus body changed')
        return verify_inputs(out,corpus,runtime)
    def source_command(unit):
        return [sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(out/'sources'/unit['scene_id']),
                '--regression-scene',unit['scene_id'],'--sensor-implementation','serialized','--sensor-binding','absolute_sdf',
                '--acquisition-plan-file',str(out/'plan.json')]
    def invoke(row,task):
        destination=out/('captures' if task else 'sources')/(row['case_id'] if task else row['scene_id'])
        if destination.exists():raise ValueError('existing capture cannot be replaced')
        command=(scene.command(row['backend'],row['scene_id'],destination,out/'sources'/row['scene_id']/'snapshot.json',sys.executable)
                 if task else source_command(row))
        if task:command=profiles.command(command,row['backend'],args.execution_profile)
        name=row['case_id'] if task else row['scene_id']+'.source'
        print('Starting '+args.mode+' '+name,flush=True)
        with (out/(name+'_runner.log')).open('x') as log:
            return subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT).returncode
    def grade_task(row,code):
        corpus=reader.read(out/'corpus.json')
        binding=next(value for value in corpus['body']['inputs'] if value['scene_id']==row['scene_id'])
        return reader.grade_capture(out/'captures'/row['case_id'],row['backend'],commit,
            load_snapshot(out/'sources'/row['scene_id']/'snapshot.json'),return_code=code,expected_runtime=runtime,scene_context=binding['context'],
            execution_profile=args.execution_profile)
    report=protocol.execute(frozen,journal,runtime=runtime,identity=identity,frozen_identity=frozen_identity,
        invoke_source=lambda row:invoke(row,False),grade_source=lambda row,code:grade_source_capture(out/'sources'/row['scene_id'],row,commit,runtime,acquisition_plan=frozen,return_code=code),
        freeze=freeze,verify_corpus=verify,invoke_task=lambda row:invoke(row,True),grade_task=grade_task,persist=persist)
    print(report,flush=True)
    required='DEVELOPMENT_PASS' if args.mode=='qualification' else 'PASS'
    return 0 if report['halt_reason'] is None and all(value['gate']==required for value in report['backends'].values()) else 1


if __name__=='__main__':raise SystemExit(main())
