#!/usr/bin/env python3
"""Capture or replay a flat-pad contact clock witness outside qualification."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import sys
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]

from diagnostics.audit_contact_publication_gap import replay as replay_gap
from diagnostics.gazebo_step_witness.report import load
from diagnostics.run_negative_contact_clock_witness import MISSING_TERMINAL,assess_task_timing,capture_task,file_hash
from diagnostics.run_render_adapter_probe import RENDER_VARS
from diagnostics.run_release_waveform_study import collect_once,replay
from diagnostics.gazebo_step_witness.smoke import SDK
from diagnostics.sdk_cpu_partition import Monitor,RASTER,TerminalLog,bound_owner,expected,installed_partition,partition
from run_pad_qualification import Session,registry,runner,runtime_identity
from panda_manipulation import bounded_obstacle_qualification as bounded,execution_profiles as profiles,regression_scene
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import ownership_scope,PauseSignals,visibility_proof
from panda_manipulation.resumable_experiment import atomic,digest,read
from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY,ORDERED_ACQUISITION_EXIT,ORDERED_EXIT,exit_runtime
from panda_manipulation.start_scene_admission import paired_admission_errors

CPU_CASES=('baseline','split')
SINGLE_POLICY='single_pad_contact_clock_witness_v1'
MONOTONIC_SINGLE_POLICY='single_pad_contact_clock_monotonic_v1'
FORMAL_FIXED_POLICY='single_formal_fixed_contact_clock_witness_v1'
FORMAL_FIXED_SCENE='fixed.nominal.01'


def reference_refusal(path,*,formal_fixed=False):
    if formal_fixed:
        from run_pad_formal_regression import NormalSession
    store=(NormalSession if formal_fixed else Session)(path)
    p=store.plan['body'];plan=store.base['body']
    if formal_fixed:
        if (store.state,plan['family'],plan['mode'])!=('HALTED','fixed','cohort'):
            raise ValueError('fixed witness requires a sealed halted formal fixed cohort')
        store.verify_evidence()
    elif store.state!='COMPLETED' or (plan['family'],plan['mode'])!=('obstacle','qualification'):
        raise ValueError('reference must be a sealed completed pad obstacle qualification, including unsuccessful slots')
    failures=[r for r in store.rows['tasks'] if r['backend']=='python' and r['status']=='RECORDED'
              and r['verdict']['integrity_verified'] is True and r['verdict']['passed'] is False]
    if len(failures)!=1:raise ValueError('exactly one sealed Python failure is required to select the witness layout')
    row=failures[0]
    if formal_fixed and (row['scene_id'],row['case_id'])!=(FORMAL_FIXED_SCENE,FORMAL_FIXED_SCENE+'.python'):
        raise ValueError('fixed witness is limited to the first nominal scene')
    result=store.root/row['attempts'][-1]['directory']/'result.json'
    sha=file_hash(result)
    if row['verdict']['evidence_files_sha256'].get('result.json')!=sha:
        raise ValueError('sealed refusal result is changed')
    capture=read(result);analysis=replay_gap(capture)
    if not analysis['bracket_contacts_bilateral'] or capture['strict_shutdown_verified'] is not True:
        raise ValueError('reference does not establish a bilateral no-dispatch refusal and clean exit')
    ref=dict(source_commit=p['source_commit'],case_id=row['case_id'],scene_id=row['scene_id'],
             result_sha256=sha,analysis=analysis)
    if formal_fixed:
        if analysis['stage']!='cartesian_place_descent_stage_2_of_6' or not analysis['publication_gap_already_over_limit']:
            raise ValueError('expected a publication-side refusal before descent stage two')
        ref.update(directory=str(store.root),session_plan_id=store.plan['plan_id'],
                   head_event_id=store.summary()['head_event_id'])
    return p['runtime'],ref


def task_argv(scene,out,snapshot,runtime):
    cmd=regression_scene.command('python',scene,out,snapshot,sys.executable)
    cmd=profiles.command(cmd,'python',profiles.FULL_RESET)
    cmd+=['--placement-goal-xy',*map(str,registry.parent.PLACEMENT_XY)]
    return registry.task_command(cmd,'python',runtime=runtime)+regression_scene.pacing_args(runtime)


def source_argv(out,scene,runtime):
    return [sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(out/'source'),
            '--regression-scene',scene,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf',
            '--acquisition-plan-file',str(out/'acquisition_plan.json')]+regression_scene.pacing_args(runtime)


def _expected_witness_runtime(reference_runtime,source_commit,*,formal_fixed=False):
    expected=dict(reference_runtime,source_commit=source_commit)
    if formal_fixed:
        exit_record=exit_runtime(reference_runtime)
        if not exit_record or exit_record['policy']!=ORDERED_EXIT:
            raise ValueError('fixed refusal must bind the previous single-bridge exit policy')
        # The only runtime delta acts after SDK Stop, outside the measured task.
        expected[EXIT_RUNTIME_KEY]=dict(exit_record,policy=ORDERED_ACQUISITION_EXIT)
    return expected


def witness_runtime(reference_runtime,clock,*,single_monotonic,formal_fixed=False):
    pacing=regression_scene.pacing_profile(reference_runtime)
    if (pacing is not None or formal_fixed) and not single_monotonic:
        raise ValueError('paced reference requires one passive monotonic witness')
    expected=_expected_witness_runtime(reference_runtime,reference_runtime['source_commit'],formal_fixed=formal_fixed)
    opts=dict(bridge_exit=ORDERED_ACQUISITION_EXIT) if formal_fixed else {}
    runtime=runtime_identity(clock,pacing=pacing,**opts)
    if runtime['dirty'] or runtime!=dict(expected,source_commit=runtime['source_commit']):
        raise ValueError('same installed model, binaries, controller, sensor and pacing required; commit witness source first')
    return runtime


def matched_native_exposure(streams):
    names=('world_step','gazebo_contact_receipt')
    all_lanes=[s[n] for s in streams for n in names]
    lo=max(10_000_000_000,*(min(s) for s in all_lanes));hi=min(max(s) for s in all_lanes)
    if hi-lo<30_000_000_000:raise ValueError('less than 30 seconds of matched simulated exposure')
    results=[]
    for lanes in streams:
        coincident=0;world_long=0;contact_long=0;maximum=0;intervals=0
        for a in range(lo,hi,1_000_000):
            b=a+1_000_000;values=[]
            for name in names:
                first,last=lanes[name].get(a),lanes[name].get(b)
                if first is None or last is None or last[0]!=first[0]+1:
                    raise ValueError('missing exact adjacent step in matched native exposure')
                values.append(last[1]-first[1])
            w,c=values;world_long+=w>50_000_000;contact_long+=c>50_000_000
            coincident+=w>50_000_000 and c>50_000_000
            maximum=max(maximum,w);intervals+=1
        results.append(dict(intervals=intervals,world_steps_over_50ms=world_long,contact_gaps_over_50ms=contact_long,
                            coincident_over_50ms=coincident,max_world_step_ms=maximum/1e6))
    return dict(begin_sim_ns=lo,end_sim_ns=hi,profiles=results)


def comparison_verdict(exposure,cases,admission_errors):
    baseline,split=exposure['profiles']
    if admission_errors or any(c['task']['integrity_errors'] for c in cases):return 'inconclusive_capture_not_comparable'
    if baseline['coincident_over_50ms']<5:return 'inconclusive_insufficient_baseline_stalls'
    if 2*split['coincident_over_50ms']<=baseline['coincident_over_50ms'] and cases[1]['task']['physical_success']:
        return 'split_associated_with_fewer_stalls_in_this_pair'
    return 'preregistered_reduction_with_physical_completion_not_observed'


def pair_report(out,reports,starts,streams):
    errors=paired_admission_errors(*starts)
    ids=[read(out/name/'python/result.json')['pipeline_result'].get('selected_grasp_candidate_id') for name in CPU_CASES]
    if not ids[0] or ids[0]!=ids[1]:errors.append('selected grasp branch differs')
    try:exposure=matched_native_exposure(streams)
    except ValueError as error:
        exposure=None;errors.append(str(error))
    outcome=comparison_verdict(exposure,reports,errors) if exposure else 'inconclusive_unmatched_simulation_exposure'
    return dict(conclusion=outcome,cases=[dict(case=name,physical_success=r['task']['physical_success'],
        failure_reason=r['task']['reason'],trace_sha256=r['trace_sha256']) for name,r in zip(CPU_CASES,reports,strict=True)],
        exposure=exposure,comparison_errors=errors,formal_slots=0)


def sealed_supervision(out,name):
    receipt=read(out/(name+'-supervision.json'));cleanup=receipt['cleanup']
    if (receipt['cancelled'] is not False or cleanup['forced'] is not False or cleanup['remaining']
            or cleanup['visibility_error'] is not None or receipt['producer_result_present'] is not True
            or not (out/(name+'.log')).is_file() or not (out/name/'result.json').is_file()):
        raise ValueError('unproven collector exit: '+name)
    return receipt


def verify_affinity(affinity,layout,split,sdk,task,terminal):
    if affinity['sdk']!=sdk or affinity['layout']!=layout or affinity['split'] is not split:
        raise ValueError('affinity readback belongs to a different SDK or case')
    samples=affinity['observations'];snapshots=affinity['snapshots']
    clocks=[s['monotonic_ns'] for s in samples]
    if (len(clocks)<2 or type(clocks[0]) is not int or clocks[0]<=0
            or any(type(b) is not int or a>=b for a,b in zip(clocks,clocks[1:]))
            or set(snapshots)!={s['sha256'] for s in samples}):
        raise ValueError('invalid affinity observation history')
    for sha,rows in snapshots.items():
        tids=[r['tid'] for r in rows]
        if (sha!=digest(rows) or tids!=sorted(set(tids)) or sdk['pid'] not in tids
                or rows!=expected(rows,layout,split)):
            raise ValueError('affinity snapshot digest, identity or masks differ')
    if (any(s['threads']!=len(snapshots[s['sha256']]) for s in samples)
            or affinity['first']!=snapshots[samples[0]['sha256']]
            or affinity['last']!=snapshots[samples[-1]['sha256']]):
        raise ValueError('affinity observation does not match its snapshot')
    issued=[e['sent_monotonic_s'] for e in task['arm_action_deadline_events'] if e.get('transport_attempted')]
    end=affinity['terminal']
    fields=('task_sha256','task_state','physical_state','log_end_offset')
    if (not issued or not clocks[0]/1e9<=min(issued)<=max(issued)<=clocks[-1]/1e9
            or not terminal or any(end[k]!=terminal[k] for k in fields)
            or end['task_sha256']!=digest(task) or end['observed_monotonic_ns']<clocks[-1]):
        raise ValueError('affinity observations do not bracket issued commands and owned terminal')


def replay_case(directory,name,runtime,snapshot,*,layout=None,monotonic_diagnostic):
    report=read(directory/'diagnostic.json')
    receipt=sealed_supervision(directory,'python')
    sdk_registration=read(directory/'sdk-registration.json');sdk=sdk_registration['sdk']
    raster=read(directory/'raster-workers.json')
    if (sdk_registration['registered_by_service'] is not True or raster['sdk']!=sdk
            or raster['environment']!=['LP_NUM_THREADS=8'] or raster['worker_profile']!=bounded.EIGHT
            or len(raster['actual_names'])!=8 or set(raster['actual_names'])!=RASTER
            or report['worker_profile']!=bounded.EIGHT or report['observed_llvmpipe_workers']!=8
            or report['formal_slots']!=0):
        raise ValueError('SDK registration or renderer evidence differs: '+name)
    result=read(directory/'python/result.json');task=result.get('pipeline_result') or {}
    identity=result['selected_sensor_runtime']['observed_sdk']['identity']
    if any(identity[k]!=sdk[k] for k in ('pid','start_ticks')):
        raise ValueError('capture and witness SDK identities differ: '+name)
    if layout is not None:
        verify_affinity(report['sdk_affinity'],layout,name=='split',sdk,task,
                        TerminalLog(directory/'python/trial_001.log').observe())
    elif 'sdk_affinity' in report:
        raise ValueError('a single witness cannot inherit affinity evidence')
    trace=directory/'sdk-steps.csv'
    if file_hash(trace)!=report['trace_sha256']:raise ValueError('native trace hash differs: '+name)
    lanes,summary=load(trace,sdk['pid'],monotonic_diagnostic=monotonic_diagnostic)
    row,start=replay(directory/'python','python',bounded.QUINTIC_RELEASE,runtime,snapshot,receipt,
                     worker_profile=bounded.EIGHT,fixed_pad_diagnostic=True,pad_qualification=True)
    conclusion,clock,windows=assess_task_timing(lanes,result,row,monotonic_trace=monotonic_diagnostic)
    if (row!=report['task'] or summary!=report['raw_trace'] or
            (row['integrity_errors'] and (layout is not None or conclusion!=MISSING_TERMINAL))):
        raise ValueError('task replay or native trace summary differs: '+name)
    if windows!=report['accepted'] or clock!=report['comparison'] or report['conclusion']!=conclusion:
        raise ValueError('held windows or refusal differ from original replay: '+name)
    return report,start,lanes


def verify_split_resume(out,baseline,snapshot):
    resumed=read(out/'resume-split.json')
    when=resumed['resumed_monotonic_ns']
    expected_resume=dict(policy='resume_only_unstarted_split_v1',plan_sha256=file_hash(out/'plan.json'),
        baseline_diagnostic_sha256=file_hash(out/'baseline/diagnostic.json'),
        baseline_trace_sha256=baseline['trace_sha256'],snapshot_id=snapshot['snapshot_id'],
        resumed_monotonic_ns=when,formal_slots=0,baseline_rerun=False)
    # A resume may cross WSL boots; only compare monotonic clocks within a case.
    if resumed!=expected_resume or type(when) is not int or when<=0:
        raise ValueError('split-only resume does not bind the sealed baseline and acquisition')


def replay_witness_source(out,plan):
    runtime=plan['runtime']
    acquisition=read(out/'acquisition_plan.json');source,=[r for r in acquisition['body']['sources']
                                                          if r['scene_id']==plan['reference']['scene_id']]
    receipt=sealed_supervision(out,'source')
    grade=runner.old.grade_source_capture(out/'source',source,runtime['source_commit'],runtime,
        acquisition_plan=acquisition,return_code=receipt['return_code'],acquisition_protocol=registry)
    if not grade['passed'] or grade!=read(out/'source-readback.json'):
        raise ValueError('source evidence does not replay')
    return load_snapshot(out/'source/snapshot.json')


def replay_single(out):
    plan=read(out/'plan.json')
    formal_fixed=plan['policy']==FORMAL_FIXED_POLICY
    monotonic=plan['policy'] in (MONOTONIC_SINGLE_POLICY,FORMAL_FIXED_POLICY)
    if (plan['policy'] not in (SINGLE_POLICY,MONOTONIC_SINGLE_POLICY,FORMAL_FIXED_POLICY) or plan['formal_slots']!=0
            or plan['retries']!=0 or 'layout' in plan or 'tasks' in plan or not plan.get('task')):
        raise ValueError('not a sealed single witness')
    if formal_fixed:
        root=(ROOT/'artifacts/runs').resolve()
        directory=Path(plan['reference']['directory']).resolve(strict=True)
        if not directory.is_relative_to(root) or directory==root:
            raise ValueError('fixed reference must remain in the private runs directory')
        plugin=Path(plan['plugin']).resolve(strict=True)
        if (not plugin.is_relative_to(root) or plugin.name!='libpanda_step_witness.so'
                or file_hash(plugin)!=plan['plugin_sha256']):
            raise ValueError('sealed fixed witness plugin differs')
        old,reference=reference_refusal(directory,formal_fixed=True)
        if reference!=plan['reference'] or plan['runtime']!=_expected_witness_runtime(
                old,plan['runtime']['source_commit'],formal_fixed=True) or plan['runtime']['dirty']:
            raise ValueError('sealed fixed reference or runtime differs')
        a=read(out/'acquisition_plan.json')
        if a!=registry.plan(plan['runtime']['source_commit'],'fixed','qualification',a['body']['run_id']):
            raise ValueError('fixed witness acquisition plan differs')
    if formal_fixed or regression_scene.pacing_profile(plan['runtime']) is not None:
        scene=plan['reference']['scene_id']
        if (not monotonic or plan['acquire']!=source_argv(out,scene,plan['runtime'])
                or plan['task']!=task_argv(scene,out/'probe/python',out/'source/snapshot.json',plan['runtime'])):
            raise ValueError('paced witness acquisition or task command differs')
    snapshot=replay_witness_source(out,plan)
    report,_,_=replay_case(out/'probe','probe',plan['runtime'],snapshot,
                           monotonic_diagnostic=monotonic)
    return report


def replay_cpu_comparison(out):
    plan=read(out/'plan.json');layout=plan['layout'];runtime=plan['runtime']
    groups={c:set(group) for group in layout['siblings'] for c in group}
    if (plan['policy']!='paired_pad_full_load_sdk_affinity_v1' or plan['order']!=list(CPU_CASES)
            or plan['formal_slots']!=0 or plan['retries']!=0 or set(plan['tasks'])!=set(CPU_CASES)
            or layout!=partition(layout['allowed'],groups.__getitem__)):
        raise ValueError('not the sealed CPU comparison protocol')
    snapshot=replay_witness_source(out,plan)
    reports,starts,streams=zip(*(replay_case(out/name,name,runtime,snapshot,layout=layout,monotonic_diagnostic=True)
                                 for name in CPU_CASES),strict=True)
    summary=pair_report(out,reports,starts,streams)
    if (out/'resume-split.json').is_file():
        verify_split_resume(out,reports[0],snapshot)
        summary['baseline_rerun']=False
    if summary!=read(out/'paired-diagnostic.json'):
        raise ValueError('replayed CPU comparison differs from sealed summary')
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reference',type=Path)
    p.add_argument('--plugin',type=Path)
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--output-dir',type=Path)
    capture=p.add_mutually_exclusive_group()
    capture.add_argument('--cpu-comparison',action='store_true',help='one paired full-load SDK affinity comparison')
    capture.add_argument('--single-monotonic',action='store_true',
                         help='one passive native witness using only monotonic clocks for native intervals')
    capture.add_argument('--formal-fixed-gap',action='store_true',
                         help='one passive monotonic witness anchored to the sealed formal fixed descent refusal')
    readback=p.add_mutually_exclusive_group()
    readback.add_argument('--replay-cpu-comparison',type=Path,metavar='DIR',help='read-only replay of a sealed CPU pair')
    readback.add_argument('--replay-single',type=Path,metavar='DIR',help='read-only replay of a sealed single witness')
    a=p.parse_args()
    capture_options=(a.reference,a.plugin,a.controller_clock_profile,a.output_dir)
    if a.replay_cpu_comparison is not None or a.replay_single is not None:
        if any(capture_options) or a.cpu_comparison or a.single_monotonic or a.formal_fixed_gap:
            p.error('replay cannot be combined with capture options')
        if a.replay_single is not None:
            report=replay_single(a.replay_single.resolve(strict=True))
            print(json.dumps(report,indent=2),flush=True)
            return int(bool(report['task']['integrity_errors']))
        report=replay_cpu_comparison(a.replay_cpu_comparison.resolve(strict=True))
        print(json.dumps(report,indent=2),flush=True)
        return int(bool(report['comparison_errors']))
    if not all(capture_options):p.error('capture requires --reference, --plugin, --controller-clock-profile and --output-dir')
    out=a.output_dir.resolve();plugin=a.plugin.resolve(strict=True);root=ROOT/'artifacts/runs'
    if (out==root or out.exists() or not all(q.is_relative_to(root) for q in (out,plugin,a.reference.resolve()))
            or plugin.name!='libpanda_step_witness.so'):
        raise ValueError('use private reference, compiled witness and fresh output under artifacts/runs')
    monotonic=a.single_monotonic or a.formal_fixed_gap
    old,reference=reference_refusal(a.reference,formal_fixed=a.formal_fixed_gap)
    runtime=witness_runtime(old,a.controller_clock_profile,single_monotonic=monotonic,formal_fixed=a.formal_fixed_gap)
    if any(key in os.environ for key in RENDER_VARS):raise ValueError('no inherited render overrides in the diagnostic')
    acquisition=registry.plan(runtime['source_commit'],'fixed' if a.formal_fixed_gap else 'obstacle','qualification',uuid.uuid4().hex)
    scene=reference['scene_id'];source,=[r for r in acquisition['body']['sources'] if r['scene_id']==scene]
    snapshot=out/'source/snapshot.json'
    acquire=source_argv(out,scene,runtime)
    cases=CPU_CASES if a.cpu_comparison else ('probe',)
    commands={case:task_argv(scene,out/case/'python',snapshot,runtime) for case in cases}
    layout=installed_partition() if a.cpu_comparison else None
    plan=dict(policy='paired_pad_full_load_sdk_affinity_v1' if layout else FORMAL_FIXED_POLICY if a.formal_fixed_gap else
              MONOTONIC_SINGLE_POLICY if a.single_monotonic else SINGLE_POLICY,
              formal_slots=0,retries=0,reference=reference,runtime=runtime,plugin=str(plugin),
              plugin_sha256=file_hash(plugin),acquire=acquire)
    if layout:plan.update(tasks=commands,order=list(cases),layout=layout)
    else:plan['task']=commands['probe']
    out.mkdir(parents=True,exist_ok=False)
    atomic(out/'plan.json',plan);atomic(out/'acquisition_plan.json',acquisition)
    tag=digest(plan)
    with (root/'normal_release_family.lock').open('a+') as lock,ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        def stop():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
        receipt=collect_once(out,'source',acquire,tag,stop)
        grade=runner.old.grade_source_capture(snapshot.parent,source,runtime['source_commit'],runtime,
            acquisition_plan=acquisition,return_code=receipt['return_code'],acquisition_protocol=registry)
        atomic(out/'source-readback.json',grade)
        if not grade['passed']:raise ValueError('diagnostic RGB-D acquisition did not verify')
        observed_snapshot=load_snapshot(snapshot);reports=[];starts=[];streams=[]
        executable=SDK.resolve(strict=True)
        for name in cases:
            monitor=Monitor(layout,split=name=='split',owner=lambda ident:bound_owner(ident,tag,executable)) if layout else None
            case,start,timing=capture_task(out/name,commands[name],observed_snapshot,runtime,plugin,plan['plugin_sha256'],
                    tag,stop,bounded.EIGHT,pad_qualification=True,sdk_monitor=monitor,
                    monotonic_trace=bool(layout) or monotonic)
            reports.append(case);starts.append(start);streams.append(timing)
    if not layout:return int(bool(reports[0]['task']['integrity_errors']))
    if any(case['conclusion']==MISSING_TERMINAL for case in reports):
        raise ValueError('affinity comparison lacks a complete task terminal; individual diagnostics retained')
    report=pair_report(out,reports,starts,streams)
    atomic(out/'paired-diagnostic.json',report)
    print(report['conclusion'],report['exposure'],report['comparison_errors'],flush=True)
    return int(bool(report['comparison_errors'] or any(r['task']['integrity_errors'] for r in reports)))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED:',error,file=sys.stderr);raise SystemExit(2)
