#!/usr/bin/env python3
"""One negative-Y executor witness. No retries or qualification credit."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import sys
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]

from diagnostics.run_pad_contact_clock_witness import file_hash,sealed_supervision,source_argv,task_argv
from diagnostics.run_pad_sensor_wait_capture import source_grade
from diagnostics.run_release_waveform_study import collect_once,replay
from panda_manipulation import bounded_obstacle_qualification as bounded,regression_scene
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import PauseSignals,TAG,ownership_scope,visibility_proof
from panda_manipulation.hand_effort_runtime import EXECUTOR_TRACE_CAPACITY,HELD_WINDOW_STAGE,HELD_WINDOW_WITNESS
from panda_manipulation.held_dispatch import TAIL_BATCH_JUMP,validate_tail_batch_fault
from panda_manipulation.resumable_experiment import atomic,digest,read
from panda_manipulation.rgbd_bridge_partition import ORDERED_ACQUISITION_EXIT
from run_pad_qualification import Session,registry,runtime_identity

RUNS=ROOT/'artifacts/runs'
SCENE='obstacle.negative_y_barrier.01'
CASE=SCENE+'.python'
POLICY='negative_y_descent_4_executor_study_v1'
TAIL_LABEL='Subscription:/held_contact_tail'


def require(condition,message):
    if not condition:raise ValueError(message)


def witness_faults(row):
    items=row.get('tail_faults',[])+row.get('send',{}).get('tail_faults',[])
    faults={x['revision']:x for x in items if x['reason']==TAIL_BATCH_JUMP and x['native_cut_ns']>=row['began_ns']}
    for item in faults.values():validate_tail_batch_fault(item)
    return list(faults.values())


def analyze(task):
    trace=task['held_executor_timing']
    require(trace['policy']==HELD_WINDOW_WITNESS and trace['capacity']==EXECUTOR_TRACE_CAPACITY,
            'unexpected executor trace policy')
    windows=[a for a in task['arm_timing_events'] if a['step']==HELD_WINDOW_STAGE and a.get('late_held_dispatch')]
    if not windows:
        require(trace['window'] is None and not trace['spans'],'trace was armed outside the designated stage')
        return dict(conclusion='stage_unreached',matched=[])
    require(len(windows)==1,'duplicate held window')
    event=windows[0];row=event['late_held_dispatch']
    require(trace['window']==dict(began_ns=row['began_ns'],ended_ns=row['ended_ns']),'executor window differs')
    labels=trace['labels'];spans=trace['spans'];previous=row['began_ns']
    require(len(labels)<=128 and len(labels)==len(set(labels)) and len(spans)<=EXECUTOR_TRACE_CAPACITY,
            'executor inventory exceeds its bounds')
    for s in spans:
        require(len(s)==6 and all(type(x) is int for x in s),'malformed executor span')
        hold,kind,wait,start,end,cpu=s
        require(hold==1 and 0<=kind<len(labels) and previous<=wait<=start<=min(end,row['ended_ns'])
                and 0<=cpu<=end-start,'executor span escapes its window')
        previous=end
    gc_spans=[];detail_index=-1;incomplete=False
    for d in trace['tactile_details']:
        index=d['span_index']
        require(type(index) is int and detail_index<index<len(spans),'overlapping GC detail')
        _,_,_,start,end,_=spans[index]
        cycles=d['gc'];last=start
        require(len(cycles)<=8 and type(d['gc_incomplete']) is bool,'invalid GC detail')
        for generation,a,b in cycles:
            require(all(type(i) is int for i in (generation,a,b)) and generation in (0,1,2) and
                    last<=a<=b<=end,'GC cycle escapes its handler')
            gc_spans.append((generation,a,b));last=b
        incomplete|=d['gc_incomplete']
        detail_index=index
    evidence=[]
    faults=witness_faults(row)
    for fault in faults:
        w=fault.get('batch_witness')
        if not w:continue
        a,b=w['previous'],w['current']
        first,last=a['delivered_ns'],b['delivered_ns']
        if not row['began_ns']<=first<last<=row['ended_ns']:continue
        if trace['dropped'] or trace['tactile_dropped'] or incomplete:continue
        if not all(any(labels[k]==TAIL_LABEL and s<=t<=e for _,k,_,s,e,_ in spans) for t in (first,last)):
            continue
        span=last-first
        wall=b['rmw']['callback_wall_ns']-a['rmw']['callback_wall_ns']
        metadata=[(a['rmw'][key],b['rmw'][key]) for key in
                  ('publication_sequence_number','source_timestamp','received_timestamp')]
        if (abs(wall-span)>500_000 or not all(x is not None and y is not None and x<y for x,y in metadata)
                or metadata[0][1]-metadata[0][0]!=b['batch']-a['batch']):continue
        def overlap(x,y):return max(0,min(last,y)-max(first,x))
        selection=sum(overlap(q,s) for _,_,q,s,_,_ in spans)
        work={}
        for _,k,_,s,t,_ in spans:
            n=overlap(s,t)
            if n:work[labels[k]]=work.get(labels[k],0)+n
        evidence.append(dict(revision=fault['revision'],application_batches=[a['batch'],b['batch']],
            rmw_sequences=list(metadata[0]),publication_gap_ns=metadata[1][1]-metadata[1][0],
            middleware_receipt_gap_ns=metadata[2][1]-metadata[2][0],callback_gap_ns=span,
            executor_selection_ns=selection,handler_ns=work,unobserved_ns=span-selection-sum(work.values()),
            observed_long_handler_gc_ns=sum(overlap(s,t) for _,s,t in gc_spans)))
    return dict(conclusion=('matched_callback_interval' if evidence else
                           'jump_without_complete_witness' if faults else 'no_matching_jump'),
                matched=evidence,recorded_spans=len(spans),dispatched=event['controller_commanded'])


def reference(path):
    store=Session(path)
    require(store.state=='HALTED' and store.base['body']['family']=='obstacle','expected halted obstacle reference')
    store.verify_evidence()
    row=store.row('tasks',CASE)
    capture=store.root/row['attempts'][-1]['directory']/'result.json'
    sha=file_hash(capture)
    require(row['status']=='RECORDED' and row['verdict']['passed'] is False and
            row['verdict']['evidence_files_sha256']['result.json']==sha,'reference verdict or hash differs')
    event,=[r for r in read(capture)['pipeline_result']['arm_timing_events'] if r['step']==HELD_WINDOW_STAGE]
    require(event['controller_commanded'] is False and witness_faults(event['late_held_dispatch']),
            'reference does not contain the registered pre-dispatch jump')
    return store.plan['body']['runtime'],dict(directory=str(path),capture_sha256=sha,
            plan_id=store.plan['plan_id'],head_event_id=store.summary()['head_event_id'])


def commands(out,runtime):
    return source_argv(out,SCENE,runtime),task_argv(SCENE,out/'python',out/'source/snapshot.json',runtime)


def owned(plan_path):
    p=read(plan_path)
    require(plan_path.parent.parent==RUNS and plan_path.name=='plan.json' and p['policy']==POLICY and
            p['formal_slots']==p['retries']==0 and os.environ.get(TAG)==digest(p) and
            commands(plan_path.parent,p['runtime'])==(p['source'],p['task']) and
            read(plan_path.parent/'source-readback.json')['passed'] is True,'owned diagnostic plan differs')
    import run_shared_hand_python_smoke
    sys.argv=p['task'][1:]
    return run_shared_hand_python_smoke.main(held_executor_witness=True)


def summarize(out,plan):
    require(source_grade(out,plan,sealed_supervision(out,'source'))==read(out/'source-readback.json'),
            'source replay differs')
    result=read(out/'python/result.json')
    config=read(out/'python/experiment_config.json')
    require(config.get('held_executor_witness') is True,'capture lacks the registered observer')
    grade,_=replay(out/'python','python',bounded.QUINTIC_RELEASE,plan['runtime'],
        load_snapshot(out/'source/snapshot.json'),sealed_supervision(out,'python'),
        worker_profile=bounded.EIGHT,fixed_pad_diagnostic=True,pad_qualification=True)
    return dict(policy=POLICY,formal_slots=0,trace=analyze(result['pipeline_result']),
                strict_shutdown=result['strict_shutdown_verified'],task=grade)


def main():
    if len(sys.argv)==3 and sys.argv[1]=='--owned-task':
        return owned(Path(sys.argv[2]).resolve(strict=True))
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--reference',type=Path)
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--verify',action='store_true')
    a=p.parse_args();out=a.output_dir.resolve()
    require(out.parent==RUNS,'use a direct child of the private runs directory')
    if a.verify:
        require(not (a.reference or a.controller_clock_profile),'verify only uses the sealed run')
        p=read(out/'plan.json')
        require(p['policy']==POLICY and p['formal_slots']==p['retries']==0 and
                commands(out,p['runtime'])==(p['source'],p['task']),'diagnostic plan differs')
        r=Path(p['reference']['directory']).resolve(strict=True)
        require(r.parent==RUNS,'reference left the private runs directory')
        old,ref=reference(r)
        require(ref==p['reference'] and p['runtime']==dict(old,source_commit=p['runtime']['source_commit']),
                'sealed reference or installed runtime differs')
        report=summarize(out,p)
        require(report==read(out/'result.json'),'diagnostic replay differs')
    else:
        require(a.reference and a.controller_clock_profile and not out.exists(),'fresh capture and reference required')
        r=a.reference.resolve(strict=True)
        require(r.parent==RUNS,'use the sealed private qualification reference')
        old,ref=reference(r)
        runtime=runtime_identity(a.controller_clock_profile,pacing=regression_scene.pacing_profile(old),
                                 bridge_exit=ORDERED_ACQUISITION_EXIT)
        require(runtime==dict(old,source_commit=runtime['source_commit']) and not runtime['dirty'],
                'installed runtime differs from the original refusal')
        acquisition=registry.plan(runtime['source_commit'],'obstacle','qualification',uuid.uuid4().hex)
        source,task=commands(out,runtime)
        p=dict(policy=POLICY,scene=SCENE,runtime=runtime,reference=ref,acquisition_sha256=digest(acquisition),
               source=source,task=task,formal_slots=0,retries=0)
        tag=digest(p)
        with (RUNS/'normal_release_family.lock').open('a+') as lock,ownership_scope(visibility_proof()),PauseSignals() as signals:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            out.mkdir()
            atomic(out/'plan.json',p);atomic(out/'acquisition_plan.json',acquisition)
            def pause():
                if signals.mode:return dict(mode='cancel',reason=signals.reason)
            s=collect_once(out,'source',source,tag,pause)
            atomic(out/'source-readback.json',source_grade(out,p,s))
            collect_once(out,'python',[sys.executable,str(Path(__file__).resolve()),'--owned-task',str(out/'plan.json')],tag,pause)
        report=summarize(out,p)
        atomic(out/'result.json',report)
    print(json.dumps({k:v for k,v in report.items() if k!='task'}|dict(
        physical=report['task']['physical_success'],integrity=report['task']['integrity_errors'])),flush=True)
    return int(bool(report['task']['integrity_errors']))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED:',error,file=sys.stderr)
        raise SystemExit(2)
