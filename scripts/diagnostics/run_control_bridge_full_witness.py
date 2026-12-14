#!/usr/bin/env python3
"""One fixed full-graph diagnostic with a late attach to the control bridge only."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import sys
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]

from diagnostics.run_pad_contact_clock_witness import sealed_supervision,source_argv,task_argv
from diagnostics.run_pad_sensor_wait_capture import source_grade
from diagnostics.run_release_waveform_study import collect_once,replay
from panda_manipulation import bounded_obstacle_qualification as bounded,regression_scene
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import TAG,PauseSignals,ownership_scope,visibility_proof
from panda_manipulation.resumable_experiment import atomic,digest,read
from owned_gazebo_attach import finish_control_bridge_witness
from run_pad_qualification import Session,registry,runtime_identity

PRIVATE=ROOT/'artifacts/runs'
SCENE='fixed.nominal.01'
POLICY='fixed_full_graph_control_bridge_teardown_v1'


def commands(out,runtime):
    snapshot=out/'source/snapshot.json'
    return source_argv(out,SCENE,runtime),task_argv(SCENE,out/'python',snapshot,runtime)


def validate(out,plan):
    acquire,task=commands(out,plan['runtime'])
    if (out.parent!=PRIVATE or plan['policy']!=POLICY or plan['scene']!=SCENE
            or plan['formal_slots']!=0 or plan['retries']!=0
            or plan['acquire']!=acquire or plan['task']!=task
            or ('ordered_exit' in plan and plan['ordered_exit'] is not True)
            or regression_scene.pacing_profile(plan['runtime'])!=regression_scene.PACED_055):
        raise ValueError('private bridge witness plan differs')
    return digest(plan)


def owned(path):
    out=path.parent
    plan=read(path)
    if path.name!='plan.json' or os.environ.get(TAG)!=validate(out,plan):
        raise ValueError('bridge attach requires its matching supervisor')
    if not read(out/'source-readback.json')['passed']:
        raise ValueError('fresh RGB-D source was not verified')
    import run_shared_hand_python_smoke
    sys.argv=plan['task'][1:]
    ordered=plan.get('ordered_exit',False)
    return run_shared_hand_python_smoke.main(attach_control_bridge=not ordered,ordered_control_bridge=ordered)


def failed_reference(root):
    store=Session(root)
    if store.state!='HALTED' or store.base['body']['family']!='fixed':
        raise ValueError('use the sealed halted fixed qualification')
    store.verify_evidence()
    row=store.row('tasks',SCENE+'.python')
    if row['status']!='RECORDED' or row['verdict']['passed']:
        raise ValueError('fixed Python slot must retain its original failure')
    result=store.root/row['attempts'][-1]['directory']/'result.json'
    v=read(result)
    if (digest_file(result)!=row['verdict']['evidence_files_sha256']['result.json']
            or v['physical_row']['final_state']!='SUCCESS' or v['strict_shutdown_verified']):
        raise ValueError('reference physical terminal or shutdown binding differs')
    log=result.with_name('trial_001.log')
    if not any('process has died' in line and 'exit code -11' in line and '-r __node:=gazebo_bridge ' in line
               for line in log.read_text().splitlines()):
        raise ValueError('reference lacks its native control bridge SIGSEGV')
    return store.plan['body']['runtime'],dict(result_sha256=digest_file(result),log_sha256=digest_file(log),
                                              plan_id=store.plan['plan_id'],head_event_id=store.summary()['head_event_id'])


def digest_file(path):
    from hashlib import sha256
    return sha256(path.read_bytes()).hexdigest()


def summarize(out,plan):
    validate(out,plan)
    if source_grade(out,plan,sealed_supervision(out,'source'))!=read(out/'source-readback.json'):
        raise ValueError('RGB-D source replay differs')
    task=out/'python'
    result=read(task/'result.json')
    ordered=plan.get('ordered_exit',False)
    if result['debugger_observer_interference'] is not (not ordered) or result.get('ordered_bridge_exit_diagnostic',False) is not ordered:
        raise ValueError('bridge diagnostic is missing its observer marker')
    report,_=replay(task,'python',bounded.QUINTIC_RELEASE,plan['runtime'],
                    load_snapshot(out/'source/snapshot.json'),sealed_supervision(out,'python'),
                    worker_profile=bounded.EIGHT,fixed_pad_diagnostic=True,pad_qualification=True)
    cleanup=read(task/'cleanup.json')
    log=(task/'trial_001.log').read_text()
    if ordered:
        from python_execution_lifecycle import replay_ordered_bridge
        witness=cleanup['ordered_control_bridge']
        valid=replay_ordered_bridge(witness,log,cleanup['gazebo_stop_service'])
        if read(task/'shutdown_health.json')['ordered_bridge_exit_verified'] is not valid:
            raise ValueError('ordered bridge health differs on replay')
        status='ordered_bridge_exit_verified' if valid else 'ordered_bridge_exit_not_proved'
    else:
        witness=cleanup['control_bridge_witness']
        raw=finish_control_bridge_witness((None,task/'control_bridge_gdb.log',dict(witness)),log)
        if raw!=witness:
            raise ValueError('archived GDB and native launch terminals differ')
        terminals=witness['launch_bridge_terminal']
        terminal=terminals[0] if len(terminals)==1 else ''
        if witness['armed'] and witness['signal_seen'] and witness['stack_present'] and 'exit code -11' in terminal:
            status='bridge_sigsegv_stack_retained'
        elif witness['armed'] and witness['bridge_gdb_exit']==['0'] and 'finished cleanly' in terminal:
            status='bridge_exited_normally_under_witness'
        else:
            status='bridge_stack_or_debugger_exit_unproven'
    return dict(policy=POLICY,bridge_conclusion=status,formal_slots=0,
                physical_success=result['physical_row']['final_state']=='SUCCESS',
                home_verified=(result['physical_row'].get('home_feedback') or {}).get('final_state')=='SUCCESS',
                strict_shutdown=result['strict_shutdown_verified'],integrity_errors=report['integrity_errors'],
                witness=witness)


def main():
    if len(sys.argv)==3 and sys.argv[1]=='--owned-task':
        return owned(Path(sys.argv[2]).resolve(strict=True))
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--reference',type=Path)
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--verify',action='store_true')
    p.add_argument('--ordered-exit',action='store_true')
    a=p.parse_args()
    out=a.output_dir.resolve()
    if out.parent!=PRIVATE:raise ValueError('output must be a direct private runs child')
    if a.verify:
        if a.reference or a.controller_clock_profile or a.ordered_exit:raise ValueError('verify only uses the sealed plan')
        report=summarize(out,read(out/'plan.json'))
        if report!=read(out/'result.json'):raise ValueError('bridge report does not replay')
    else:
        if not a.reference or not a.controller_clock_profile or out.exists():
            raise ValueError('use a fresh directory and the original reference and clock')
        previous,receipt=failed_reference(a.reference.resolve(strict=True))
        runtime=runtime_identity(a.controller_clock_profile,pacing=regression_scene.pacing_profile(previous))
        if runtime['dirty'] or runtime!=dict(previous,source_commit=runtime['source_commit']):
            raise ValueError('bridge witness requires the exact installed reference runtime')
        acquisition=registry.plan(runtime['source_commit'],'fixed','qualification',uuid.uuid4().hex)
        acquire,task=commands(out,runtime)
        plan=dict(policy=POLICY,scene=SCENE,runtime=runtime,reference=receipt,
                  acquisition_sha256=digest(acquisition),acquire=acquire,task=task,retries=0,formal_slots=0)
        if a.ordered_exit:plan['ordered_exit']=True
        tag=validate(out,plan)
        with (PRIVATE/'normal_release_family.lock').open('a+') as lease, ownership_scope(visibility_proof()),PauseSignals() as signals:
            fcntl.flock(lease,fcntl.LOCK_EX|fcntl.LOCK_NB)
            out.mkdir()
            atomic(out/'plan.json',plan);atomic(out/'acquisition_plan.json',acquisition)
            def pause():
                if signals.mode:return dict(mode='cancel',reason=signals.reason)
            source=collect_once(out,'source',acquire,tag,pause)
            atomic(out/'source-readback.json',source_grade(out,plan,source))
            collect_once(out,'python',[sys.executable,str(Path(__file__).resolve()),'--owned-task',str(out/'plan.json')],tag,pause)
        report=summarize(out,plan)
        atomic(out/'result.json',report)
    print(json.dumps(report,indent=2))
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError,IndexError) as error:
        print('REFUSED:',error,file=sys.stderr);raise SystemExit(2)
