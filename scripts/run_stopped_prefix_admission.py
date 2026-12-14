"""One fresh RGB-D input, sequential stock/effort start checks; never dispatch the prefix."""
import argparse
from pathlib import Path
import sys
import uuid

from run_center_pad_pair import ROOT,SCENE,atomic,grade_source_capture,invoke,protocol,read,runtime_identity,sha,task_command
from audit_ranked_pregrasp_pair import audit
from panda_manipulation.stopped_prefix_probe import load,readback


def command(root,case,fixture,digest,*,pick_seed=False,clock_profile=None,tight_connection=False):
    args=task_command(root/case,select_reference=True)
    args[args.index('--controlled-target-snapshot-file')+1]=str(root/'input/snapshot.json')
    if case=='effort':args[args.index('--gripper-execution-policy')+1]='shared_hand_effort_execution_v2'
    elif case!='stock':raise ValueError('unknown comparison case')
    return args+['--center-pad-case','centered','--private-bounded-joint-clearance-screen',
                 '--stopped-prefix-file',str(fixture),'--stopped-prefix-sha256',digest]+(
                     ['--stopped-prefix-pick-seed'] if pick_seed else [])+(
                     ['--controller-clock-profile',str(clock_profile)] if clock_profile else [])+(
                     ['--stopped-prefix-tight-connection'] if tight_connection else [])


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('output-dir','fixture'):p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--fixture-sha256',required=True);p.add_argument('--execute',action='store_true')
    p.add_argument('--pick-seed',action='store_true',help='one live collision-checked IK query using the recorded open grasp as initial guess')
    p.add_argument('--clock-profile',type=Path,help='use the same hash-verified private SDK controller clock overlay in both worlds')
    p.add_argument('--tight-connection',action='store_true',help='narrow the pregrasp joint goal inside its original tolerance')
    a=p.parse_args(argv);root=a.output_dir.resolve();file=a.fixture.resolve()
    if root.exists() or not all(f.is_relative_to(ROOT/'artifacts/runs') for f in (file,root)):p.error('new local run required')
    clock=None;profile=a.clock_profile.resolve() if a.clock_profile else None
    if profile:
        import controller_clock_diagnostic
        clock=controller_clock_diagnostic.freeze(profile)
    if a.tight_connection and not a.pick_seed:p.error('--tight-connection requires --pick-seed')
    fixture=load(file,a.fixture_sha256);cmd={k:command(root,k,file,a.fixture_sha256,pick_seed=a.pick_seed,clock_profile=profile,tight_connection=a.tight_connection)
                                           for k in ('stock','effort')}
    if not a.execute:print(protocol.canonical(cmd));return 0
    rt=runtime_identity();commit=rt['source_commit']
    if rt['dirty']:raise ValueError('clean committed source required')
    root.mkdir()
    atomic(root/'plan.json',dict(commands=cmd,runtime=rt,fixture_sha256=a.fixture_sha256,
         effort_requires_stock_admission=True,controller_clock_sha256=clock['sha256'] if clock else None,
         qualification=False,prefix_dispatch=False))
    plan=protocol.plan(commit,'obstacle','qualification',uuid.uuid4().hex)
    atomic(root/'acquisition_plan.json',plan)
    source=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(root/'input'),'--regression-scene',SCENE,
            '--sensor-implementation','serialized','--sensor-binding','absolute_sdf','--acquisition-plan-file',str(root/'acquisition_plan.json')]
    print('Acquiring fresh center snapshot',flush=True)
    code=invoke(source,root/'source.log')
    (root/'source.exit').write_text(str(code)+'\n')
    v=grade_source_capture(root/'input',dict(scene_id=SCENE),commit,rt,acquisition_plan=plan,acquisition_protocol=protocol,return_code=code)
    atomic(root/'source_grade.json',v)
    states=dict(stock='UNRUN',effort='UNRUN')
    atomic(root/'status.json',states)
    if not v['passed']:return 1
    for k in cmd:
        if runtime_identity()!=rt:raise ValueError('runtime changed')
        folder=root/k;folder.mkdir();print('Fresh admission-only world:',k,flush=True)
        code=invoke(cmd[k],folder/'ranked.log');(folder/'ranked.exit').write_text(str(code)+'\n')
        report=audit(folder,commit,SCENE,ranked_only=True,input_dir=root/'input')
        capture=folder/'ranked';result=read(capture/'result.json');task=result['pipeline_result']
        cfg=read(capture/'experiment_config.json')
        if not (code==1 and result['final_state']=='FAILED' and result['strict_shutdown_verified'] and
                cfg['stopped_prefix_sha256']==task['stopped_prefix_sha256']==a.fixture_sha256
                and cfg['center_pad_case']==task['center_pad_case']=='centered'
                and cfg['gripper_execution_policy']==task['gripper_execution_policy']==cmd[k][cmd[k].index('--gripper-execution-policy')+1]):
            raise ValueError('invalid diagnostic terminal/config')
        g=readback(task,fixture,a.fixture_sha256)
        if clock:
            maps=result['selected_sensor_runtime']['observed_sdk']['diagnostic_maps']
            if (not result['selected_sensor_runtime']['verified'] or maps['sha256']!=clock['sha256']
                    or maps['mapped_paths']!=[clock['library']] or cfg['controller_clock_diagnostic']!=clock):
                raise ValueError('requested controller clock not mapped by the owned SDK')
            g['mapped_clock_sha256']=maps['sha256']
        if task.get('shared_hand_stop_unconfirmed') or any(e.get('stop_unconfirmed') for e in task['arm_action_deadline_events']):
            raise ValueError('unconfirmed stop; no further slots')
        row=dict(**g,physical_state=result['final_state'],snapshot_id=report['snapshot_id'],result_sha256=sha(capture/'result.json'))
        atomic(folder/'grade.json',row);states[k]='ADMITTED_WITHOUT_DISPATCH' if g['admitted'] else 'REFUSED'
        require_seed=bool(task.get('stopped_prefix_seeded'))
        if require_seed!=a.pick_seed or bool(task.get('stopped_prefix_tight_connection'))!=a.tight_connection:
            raise ValueError('runtime seed/connection policy differs')
        atomic(root/(k+'_status.json'),states);print(protocol.canonical(row),flush=True)
        if not g['admitted']:
            atomic(root/'summary.json',states)
            return 1
    atomic(root/'summary.json',states)
    return 0


if __name__=='__main__':raise SystemExit(main())
