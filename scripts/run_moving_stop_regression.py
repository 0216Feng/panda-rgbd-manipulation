"""Prospective moving-arm stop qualification and 20 formal slots; never a pick success."""
import argparse
from copy import deepcopy
import fcntl
from functools import partial
from hashlib import sha256
from pathlib import Path
import re
import sys
import uuid

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'scripts/diagnostics'),str(ROOT/'src/panda_manipulation')]
import run_resumable_random_regression as runner
import run_prospective_scene_suite as prospective
import run_scene_handoff_qualification as sync
import run_postplan_hold_obstacle as obstacle
from run_paired_arm_stop import task_command,require
from run_arm_motion_cancel_smoke import verify_capture
from panda_manipulation import execution_profiles as profiles, moving_stop_regression as protocol, resumable_experiment as flow
from panda_manipulation.native_arm_cancel import capture_errors
from panda_manipulation.start_scene_admission import replay_readback,paired_admission_errors
from panda_manipulation import bounded_obstacle_qualification as bounded
from panda_manipulation import qualified_python_success as success_path, regression_scene
from panda_manipulation.rgbd_bridge_partition import EXIT_OPTION,ORDERED_EXIT_POLICIES,exit_args,exit_runtime
from run_bounded_hand_obstacle import EightWorkerSession as ObstacleEightSession,runtime_identity as worker_runtime

POLICY='prospective_moving_arm_stop_session_v1'


def ref_ok(ref):
    return (isinstance(ref,dict) and set(ref)=={'directory','plan_id','head_event_id'} and
            Path(ref['directory']).is_absolute() and all(re.fullmatch('[0-9a-f]{64}',ref[k])
                for k in ('plan_id','head_event_id')))


def plan(commit,mode,run_id,runtime,*,obstacle_ref=None,qualification=None,directory=None,
         acquisition_protocol=protocol,session_policy=POLICY,formal_admission=None):
    registered = success_path.runtime_policy(runtime)
    if (regression_scene.world_options(runtime)['pacing'] or exit_runtime(runtime)
            or registered) and acquisition_protocol is not protocol.pad:
        raise ValueError('pacing and ordered exit require the registered flat-pad stop protocol')
    require(runtime['source_commit']==commit and runtime['dirty']=='','unsuitable source identity')
    require((mode=='qualification' and obstacle_ref is None and qualification is None) or
            (mode=='cohort' and ref_ok(obstacle_ref) and ref_ok(qualification) and obstacle_ref!=qualification),
            'formal stop dispatch requires both distinct, same-source qualification references')
    require((acquisition_protocol is protocol)==(bounded.RUNTIME_KEY not in runtime),'stop worker runtime differs from protocol')
    if acquisition_protocol is not protocol:
        frozen=runtime[bounded.RUNTIME_KEY]
        require(frozen==bounded.runtime_record(frozen['profile_path'],frozen['clock'],frozen['hand'],frozen['bridge']),
                'eight-worker stop runtime declaration differs')
    if acquisition_protocol is protocol.pad:
        require(all(isinstance(runtime.get(k),str) and re.fullmatch('[0-9a-f]{64}',runtime[k])
                    for k in (bounded.PAD_MODEL_KEY,bounded.PAD_SPAWN_KEY)),
                'pad stop requires both frozen planning and Gazebo models')
    extra={}
    if acquisition_protocol is protocol.pad and mode=='cohort':
        from panda_manipulation.pad_release_admission import validate
        refs=validate(formal_admission,runtime)
        require(qualification==refs['stop'] and obstacle_ref==refs['obstacle'],
                'formal stop prerequisites differ from the all-family admission')
        extra['formal_admission']=deepcopy(formal_admission)
    elif formal_admission is not None:
        raise ValueError('formal pad admission cannot alter another stop protocol')
    return protocol.envelope(dict(policy=session_policy,spec=dict(flow.SPEC,policy=session_policy),
        acquisition_plan=acquisition_protocol.plan(commit,mode,run_id),
        source_commit=commit,runtime=deepcopy(runtime),execution_profile=profiles.FULL_RESET,qualification=deepcopy(qualification),
        obstacle_qualification=deepcopy(obstacle_ref),directory=directory,stable_acceptance_completed=False,**extra),'plan_id')


class Session(flow.Session):
    policy=POLICY
    cohort_protocol=protocol
    gate_key='stop_limits_met'

    @classmethod
    def validate(cls,value):
        b=value['body'];s=b['acquisition_plan']['body']
        require(plan(b['source_commit'],s['mode'],s['run_id'],b['runtime'],obstacle_ref=b['obstacle_qualification'],
                     qualification=b['qualification'],directory=b['directory'],
                     acquisition_protocol=cls.cohort_protocol,session_policy=cls.policy)==value,'stop session changed')

    def summary(self):
        value=super().summary()
        value['policy']=self.policy
        value['formal_stop_gate_passed']=value.pop('resumable_v2_gate_passed')
        return value


class EightWorkerStopSession(Session):
    policy='prospective_eight_worker_arm_stop_session_v1'
    cohort_protocol=protocol.eight


class PadStopSession(Session):
    policy='prospective_flat_pad_arm_stop_session_v1'
    cohort_protocol=protocol.pad

    def summary(self):
        value=super().summary()
        value['pad_stop_qualification_passed']=(self.state=='COMPLETED' and value['recorded_tasks']==2
                                               and all(b['successes']==1 for b in value['backends'].values()))
        value['formal_slots']=0
        return value


def qualified(path,commit,runtime,profile=profiles.FULL_RESET,*,session_type=Session):
    return prospective.qualification_reference(path,commit,runtime,profile,'stop',session_type=session_type,adapter_type=Adapter)


def obstacle_reference(path,commit,runtime,*,session_type=Session):
    candidate=obstacle.Session if session_type is Session else ObstacleEightSession
    return sync.qualification_reference(Path(path),commit,runtime,profiles.FULL_RESET,'obstacle',session_type=candidate)


class Adapter(prospective.Adapter):
    def __init__(self,store):
        super().__init__(store)
        self.completed_gate='DEVELOPMENT_PASS_V2' if store.base['body']['mode']=='qualification' else 'PASS_V2'

    def qualification_reference(self,path,commit,runtime,profile):
        return qualified(path,commit,runtime,profile,session_type=type(self.store))

    def current_identity(self,store,signals=None):
        if store.cohort_protocol in (protocol.eight,protocol.pad):
            runtime=store.plan['body']['runtime']
            profile=Path(runtime[bounded.RUNTIME_KEY]['profile_path'])
            identify=worker_runtime
            options={}
            if store.cohort_protocol is protocol.pad:
                from run_pad_qualification import runtime_identity as identify
                options.update(regression_scene.world_options(runtime))
                options['bridge_exit']=(exit_runtime(runtime) or {}).get('policy')
                options['python_success_path']=success_path.runtime_policy(runtime)
            return runner.current_identity(store,signals,runtime_identity=partial(identify,profile,**options))
        return super().current_identity(store,signals)

    @staticmethod
    def collector_argv(store,group,row,output):
        if group=='sources':return runner.command(store,group,row,output)
        cmd=task_command(row['backend'],output,runner.source_dir(store,row['scene_id'])/'snapshot.json',row['scene_id'])
        if store.cohort_protocol in (protocol.eight,protocol.pad):
            clock=store.plan['body']['runtime'][bounded.RUNTIME_KEY]['profile_path']
            if row['backend']=='native':
                cmd[cmd.index('--gripper-execution-policy')+1]=bounded.HAND_POLICY
                cmd+=['--controller-clock-profile',clock,'--separate-rgbd-bridge',
                      '--hand-release-waveform','quintic_release_v1','--sdk-render-worker-profile','llvmpipe_workers_8']
            else:cmd+=['--eight-worker-profile-clock',clock]
        if store.cohort_protocol is protocol.pad:
            model=store.plan['body']['runtime'][bounded.PAD_MODEL_KEY]
            cmd+=(['--peer-flat-pad-urdf-sha256',model,'--verify-workcell-fk'] if row['backend']=='native' else
                  ['--stop-pad-urdf-sha256',model])
        runtime=store.plan['body']['runtime']
        return cmd+regression_scene.world_args(runtime)+exit_args(runtime)

    @staticmethod
    def receipt(store,group,row):
        slot=row['scene_id'] if group=='sources' else row['case_id']
        return store.root/'command_receipts'/f"{group}-{slot}-{row['attempts'][-1]['attempt']:03d}.json"

    def command(self,store,group,row,output):
        argv=self.collector_argv(store,group,row,output)
        flow.atomic(self.receipt(store,group,row),dict(argv=argv,plan_id=store.plan['plan_id'],cwd=str(ROOT)))
        return argv

    def sidecars(self,store,group,row,output):
        path=self.receipt(store,group,row)
        return (path,) if path.is_file() else ()

    def grade(self,store,group,row,output,code):
        task=group=='tasks';failure=dict(passed=False,integrity_verified=False)
        if task:failure['controller_failure']=False
        try:
            bond=flow.read(self.receipt(store,group,row))
            require(bond==dict(argv=self.collector_argv(store,group,row,output),plan_id=store.plan['plan_id'],cwd=str(ROOT)),
                    'stop child command binding differs')
            slot=row['case_id'] if task else row['scene_id']
            n=row['attempts'][-1]['attempt']
            s=flow.read(store.root/'supervision'/f'{group}-{slot}-{n:03d}.json')
            require(s['return_code']==code and s['producer_result_present'] and not s['cancelled']
                    and s['cleanup']==dict(actions=[],forced=False,remaining=[],visibility_error=None),
                    'collector not completely supervised')
            body=store.plan['body'];commit=body['source_commit'];runtime=body['runtime']
            if not task:
                return runner.old.grade_source_capture(output,row,commit,runtime,acquisition_plan=store.base,
                    return_code=code,acquisition_protocol=store.cohort_protocol)
            cfg=flow.read(output/'experiment_config.json');r=flow.read(output/'result.json')
            runner.old.reader.verify_source(flow.read(output/'source_manifest.json'),cfg,commit)
            require(cfg['regression_scene']['scene_id']==row['scene_id'],'capture scene differs')
            options=regression_scene.world_options(runtime)
            require(regression_scene.bound_target_pose_profile(cfg['regression_scene'])==options['target_pose'],
                    'stop target pose acquisition differs from the frozen runtime')
            if options['target_pose'] is not None:
                _,expected_scene=regression_scene.prepare_world(runner.old.reader.WORLD.read_bytes(),row['scene_id'],**options)
                require(cfg['regression_scene']==expected_scene,'stop target pose scene binding differs')
            snap=runner.old.load_snapshot(runner.source_dir(store,row['scene_id'])/'snapshot.json')
            require(cfg['controlled_target_snapshot']==snap and
                    sha256((output/'world.sdf').read_bytes()).hexdigest()==snap['body']['world_sha256'],'different visual input or world')
            sensor=r['selected_sensor_runtime']
            require(sensor['verified'] is True and sensor['files_unchanged'] is True and not sensor['errors'] and
                    cfg['selected_sensor_runtime_before']==sensor['frozen_runtime']==runtime['selected_sensor_runtime'],
                    'SDK selection/readback differs')
            native=row['backend']=='native'
            from python_execution_lifecycle import verify_frozen_bridge_exit, verify_qualified_success_path
            cleanup=flow.read(output/'cleanup.json');health=flow.read(output/'shutdown_health.json')
            raw_log=(output/('launch_raw.log' if native else 'trial_001.log')).read_text()
            verify_frozen_bridge_exit(runtime,cfg,cleanup,health,raw_log)
            if cfg.get('serial_controller_load_policy') is not None:
                from panda_manipulation.controller_start import verify_configured_serial_start
                verify_configured_serial_start(raw_log,cfg)
            t=r['native_result' if native else 'pipeline_result'];p=r['physical_validation' if native else 'physical_row']
            verify_qualified_success_path(output,cfg,t,p,cleanup,health,raw_log,policy=None)
            stop=r['independent_stop_feedback' if native else 'independent_arm_stop']
            if t.get('controller_stop_unconfirmed') is True or any(e.get('stop_unconfirmed') for e in t.get('arm_action_deadline_events',[])):
                failure['controller_failure']=True
            errors=capture_errors(t,stop,p) if native else verify_capture(t,stop,p,cfg)
            model_record={}
            if store.cohort_protocol in (protocol.eight,protocol.pad):
                text=(output/('launch.log' if native else 'trial_001.log')).read_text()
                terminal=(output/'launch_raw.log').read_text() if native else text
                errors+=bounded.replay_runtime(row['backend'],cfg,t,r,text.splitlines(),runtime[bounded.RUNTIME_KEY],
                    release_waveform=bounded.QUINTIC_RELEASE,worker_profile=bounded.EIGHT,stop_probe=True)
                errors+=bounded.replay_terminal(row['backend'],t,terminal.splitlines())
            if store.cohort_protocol is protocol.pad:
                from panda_manipulation.admission_model import verify_terminal
                from panda_manipulation.finger_contact_geometry import FLAT,require_pad_stop,verify_pad_spawn
                model=runtime[bounded.PAD_MODEL_KEY]
                spawn=runtime[bounded.PAD_SPAWN_KEY]
                require_pad_stop(snap,model,scene=row['scene_id'],guarded=True)
                field='peer_flat_pad_urdf_sha256' if native else 'stop_pad_urdf_sha256'
                require(cfg[field]==model and cfg['finger_contact_profile']==FLAT and cfg['verify_workcell_fk'] is True
                    and t['start_scene_admission']['robot_description_sha256']==model
                    and (native or t[field]==model and t['finger_contact_profile']==FLAT),
                    'stop controller did not use the frozen pad model')
                verify_pad_spawn(text.splitlines(),spawn)
                require(verify_terminal(t,output/'world.sdf',FLAT)==r['fk_replay'],
                    'stop measured FK does not replay with the same pad model')
                model_record=dict(robot_description_sha256=model,gazebo_robot_description_sha256=spawn)
            require(not errors,'owned stop readback: '+str(errors))
            require(code==0 and r['final_state']=='SUCCESS' and stop['final_state']=='SUCCESS' and
                    t['final_state']==p['final_state']=='FAILED' and not failure['controller_failure'] and
                    r['task_failure_promoted'] is False and r['formal_fault_acceptance_completed'] is False,
                    'canceled task or strict stop terminal differs')
            require((r['shutdown_health_verified'] if native else p['lifecycle']['strict_shutdown_verified']) is True,
                    'capture shutdown not verified')
            from panda_manipulation.arm_stop_clock import POLICY as STOP_CLOCK_POLICY
            aligned=stop.get('clock_alignment')==dict(policy=STOP_CLOCK_POLICY,error=None)
            require(native or aligned or isinstance(stop.get('clock_entry'),dict),'fresh clock evidence required')
            if bounded.PAD_STOP_CLOCK_KEY in runtime:
                require(runtime[bounded.PAD_STOP_CLOCK_KEY]==cfg.get('stop_clock_alignment_policy')==STOP_CLOCK_POLICY
                        and aligned,'frozen arm-stop observed clock policy not proven')
            admitted=t['start_scene_admission'];replay_readback(admitted)
            require(admitted['world_sha256']==snap['body']['world_sha256'],'admission world differs')
            one,two=[v for v in store.rows['tasks'] if v['scene_id']==row['scene_id']]
            if row['case_id']==two['case_id']:
                require(one['status']=='RECORDED' and one['verdict']['passed'],'first paired stop did not pass')
                other=flow.read(store.root/one['attempts'][-1]['directory']/'result.json')
                ot=other['native_result' if one['backend']=='native' else 'pipeline_result']
                require(not paired_admission_errors(ot['start_scene_admission'],admitted),'paired initial state differs')
            return dict(passed=True,integrity_verified=True,controller_failure=False,task_state='FAILED',physics_state='FAILED',
                        stop_state='SUCCESS',samples=len(stop['samples']),observation_s=stop['elapsed_s'],
                        result_sha256=sha256((output/'result.json').read_bytes()).hexdigest(),errors=[],**model_record)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,IndexError) as exc:
            return dict(failure,errors=[str(exc)])


def main(*,session_type=Session):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',required=True,type=Path)
    p.add_argument('--mode',choices=('qualification','cohort'))
    p.add_argument('--qualification-dir',type=Path);p.add_argument('--obstacle-qualification-dir',type=Path)
    if session_type in (EightWorkerStopSession,PadStopSession):p.add_argument('--controller-clock-profile',type=Path)
    if session_type is PadStopSession:
        p.add_argument('--simulation-pacing-profile',choices=[regression_scene.PACED_055])
        p.add_argument('--target-pose-acquisition-profile',choices=[regression_scene.TARGET_POSE_100_HZ])
        p.add_argument(EXIT_OPTION,choices=ORDERED_EXIT_POLICIES)
        p.add_argument(success_path.OPTION,choices=(success_path.POLICY,))
    p.add_argument('--execute',action='store_true');p.add_argument('--resume',action='store_true')
    p.add_argument('--acknowledge-interruption')
    opts=p.add_mutually_exclusive_group();opts.add_argument('--status',action='store_true');opts.add_argument('--pause',action='store_true')
    opts.add_argument('--verify-qualification',action='store_true')
    a=p.parse_args();root=a.output_dir.resolve()
    require(root.parent==ROOT/'artifacts/runs','choose an ignored private session directory')
    require(not a.acknowledge_interruption or a.resume and a.execute,'acknowledgement requires resume execution')
    pacing=getattr(a,'simulation_pacing_profile',None)
    target_pose=getattr(a,'target_pose_acquisition_profile',None)
    bridge_exit=getattr(a,'control_bridge_exit_policy',None)
    python_success_path=getattr(a,'qualified_python_success_path',None)
    if a.verify_qualification:
        require(not (a.mode or a.qualification_dir or a.obstacle_qualification_dir or a.execute or a.resume
                     or getattr(a,'controller_clock_profile',None) or pacing or target_pose or bridge_exit or python_success_path),
                'verification takes just a sealed output directory')
        store=session_type(root);b=store.plan['body']
        print(protocol.canonical(qualified(root,b['source_commit'],b['runtime'],session_type=session_type)))
        return 0
    existing=a.resume or a.status or a.pause
    if existing:
        require(not (a.mode or a.qualification_dir or a.obstacle_qualification_dir or
                    getattr(a,'controller_clock_profile',None) or pacing or target_pose
                    or bridge_exit or python_success_path),'cannot replace frozen plan')
        store=session_type(root)
        if a.status or a.pause:
            require(not a.execute and not a.resume,'status and pause never dispatch')
            if a.pause:store.request_pause('boundary','user requested moving-stop boundary pause')
            print(protocol.canonical(store.summary()));return 0
        require(a.execute,'resume requires execution')
    else:
        require(a.mode and not root.exists(),'new mode and empty output required')
        require(bool(a.qualification_dir)==bool(a.obstacle_qualification_dir)==(a.mode=='cohort'),'both prior qualifications required')
        # Regrade the prerequisites before the formal plan is ever written.
        if session_type in (EightWorkerStopSession,PadStopSession):
            require(a.controller_clock_profile is not None,'eight-worker stop declaration requires its clock profile')
            identify=worker_runtime
            if session_type is PadStopSession:
                require(a.mode=='qualification','formal pad stop is not open yet')
                from run_pad_qualification import runtime_identity as identify
                identify=partial(identify,pacing=pacing,target_pose=target_pose,bridge_exit=bridge_exit,
                                 python_success_path=python_success_path)
            runtime=identify(a.controller_clock_profile)
        else:runtime=runner.old.runtime_identity()
        commit=runtime['source_commit']
        require(runtime['dirty']=='','commit the candidate first')
        q=qualified(a.qualification_dir,commit,runtime,session_type=session_type) if a.qualification_dir else None
        o=obstacle_reference(a.obstacle_qualification_dir,commit,runtime,session_type=session_type) if a.obstacle_qualification_dir else None
        frozen=plan(commit,a.mode,uuid.uuid4().hex,runtime,obstacle_ref=o,qualification=q,
                    acquisition_protocol=session_type.cohort_protocol,session_policy=session_type.policy)
        store=session_type.create(root,frozen)
        if not a.execute:print(protocol.canonical(store.summary()));return 0
    body=store.plan['body']
    with (ROOT/'artifacts/runs/normal_release_family.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        o=body['obstacle_qualification']
        if o:require(obstacle_reference(o['directory'],body['source_commit'],body['runtime'],
                                        session_type=session_type)==o,'obstacle qualification changed')
        rc=runner.run(store,resume=a.resume,acknowledge=a.acknowledge_interruption,adapter=Adapter(store))
    print(protocol.canonical(store.summary()));return rc


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as exc:print('REFUSED:',exc,file=sys.stderr);raise SystemExit(2)
