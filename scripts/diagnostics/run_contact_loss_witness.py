"""One fresh physical diagnostic per named failure and revision, never a replacement or qualification trial."""
import argparse
from contextlib import ExitStack
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"scripts"),str(ROOT/"src/panda_manipulation")]
from panda_manipulation import execution_profiles as profiles, regression_scene as scenes
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import ownership_scope, run_collector, visibility_proof
from panda_manipulation.goal_scene_regression import PLACEMENT_XY
from panda_manipulation.joint_refusal import readback_errors
from panda_manipulation.postplan_hold import CONTACT_REFUSAL, hold_errors
from panda_manipulation.settled_obstacle_qualification import held_registry
from panda_manipulation.resumable_experiment import atomic, read

CASES={
    'negative-contact':('native','obstacle.negative_y_barrier.04','negative_y_loss_witness',
                        'Is an interval refusal observed, and which actual contact callback caused it?'),
    'negative-late-hold':('python','obstacle.negative_y_barrier.01','negative_late_hold_witness',
                         'Can held payload measurements and a new authoritative scene agree within 150 ms after final trajectory validation? Never dispatch transfer stage 2.'),
    'negative-held-dispatch':('python','obstacle.negative_y_barrier.01','negative_held_dispatch_witness',
                             'Do all checked loaded segments execute only with a consumed live hold seal and finish physical placement and home? Diagnostic only.'),
    'negative-compact-dispatch':('python','obstacle.negative_y_barrier.01','negative_compact_dispatch_witness',
                                'Can lossless compact held reads reduce transport pressure and finish checked physical transfer and placement? Unchanged thresholds; diagnostic only.'),
    'negative-lift-load':('python','obstacle.negative_y_barrier.01','negative_lift_load_witness',
                          'Does retained source-aligned lift data distinguish a persistent grasp rotation from a transient, and what contact differentials accompany it? No injected force.'),
    'negative-finger-hold':('python','obstacle.negative_y_barrier.01','negative_finger_hold_witness',
                           'Do post-lift finger velocity excursions have same-direction displacement in consecutive measured positions at fixed hand reference? No injected force.'),
    'negative-batched-tail':('python','obstacle.negative_y_barrier.01','negative_batched_tail_witness',
                             'Can an independent native contact subscriber deliver every original receipt in small batches in time to execute the complete checked pick? No thresholds changed.'),
    'negative-first-carry':('python','obstacle.negative_y_barrier.01','negative_first_carry_witness',
                             'At first physical transfer drift, did the aligned contact stream show foreign or unilateral contact, and what did the hand controller report?'),
    'negative-slow-carry':('python','obstacle.negative_y_barrier.01','negative_slow_carry_witness',
                            'Does 10% longer timing of all four unchanged carry sections reduce drift and complete physical placement within the original limits?'),
    'center-velocity':('python','obstacle.center_tall_barrier.02','center_velocity_witness',
                       'Is transfer 2 refused at final dispatch, and which measured velocity exceeds its bound?'),
    'positive-clock':('python','obstacle.positive_y_barrier.03','positive_clock_witness',
                      'Is descent 5 refused at handoff, and how far ahead is the joint header in nanoseconds?'),
    'positive-singleton':('python','obstacle.positive_y_barrier.07','positive_singleton_witness',
                          'Does a complete stationary pre-grasp response reach independent FK and clearance validation without sending an alignment command?')}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--execute",action="store_true")
    p.add_argument("--case",choices=CASES,default="negative-contact")
    p.add_argument("--observe-settling",action="store_true",help="separate center-only read-only 150 ms comparison")
    p.add_argument("--hand-pulse",action="store_true",help="separate Gazebo-only registered hand-axis pulse at payload settling")
    p.add_argument("--native-receipts",action="store_true",help="independent raw RMW/CDR witness for the registered pulse")
    p.add_argument("--fresh-entry",action="store_true",help="shadow-only stale first-read test; never dispatch after a replacement")
    p.add_argument('--controller-clock-profile',type=Path,
                   help='bind the existing private Gazebo clock overlay for the stock-speed carry diagnostic')
    p.add_argument('--held-gc-boundary',action='store_true',help='move cyclic collection outside checked held callbacks')
    p.add_argument('--matched-hand-effort',action='store_true',help='run both hand policies from one frozen RGB-D capture')
    p.add_argument('--split-rgbd-effort',action='store_true',help='repeat the bounded hand condition with isolated bulk RGB-D')
    a=p.parse_args()
    git=["git","-c",f"safe.directory={ROOT}","-C",str(ROOT)]
    if subprocess.check_output(git+["status","--porcelain"]):raise ValueError("commit the candidate first")
    commit=subprocess.check_output(git+["rev-parse","HEAD"],text=True).strip()
    backend,scene,prefix,question=CASES[a.case]
    if a.controller_clock_profile is not None:
        if a.case!='negative-first-carry':
            p.error('the clock overlay comparison keeps stock carry speed and stock hand policy')
        prefix+='-clock'
        question='Does the source-bound private clock overlay remove ambiguous producer timestamps during unchanged physical carry?'
    if a.held_gc_boundary:
        if a.controller_clock_profile is None:
            p.error('GC comparison requires the fixed stock-speed, stock-hand clock overlay')
        prefix+='-gc'
        question='Can checking evidence without in-callback cyclic collection finish the physical pick at unchanged deadlines, clock and motion?'
    if a.matched_hand_effort:
        if not (a.case=='negative-first-carry' and a.held_gc_boundary and a.controller_clock_profile):
            p.error('matched hand comparison requires the stock-rate private clock and GC boundary')
        prefix+='-hand-pair'
        question='At fixed clock, GC scheduling, stock carry rate and one RGB-D input, does the checked bounded hand policy finish the task?'
    if a.split_rgbd_effort:
        if not (a.case=='negative-first-carry' and a.held_gc_boundary and a.controller_clock_profile and not a.matched_hand_effort):
            p.error('the isolated bridge follow-up needs the original clock, GC boundary and bounded hand condition only')
        prefix+='-effort-split-rgbd'
        question='Does separating bulk RGB-D from the /clock and contact bridge preserve timely original contact evidence during bounded hand execution?'
    if any(os.environ.get(key) for key in ('PANDA_PASSIVE_JOINT_WINDOW','PANDA_NATIVE_PULSE_STREAM','PANDA_NATIVE_LIFT_STREAM','PANDA_NATIVE_FINGER_STREAM','PANDA_NATIVE_CARRY_STREAM')):
        raise ValueError('use the registered observer option')
    if a.native_receipts and not a.hand_pulse:raise ValueError('native receipts require --hand-pulse')
    if a.fresh_entry and not a.native_receipts:raise ValueError('fresh-entry diagnostic requires matching native pulse receipts')
    if a.observe_settling:
        if a.case!='center-velocity':raise ValueError('passive observation is registered only for center transfer 2')
        prefix='center_passive_window'
        question='After a finger-only moving refusal, is there a stationary interval with bilateral contact within 150 ms? A predispatch transient is secondary; without a transient an idle reference does not test recovery.'
    if a.hand_pulse:
        if a.observe_settling or a.case!='center-velocity':raise ValueError('hand pulse requires isolated center Python diagnostic')
        prefix='center_hand_pulse'
        question='After clearing the registered hand-axis pulse during payload settling, measure 150 ms of finger speed, target pose and bilateral contacts without new arm or hand actions. Not a transfer-2 refusal or a recovery authorization.'
        if a.native_receipts:
            prefix='center_native_pulse_receipts'
            question='Can an independent CDR reader identify both joint and contact publishers throughout the post-clear window, and does a new pose arrive after stationary feedback? No change to task motion.'
            if a.fresh_entry:
                prefix='center_fresh_entry_pulse'
                question='When only age invalidates the first preplanning read, can a later stationary measurement match the current owner/scene within 150 ms? Always preserve refusal after a replacement, even on match.'
    runs=ROOT/"artifacts/runs";out=runs/(prefix+"_"+commit[:10])
    source,task=out/"source",out/backend
    snap=source/"snapshot.json"
    cmd=scenes.command(backend,scene,task,snap,sys.executable)
    cmd=held_registry.task_command(profiles.command(cmd,backend,profiles.FULL_RESET)+
        ["--placement-goal-xy",*map(str,PLACEMENT_XY)],backend)
    exe=ROOT/"install/panda_manipulation_cpp/lib/panda_manipulation_cpp/mtc_manipulation_smoke"
    plan=dict(source_commit=commit,native_sha256=sha256(exe.read_bytes()).hexdigest(),scene=scene,formal_slots=0,
              question=question,
              source=[sys.executable,"scripts/capture_controlled_rgbd_snapshot.py","--output-dir",str(source),
                      "--regression-scene",scene,"--sensor-implementation","serialized","--sensor-binding","absolute_sdf"],
              outer_deadline_s=480)
    plan[backend]=cmd
    if a.controller_clock_profile is not None:
        from controller_clock_diagnostic import freeze as freeze_clock
        profile=a.controller_clock_profile.resolve(strict=True)
        plan['controller_clock']=freeze_clock(profile)
        plan[backend].extend(['--controller-clock-profile',str(profile)])
    if a.held_gc_boundary:
        plan[backend].append('--held-gc-boundary')
        plan['held_gc_boundary']='collect before each aperture; synchronous callbacks only; restore immediately'
    guarded_cases=('negative-held-dispatch','negative-lift-load','negative-compact-dispatch','negative-finger-hold',
                   'negative-batched-tail','negative-first-carry','negative-slow-carry')
    if a.case in (*guarded_cases,'negative-late-hold'):
        from ament_index_python.packages import get_package_prefix
        bridge=Path(get_package_prefix('ros_gz_bridge'))
        plan.update(held_reader_sha256=sha256((exe.parent/'held_state_reader').read_bytes()).hexdigest(),
                    bridge_sha256=sha256((bridge/'lib/ros_gz_bridge/parameter_bridge').read_bytes()).hexdigest(),
                    bridge_library_sha256=sha256((bridge/'lib/libros_gz_bridge.so').read_bytes()).hexdigest(),
                    window_ms=150,hold_only=a.case=='negative-late-hold')
        plan[backend].append('--diagnose-late-held-state' if a.case=='negative-late-hold' else '--enable-held-dispatch')
    if a.case in ('negative-compact-dispatch','negative-finger-hold','negative-batched-tail','negative-first-carry','negative-slow-carry'):
        plan[backend].append('--compact-held-read')
    if a.case in ('negative-batched-tail','negative-first-carry','negative-slow-carry'):
        plan[backend].append('--batched-held-tail')
    if a.case=='negative-slow-carry':
        plan[backend].append('--slow-checked-carry')
        plan.update(carry_time_scale=1.1,original_carry_limit_s=30.,contact_and_controller_settings_unchanged=True)
    if a.case=='negative-lift-load':
        from panda_manipulation.lift_load_witness import SPEC as lift_contract
        observer=exe.parent/'pulse_stream_witness'
        plan.update(observer_sha256=sha256(observer.read_bytes()).hexdigest(),lift_capture=lift_contract)
    if a.case=='negative-finger-hold':
        from panda_manipulation.finger_hold_witness import SPEC as finger_contract
        observer=exe.parent/'pulse_stream_witness'
        plan.update(observer_sha256=sha256(observer.read_bytes()).hexdigest(),finger_capture=finger_contract)
    if a.case in ('negative-first-carry','negative-slow-carry'):
        from panda_manipulation.first_carry_witness import SPEC as carry_contract
        observer=exe.parent/'pulse_stream_witness'
        plan.update(observer_sha256=sha256(observer.read_bytes()).hexdigest(),carry_capture=carry_contract)
    if a.fresh_entry:plan[backend].append('--fresh-handoff-entry')
    if a.hand_pulse:
        from panda_manipulation.settling_disturbance import HAND_PROFILE, spec
        plan[backend] += ['--settling-disturbance-profile',HAND_PROFILE]
        plan.update(pulse_spec=spec(HAND_PROFILE),window_ms=150,minimum_stable_sample_span_ms=10,
                    max_finger_m_s=.002,max_arm_rad_s=.02,require_excursion=True)
        if a.native_receipts:
            observer=exe.parent/'pulse_stream_witness'
            plan.update(observer_sha256=sha256(observer.read_bytes()).hexdigest(),capture_policy='pulse_native_cdr_v1')
    effort_task=out/'effort'
    if a.matched_hand_effort or a.split_rgbd_effort:
        from ament_index_python.packages import get_package_share_directory
        from panda_manipulation.hand_effort_sdk_probe import installed_inputs
        from panda_manipulation.held_grip_comparison import effort_command
        installed=installed_inputs(*[get_package_share_directory(name) for name in
                                    ('panda_manipulation','joint_trajectory_controller','control_toolbox')])
        plan.update(hand_effort_inputs=installed,max_total_effort_n=20.)
        if a.matched_hand_effort:
            plan.update(effort=effort_command(plan[backend],effort_task),paired_order=[backend,'effort'])
        else:
            from panda_manipulation.rgbd_bridge_partition import partition
            bridge_file=Path(get_package_share_directory('panda_manipulation'))/'config/gazebo_bridge.yaml'
            plan['rgbd_bridge_partition']=partition(bridge_file.read_bytes())[2]
            plan[backend]=effort_command(plan[backend],task)+['--separate-rgbd-bridge']
    if not a.execute:
        out.mkdir();atomic(out/"plan.json",plan);print(out);return 0
    if read(out/"plan.json")!=plan:raise ValueError("source, binary or declared command changed")
    old=runs/"formal_obstacle_72ae31e"
    with ExitStack() as stack:
        for path,flag in ((old/"writer.lock",fcntl.LOCK_SH),(runs/"normal_release_family.lock",fcntl.LOCK_EX)):
            f=stack.enter_context(path.open("r" if flag==fcntl.LOCK_SH else "a+"))
            fcntl.flock(f,flag|fcntl.LOCK_NB)
        if read(old/"status.json")["state"]!="HALTED":raise ValueError("unexpected predecessor state")
        tag=uuid.uuid4().hex;proof=visibility_proof()
        atomic(out/"start.json",dict(tag=tag,visibility=proof))
        stack.enter_context(ownership_scope(proof))
        name={'negative-lift-load':'lift','negative-finger-hold':'finger','negative-first-carry':'carry',
              'negative-slow-carry':'carry'}.get(a.case)
        trace_dir=(Path(stack.enter_context(TemporaryDirectory(prefix=f'panda-{name}-',dir='/tmp'))) if name else None)
        phases=[('source',source),(backend,task)]
        if a.matched_hand_effort:phases.append(('effort',effort_task))
        supervisors={}
        for step,folder in phases:
            trace_spool=trace_dir/f'{step}-{name}-native.jsonl' if trace_dir is not None and step!='source' else None
            if a.observe_settling and step==backend:os.environ['PANDA_PASSIVE_JOINT_WINDOW']='1'
            if a.hand_pulse and step==backend:os.environ['PANDA_PASSIVE_JOINT_WINDOW']='hand-pulse'
            if a.native_receipts and step==backend:os.environ['PANDA_NATIVE_PULSE_STREAM']=str(out/'native-stream.jsonl')
            if trace_spool is not None:os.environ[f'PANDA_NATIVE_{name.upper()}_STREAM']=str(trace_spool)
            start=time.monotonic()
            try:
                receipt=run_collector(plan[step],ROOT,folder,out/(step+".log"),tag,
                    lambda:dict(mode="cancel") if time.monotonic()-start>=plan["outer_deadline_s"] else None)
            finally:
                if trace_spool is not None and trace_spool.exists():
                    trace_output=(folder if step=='effort' else out)/f'{name}-native.jsonl'
                    with trace_spool.open('rb') as trace,trace_output.open('xb') as retained:
                        shutil.copyfileobj(trace,retained)
            atomic(out/(step+"-supervisor.json"),receipt)
            supervisors[step]=receipt
            if (not receipt["producer_result_present"] or receipt["cancelled"] or receipt["cleanup"]["actions"]
                    or receipt["cleanup"]["forced"] or receipt["cleanup"]["remaining"] or receipt["cleanup"]["visibility_error"]):
                raise ValueError("incomplete supervised "+step)
            if step=="source":
                if receipt["return_code"] or read(source/"result.json")["final_state"]!="SUCCESS":
                    raise ValueError("fresh source failed")
                snapshot=load_snapshot(snap)
                if snapshot["body"]["source_commit"]!=commit:raise ValueError("input revision differs")
            elif a.matched_hand_effort and not read(folder/'result.json')['strict_shutdown_verified']:
                raise ValueError('cannot compare physical outcomes without verified teardown: '+step)
        if a.matched_hand_effort:
            from panda_manipulation.held_grip_comparison import audit_pair
            report=audit_pair(task,effort_task,snapshot['snapshot_id'],plan['controller_clock']['sha256'])
            report['source_commit']=commit
            report['exit_codes']={member:supervisors[member]['return_code'] for member in (backend,'effort')}
            report['first_carry']={}
            from panda_manipulation.first_carry_witness import replay
            for member,folder,trace,policy in ((backend,task,out/'carry-native.jsonl','stock'),
                                                ('effort',effort_task,effort_task/'carry-native.jsonl','effort')):
                if 'cartesian_pre_place_transfer_stage_1_of_4' not in report[policy]['loaded_completed']:
                    report['first_carry'][policy]={'status':'NOT_REACHED'}
                    continue
                try:
                    summary,series=replay(trace,read(folder/'result.json')['pipeline_result'],folder/'world.sdf')
                    atomic(folder/'carry-series.json',series)
                    report['first_carry'][policy]=summary
                except (OSError, ValueError, KeyError, TypeError, IndexError, StopIteration, RuntimeError) as error:
                    report['first_carry'][policy]={'status':'UNVERIFIED','reason':str(error)}
            atomic(out/'diagnostic.json',report);print(json.dumps(report,allow_nan=False))
            return int(not report['replay_consistent'] or not any(report[p]['terminal']=='SUCCESS' for p in ('stock','effort')))
        result=read(task/"result.json")
        if backend=='python':
            t=result.get('pipeline_result') or {};errors=readback_errors(t)
            if a.case in guarded_cases:
                from panda_manipulation.held_dispatch import readback_errors as seal_errors
                errs=seal_errors(t);errors.extend(errs)
                rows=[(e['step'], e['late_held_dispatch']) for e in t.get('arm_timing_events',[]) if 'late_held_dispatch' in e]
                facts=[dict(step=step,observation=obs['status'],reason=obs.get('reason'),send_state=obs.get('send',{}).get('status'),
                            send_reason=obs.get('send',{}).get('reason'),
                            scene_delta=obs.get('scene_delta'),contact_count=obs.get('snapshot',{}).get('contact_count'),
                            last_joint_refusal=obs.get('last_joint_refusal'),reacquired=obs.get('restart') is not None,
                            contact_refusal=obs.get('contact_refusal'),
                            contact_tail_status=obs.get('contact_tail_status'),
                            tail_faults=obs.get('tail_faults'),
                            wire_reads=obs.get('wire_reads'),
                            gc_preparation=obs.get('gc_preparation'),
                            physical_translation_m=obs.get('attachment',{}).get('physical',{}).get('translation_m'),
                            physical_rotation_rad=obs.get('attachment',{}).get('physical',{}).get('rotation_rad'),
                            elapsed_ms=(obs['ended_ns']-obs['began_ns'])/1e6 if 'ended_ns' in obs else None) for step,obs in rows]
                report=dict(source_commit=commit,snapshot_id=snapshot['snapshot_id'],formal_slots=0,
                            observed=len(rows),authorized=sum(x['send_state']=='AUTHORIZED' for x in facts),steps=facts,
                            task_state=t.get('final_state'),reason=t.get('failure_reason'),physical=result.get('final_state'),
                            strict_shutdown=result.get('strict_shutdown_verified'),observer_errors=errors,
                            capture_errors=result.get('errors'),python_exit=receipt['return_code'],
                            result_sha256=sha256((task/'result.json').read_bytes()).hexdigest())
                if a.split_rgbd_effort:
                    from panda_manipulation.held_grip_comparison import EFFORT, read_member
                    report['bounded_hand']=read_member(task,snapshot['snapshot_id'],plan['controller_clock']['sha256'],EFFORT)
                    report['observed_rgbd_bridge_partition']=result.get('observed_rgbd_bridge_partition')
                if a.case=='negative-lift-load':
                    from panda_manipulation.lift_load_witness import replay
                    try:
                        lift,series=replay(out/'lift-native.jsonl',t,task/'world.sdf')
                        atomic(out/'lift-series.json',series)
                        report['lift']=lift
                    except (OSError, ValueError, KeyError, TypeError, IndexError, StopIteration, RuntimeError) as error:
                        errors.append('lift capture: '+str(error))
                if a.case=='negative-finger-hold':
                    from panda_manipulation.finger_hold_witness import replay
                    try:
                        finger,series=replay(out/'finger-native.jsonl',t)
                        atomic(out/'finger-excursions.json',series)
                        report['finger_hold']=finger
                    except (OSError, ValueError, KeyError, TypeError, IndexError, StopIteration, RuntimeError) as error:
                        errors.append('finger capture: '+str(error))
                if a.case in ('negative-first-carry','negative-slow-carry'):
                    from panda_manipulation.first_carry_witness import replay
                    try:
                        carry,series=replay(out/'carry-native.jsonl',t,task/'world.sdf')
                        atomic(out/'carry-series.json',series)
                        report['first_carry']=carry
                    except (OSError, ValueError, KeyError, TypeError, IndexError, StopIteration, RuntimeError) as error:
                        errors.append('carry capture: '+str(error))
                atomic(out/'diagnostic.json',report);print(json.dumps(report,allow_nan=False))
                return int(bool(errors) or result['final_state']!='SUCCESS' or receipt['return_code']!=0)
            if a.case=='negative-late-hold':
                from panda_manipulation.late_held_diagnostic import STEP, replay
                rows=[event['late_held_diagnostic'] for event in t.get('arm_timing_events',[])
                      if event['step']==STEP and 'late_held_diagnostic' in event]
                verdict='NOT_REACHED'
                if rows:
                    try:verdict=replay(t)
                    except (ValueError, KeyError, TypeError, IndexError) as err:errors.append(str(err))
                shutdown=read(task/'shutdown_health.json')
                if shutdown.get('verified') is not True:
                    errors.append('strict shutdown not verified')
                obs=rows[0] if len(rows)==1 else {}
                report=dict(source_commit=commit,snapshot_id=snapshot['snapshot_id'],formal_slots=0,verdict=verdict,
                            scene_reads=len(obs.get('scene_reads',[])),held_reads=obs.get('reads'),
                            elapsed_ms=(obs['ended_ns']-obs['began_ns'])/1e6 if 'ended_ns' in obs else None,
                            contact_count=obs.get('snapshot',{}).get('contact_count'),
                            attachment=obs.get('attachment'),
                            strict_shutdown=shutdown.get('verified') is True,
                            task_state=t.get('final_state'),reason=t.get('failure_reason'),observer_errors=errors,
                            python_exit=receipt['return_code'],result_sha256=sha256((task/'result.json').read_bytes()).hexdigest())
                atomic(out/'diagnostic.json',report);print(json.dumps(report,allow_nan=False))
                return int(bool(errors) or verdict!='MATCHED_NO_DISPATCH')
            if a.hand_pulse:
                from panda_manipulation.pulse_settling_window import score
                from panda_manipulation.settling_disturbance import report as replay_pulse
                pulse=replay_pulse((task/'trial_001.log').read_text().splitlines(),t,HAND_PROFILE)
                if pulse!=result.get('settling_disturbance'):raise ValueError('injector log disagrees with producer report')
                streams,=task.glob('trial_001_telemetry_*/pulse_streams.json')
                observed=score(read(streams),t,pulse)
                report=dict(source_commit=commit,snapshot_id=snapshot['snapshot_id'],formal_slots=0,
                            physical_capture=result['final_state'],task_state=t.get('final_state'),task_reason=t.get('failure_reason'),
                            pulse_verified=pulse['injection_verified'],outcome=observed,
                            result_sha256=sha256((task/'result.json').read_bytes()).hexdigest(),
                            streams_sha256=sha256(streams.read_bytes()).hexdigest())
                if a.native_receipts:
                    from panda_manipulation.native_pulse_stream import replay
                    path=out/'native-stream.jsonl'
                    try:
                        _,verdict=replay(path,t,pulse)
                        report.update(native_window=verdict,native_stream_sha256=sha256(path.read_bytes()).hexdigest())
                        if verdict['observation']!='stream_verified':errors.append('native interval incomplete')
                    except (OSError,ValueError,KeyError,TypeError,IndexError,StopIteration) as exc:
                        errors.append('native CDR witness: '+str(exc))
                    report['observer_errors']=errors
                if a.fresh_entry:
                    waits=[e for e in t.get('outside_handoffs',[]) if 'fresh_entry' in e]
                    report.update(entry_waits=len(waits),scene_matches_without_dispatch=sum(
                                      bool(e['fresh_entry'].get('matched_no_dispatch')) for e in waits),
                                  entry_steps=[e['step'] for e in waits])
                atomic(out/'diagnostic.json',report);print(json.dumps(report,allow_nan=False))
                return int(bool(errors) or receipt['return_code']!=0 or result['final_state']!='SUCCESS'
                           or observed['observation']=='insufficient' or not observed.get('measured_finger_excursion'))
            if a.case=='positive-singleton':
                from panda_manipulation.stationary_alignment import STEP,readback_errors as alignment_errors
                errors+=alignment_errors(t)
                counts=[r['point_count'] for r in t.get('cartesian_trajectory_metrics',[]) if r['step']==STEP]
                checks=t.get('stationary_alignment_events',[])
                uses=sum(r.get('route')=='guarded_online_outside' and r['verified'] and not r['controller_commanded'] for r in checks)
                report=dict(source_commit=commit,snapshot_id=snapshot['snapshot_id'],formal_slots=0,case=a.case,
                            point_counts=counts,singleton_observed=1 in counts,
                            verified_no_motion_events=uses,physical_capture=result['final_state'],
                            task_state=t.get('final_state'),reason=t.get('failure_reason'),
                            witness_errors=errors,python_exit=receipt['return_code'],
                            result_sha256=sha256((task/'result.json').read_bytes()).hexdigest())
                atomic(out/'diagnostic.json',report);print(json.dumps(report,allow_nan=False))
                return int(bool(errors) or result['final_state']!='SUCCESS' or receipt['return_code']!=0)
            center=a.case=='center-velocity'
            step='cartesian_pre_place_transfer_stage_2_of_4' if center else 'cartesian_place_descent_stage_5_of_6'
            rows=[r for r in t.get('arm_timing_events' if center else 'outside_handoffs',[]) if r['step']==step]
            row=rows[0] if len(rows)==1 else {}
            w=row.get('joint_refusal')
            passed_guard=(row.get('outside_before_dispatch_feedback') is not None if center else row.get('status')=='ACCEPTED')
            reached=bool(w or passed_guard)
            report=dict(scope='single diagnostic; not release admission',formal_slots=0,case=a.case,stage=step,
                        stage_reached=reached,guard_accepted=passed_guard,physical_capture=result['final_state'],
                        task_state=t.get('final_state'),reason=t.get('failure_reason'),witness_errors=errors,joint_refusal=w,
                        named_failure_reproduced=bool(w and not errors and w['reason']==('moving_joint' if center else 'future_joint_stamp')),
                        source_commit=commit,snapshot_id=snapshot['snapshot_id'],python_exit=receipt['return_code'],
                        result_sha256=sha256((task/'result.json').read_bytes()).hexdigest())
            if a.observe_settling:
                from panda_manipulation.passive_joint_window import evaluate
                files=list(task.glob('trial_001_telemetry_*/passive_joint_window.json'))
                if len(files)!=1:raise ValueError('observer output missing or ambiguous')
                window=read(files[0]);outcome=evaluate(window)
                if window['outcome']!=outcome or window['task_state']!=t.get('final_state'):
                    raise ValueError('passive observer replay differs')
                report.update(passive_anchor=window['anchor'],passive_outcome=outcome,
                              passive_sha256=sha256(files[0].read_bytes()).hexdigest())
            atomic(out/'diagnostic.json',report);print(json.dumps(report,allow_nan=False))
            return int(bool(errors) or not reached or result['final_state']!='SUCCESS' or bool(receipt['return_code']))
        t=result.get("native_result") or {}
        record=t.get("postplan_hold_record") or {}
        errors=hold_errors(t,require_witness=True)
        frame=record.get("refusal_contact_frame")
        observed=bool(record.get("reason")==CONTACT_REFUSAL and frame is not None and not errors)
        report=dict(scope="single diagnostic; not release admission",formal_slots=0,
                    stage_reached=bool(record),physical_capture=result["final_state"],task_state=t.get("final_state"),
                    reason=t.get("reason"),hold_accepted=record.get("accepted"),witness_errors=errors,
                    interval_loss_reproduced=observed,refusal_contact_frame=frame,
                    source_commit=commit,snapshot_id=snapshot["snapshot_id"],native_exit=receipt["return_code"],
                    native_result_sha256=sha256((task/"result.json").read_bytes()).hexdigest())
        atomic(out/"diagnostic.json",report);print(json.dumps(report,allow_nan=False))
        return int(bool(errors) or not record or result["final_state"]!="SUCCESS" or bool(receipt["return_code"]))


if __name__=="__main__":
    raise SystemExit(main())
