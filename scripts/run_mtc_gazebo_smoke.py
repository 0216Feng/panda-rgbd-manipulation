#!/usr/bin/env python3
"""Source-bound opt-in MTC execution smoke; never a formal release cohort."""
from __future__ import annotations

import argparse
from contextlib import nullcontext
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import shlex
import select
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import run_gazebo_physics_benchmark as physics
import run_mtc_plan_smoke as planning
import check_ros_graph_smoke as graph_smoke
from panda_manipulation import regression_scene
from panda_manipulation.reconcile_start import LOAD_POLICY
from panda_manipulation.rgbd_bridge_partition import (
    EXIT_OPTION,ORDERED_EXIT_POLICIES,ORDERED_RECOVERY_RGBD_EXIT,ORDERED_WARMED_RGBD_EXIT,
)
from panda_manipulation.home_feedback import HomeFeedback, verify_home_feedback
from panda_manipulation.shared_hand_execution import POLICY as HAND_EXECUTION_POLICY, readback_errors as hand_execution_errors
from panda_manipulation.hand_effort_runtime import POLICY as BOUNDED_HAND_POLICY, TaskEffortRuntime
from panda_manipulation.native_hand_cancel import NativeHandStopObserver, capture_errors as native_cancel_errors
from panda_manipulation.native_arm_cancel import NativeArmStopObserver,capture_errors as native_arm_cancel_errors
from panda_manipulation.hand_stop_feedback import PROBE_SPEC
from panda_manipulation.arm_stop_feedback import PROBE_SPEC as ARM_PROBE_SPEC
from panda_manipulation.shared_payload_contact import POLICY as CONTACT_POLICY, native_readback_errors as contact_errors
from panda_manipulation.native_preclose import POLICY as NATIVE_PRECLOSE_POLICY, readback_errors as native_preclose_errors
from panda_manipulation.native_lift_probe import POLICY as LIFT_PROBE_POLICY, MOTIONS as PROBE_MOTIONS, readback_errors as lift_probe_errors, RollbackStationarityObserver, clock_alignment_errors
from panda_manipulation.native_recovery import POLICY as RECOVERY_POLICY, readback_errors as recovery_errors
from panda_manipulation.native_source_fault import PROFILES as SOURCE_FAULT_PROFILES, readback_errors as source_fault_errors, fixture_events
from panda_manipulation.source_authority import authority_representation
from panda_manipulation.capture_log import NativeCaptureLog, POLICY as LOG_POLICY, readback_errors as log_storage_errors

ROOT = Path(__file__).resolve().parents[1]
HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
EARLY_FAILURE_POLICY = 'owned_precommand_terminal_failure_v1'


def early_failure_observation_supported(args):
    return bool(args.native_services and args.require_clean_shutdown
        and not any(getattr(args,name,False) for name in ('debug_move_group','debug_native_task','debug_gazebo',
                                                        'probe_hand_cancellation','probe_arm_cancellation'))
        and all(getattr(args,name,'none')=='none' for name in ('native_source_fault_profile','native_probe_force_profile',
                                                            'computation_budget_fault_profile')))


def owned_precommand_failure(text, payload):
    """Observe failure only; never infer stop, physical success or a clean exit."""
    if not isinstance(payload,dict) or payload.get('final_state')!='FAILED':return None
    if (payload.get('planning_framework')!='moveit_task_constructor' or payload.get('task_profile')!='manipulation'
            or payload.get('execute_task_requested') is not True or payload.get('execution_performed') is not False
            or payload.get('execution_stage')!='' or payload.get('executed_stage_names')!=[]
            or payload.get('execution_events')!=[] or payload.get('controller_client_history')!=[]):return None
    clients=payload.get('controller_client_creations')
    if (not isinstance(clients,dict) or set(clients)!={'arm','hand'}
            or any(type(value) is not int or value!=0 for value in clients.values())):return None
    if re.search(r'Received new action goal|Accepted new action goal|sending trajectory to',text):return None
    starts=re.findall(r'^\[INFO\] \[(mtc_manipulation_smoke-\d+)\]: process started with pid \[(\d+)\]',text,re.MULTILINE)
    if len(starts)!=1:return None
    label,pid=starts[0]
    exits=re.findall(r'^\[ERROR\] \['+re.escape(label)+r'\]: process has died \[pid (\d+), exit code (-?\d+),',text,re.MULTILINE)
    if len(exits)!=1 or exits[0][0]!=pid or int(exits[0][1])==0:return None
    if re.search(r'^\[INFO\] \['+re.escape(label)+r'\]: process has finished cleanly',text,re.MULTILINE):return None
    candidates=[]
    for line in text.splitlines():
        if not line.startswith('['+label+'] ') or '"planning_framework"' not in line:continue
        start=line.find('{');end=line.rfind('}')
        if start<0 or end<=start:continue
        try:
            value=json.loads(line[start:end+1])
            encoded=json.dumps(value,sort_keys=True,allow_nan=False)
            if encoded==json.dumps(payload,sort_keys=True,allow_nan=False):candidates.append(encoded)
        except (ValueError,TypeError):continue
    if len(candidates)!=1:return None
    return dict(policy=EARLY_FAILURE_POLICY,process_role='native_task',node_label=label,started_pid=int(pid),
        exit_pid=int(exits[0][0]),exit_code=int(exits[0][1]),no_controller_clients=True,no_controller_command_evidence=True,
        payload_sha256=hashlib.sha256(candidates[0].encode()).hexdigest(),failure_reason=payload.get('failure_reason',payload.get('reason')),
        task_failure_promoted=False,physical_success_inferred=False,clean_exit_inferred=False)


def native_service_shutdown_verified(health, cleanup):
    stop=cleanup.get('gazebo_stop_service') or {}
    return bool(health.get('verified') is True and stop.get('acknowledged') is True
                and stop.get('clean_exit_observed') is True and cleanup.get('residual_owned_group') is False)


def home_terminal(native):
    return dict(final_state=native.get('final_state'),
                execute_trajectories=(native.get('execute_task_requested') is True
                                      and native.get('execution_performed') is True),
                visualize_only_execution=False)


def scene_guard_observation_supported(args):
    return bool(args.observe_home_feedback or getattr(args,'probe_arm_cancellation',False) or (
        getattr(args,'computation_budget_fault_profile','none')=='pre_command_delay_41s_v1'
        and getattr(args,'computation_budget_policy','none')=='shared_task_computation_budget_v1'))


def recovery_wait_required(result,observer,report):
    if observer is None or report is not None:return False
    terminal=result.get('final_state') in ('SUCCESS','FAILED')
    attempt=result.get('native_recovery_attempt')
    return not (terminal and type(attempt) is int and attempt==0)


class NativeHomeObserver:
    """Freeze the same independent post-terminal window used by Python execution."""
    def __init__(self):
        self.audit = HomeFeedback()
        self.report = None

    def on_result(self, native, now):
        self.audit.on_result(home_terminal(native), now)

    def on_joint(self, message, now):
        if self.report is None:
            self.audit.on_joint(message, now)

    def tick(self, now):
        if self.report is None and self.audit.ready(now):
            self.report = self.audit.result(now)
        return self.report

    def finish(self, now):
        return self.report if self.report is not None else self.audit.result(now)


def native_home_errors(report, native):
    try:
        verify_home_feedback(report, home_terminal(native))
    except ValueError as error:
        return [str(error)]
    return report['errors'][:]


def finite_numbers(values, count):
    return (isinstance(values, list) and len(values) == count and all(
        type(value) in (int, float) and math.isfinite(value) for value in values))


def execution_errors(result, validation, samples, latest_age_s, final_joints, joint_age_s):
    """Fail closed on missing controller, physical, freshness, or home evidence."""
    errors = []
    for key, expected in {
        'final_state': 'SUCCESS', 'execute_task_requested': True,
        'execution_performed': True, 'physical_execution_verified': False,
        'execution_backend': 'moveit_arm_dual_finger_controller_adapter',
        'start_state_source': 'joint_states', 'measured_start_verified': True,
        'target_pose_source': 'detected_object_pose', 'detected_center_verified': not (result.get('controlled_target_snapshot') or
            result.get('native_recovery_policy') == RECOVERY_POLICY and result.get('native_recovery_attempt') == 1),
        'trajectory_validation_passed': True, 'geometry_validation_passed': True,
        'executed_home_verified': True,
        'execution_validated_arm_stages': 8 if result.get('native_lift_probe_policy') == LIFT_PROBE_POLICY else 7,
        'executed_stage_names': PROBE_MOTIONS if result.get('native_lift_probe_policy') == LIFT_PROBE_POLICY else planning.MANIPULATION_MOTIONS,
    }.items():
        if result.get(key) != expected:
            errors.append(f'{key} does not satisfy execution contract')
    # Older frozen captures predate these fields; newly emitted evidence must
    # not promote a canceled or cleanup-unknown task to normal pick success.
    if 'controller_stop_unconfirmed' in result or 'controller_cancellations' in result:
        for key in ('controller_stop_unconfirmed', 'cancellation_acknowledged', 'cancellation_terminal_confirmed'):
            if result.get(key) is not False:
                errors.append(f'{key} is not clear for normal physical execution')
        if type(result.get('controller_cancellations')) is not list or result['controller_cancellations']:
            errors.append('normal physical execution contains cancellation or missing cancellation evidence')
    errors.extend(planning.initial_joint_state_errors(result, 'joint_states'))
    commands = [event for event in result.get('execution_events', [])
                if isinstance(event, dict) and event.get('event') == 'controller_command']
    expected_motions = PROBE_MOTIONS if result.get('native_lift_probe_policy') == LIFT_PROBE_POLICY else planning.MANIPULATION_MOTIONS
    if [event.get('stage') for event in commands] != expected_motions:
        errors.append('complete ordered controller command evidence missing')
    events = result.get('execution_events', [])
    if not any(isinstance(event, dict) and event.get('event') == 'controllers_active_verified' for event in events):
        errors.append('active controller lifecycle evidence missing')
    endpoints = [event for event in events if isinstance(event, dict) and event.get('event') == 'measured_endpoint']
    if [event.get('stage') for event in endpoints] != expected_motions or any(
            not finite_numbers(event.get('positions'), 9) for event in endpoints):
        errors.append('complete measured motion endpoints missing')
    if validation.get('final_state') != 'SUCCESS':
        errors.append(str(validation.get('reason', 'physical validation missing')))
    metrics = [validation.get(key) for key in ('lift_delta_m', 'place_error_m', 'final_tilt_deg')]
    if not finite_numbers(metrics, 3) or not (
            metrics[0] >= 0.05 and 0.0 <= metrics[1] <= 0.05 and 0.0 <= metrics[2] <= 15.0):
        errors.append('independent lift/placement/upright metrics failed')
    if not math.isfinite(latest_age_s) or not 0 <= latest_age_s <= 0.5:
        errors.append('physical pose receipt is missing or stale')
    if len(samples) < 2 or any(not finite_numbers(sample.get('position'), 3) or
                              not finite_numbers(sample.get('orientation'), 4) for sample in samples):
        errors.append('physical pose samples missing or nonfinite')
    if not finite_numbers(final_joints, 9) or any(
            abs(actual - expected) > 0.03 for actual, expected in zip(final_joints[:7], HOME)):
        errors.append('independently measured final home pose failed')
    if not math.isfinite(joint_age_s) or not 0 <= joint_age_s <= 0.5:
        errors.append('final joint feedback missing or stale')
    if samples and all(finite_numbers(sample.get('position'), 3) for sample in samples):
        trace_lift = max(sample['position'][2] for sample in samples) - samples[0]['position'][2]
        if trace_lift < 0.05:
            errors.append('independent physical trace does not demonstrate lift')
    for key in ('initial_pose', 'final_pose'):
        if not finite_numbers(validation.get(key), 3):
            errors.append(f'{key} missing or nonfinite')
    return errors


def write_json(path, payload):
    path.write_text(json.dumps(payload, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def execution_runtime_versions():
    versions = planning.runtime_package_versions()
    for package in ('controller_manager', 'joint_trajectory_controller', 'gz_ros2_control',
                    'ros_gz_bridge', 'ros_gz_sim', 'rclcpp', 'rclcpp_action',
                    'moveit_ros_move_group', 'moveit_simple_controller_manager', 'tf2_eigen'):
        share = subprocess.run(['ros2', 'pkg', 'prefix', '--share', package],
                               check=True, capture_output=True, text=True, timeout=5).stdout.strip()
        versions[package] = ET.parse(Path(share) / 'package.xml').getroot().findtext('version')
    import cv2
    versions['opencv_python'] = cv2.__version__
    return versions


def bind_native_build_binary(profile, root=ROOT):
    """CMake target builds alone need not update the installed ROS executable."""
    if not profile['targets'] or any(name not in ('mtc_manipulation_smoke', 'recovery_admission_audit', 'native_source_fault_fixture') for name in profile['targets']):
        raise ValueError('native executable binding target differs')
    root = root.resolve()
    for name, target in profile['targets'].items():
        binary = root / 'build/panda_manipulation_cpp' / name
        installed = root / 'install/panda_manipulation_cpp/lib/panda_manipulation_cpp' / name
        digest = hashlib.sha256(binary.read_bytes()).hexdigest()
        evidence = {}
        if installed.is_symlink():
            if binary.resolve(strict=True) != binary or installed.resolve(strict=True) != binary:
                raise ValueError('installed native executable symlink does not target the expected build executable')
            normalized = digest
            method = 'resolved_build_symlink_v1'
            evidence['build_symlink_target'] = binary.relative_to(root).as_posix()
        else:
            with tempfile.TemporaryDirectory(prefix='native_install_identity_') as directory:
                copied = Path(directory) / name
                shutil.copyfile(binary, copied)
                subprocess.run(['cmake', f'-DBINARY={copied}', '-P', str(root / 'scripts/normalize_native_install.cmake')],
                               check=True, capture_output=True, text=True, timeout=5)
                normalized = hashlib.sha256(copied.read_bytes()).hexdigest()
            method = 'cmake_rpath_remove_v1'
        if normalized != target['installed_sha256'] or hashlib.sha256(installed.read_bytes()).hexdigest() != normalized:
            raise ValueError('native build executable differs from installed executable; run colcon build/install before capture')
        target.pop('build_symlink_target', None)
        target.update(build_binary_sha256=digest, normalized_build_sha256=normalized,
                      build_install_normalization=method, **evidence)
    return profile


def wait_native_terminal_exit(launch_log, timeout_s=10., *, debug_native_task=False):
    """Observe the owned native child exit before signaling the launch parent."""
    started = time.monotonic()
    report = dict(requested=True, observed_clean_exit=False, started_pid=None, exit_pid=None,
                  process_role='debugger_wrapper' if debug_native_task else 'native_task')
    label=r'(?:mtc_manipulation_smoke|gdb)' if debug_native_task else 'mtc_manipulation_smoke'
    while time.monotonic()-started <= timeout_s:
        text = launch_log.read_text()
        native = re.findall(r'\[INFO\] \['+label+r'-\d+\]: process started with pid \[(\d+)\]', text)
        clean = re.findall(r'\[INFO\] \['+label+r'-\d+\]: process has finished cleanly \[pid (\d+)\]', text)
        if len(native) == 1:
            report['started_pid'] = int(native[0])
            if clean == native:
                report.update(observed_clean_exit=True, exit_pid=int(clean[0]))
                break
            if re.search(r'\[ERROR\] \['+label+r'-\d+\]: process has died', text):
                report['reason'] = ('owned native debugger exited with an error' if debug_native_task else
                                    'owned native task exited with an error')
                break
        time.sleep(.05)
    report.update(elapsed_s=time.monotonic()-started, maximum_wait_s=timeout_s)
    return report


def owned_group_alive(process):
    """Zombies have terminated; report only live members of the owned group."""
    listing = subprocess.run(['ps', '-eo', 'pgid=,stat='], check=True,
                             text=True, capture_output=True, timeout=5).stdout
    for line in listing.splitlines():
        group, state = line.split()
        if int(group) == process.pid and not state.startswith('Z'):
            return True
    return False


def wait_owned_group_exit(process, timeout_s):
    deadline = time.monotonic() + timeout_s
    while owned_group_alive(process):
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.05)
    return True


def stop_owned_group(process, interrupt_grace_s=15):
    """Let launch forward one SIGINT; escalate only the still-live owned group."""
    targets = []
    for sig, grace in ((signal.SIGINT, interrupt_grace_s), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            if sig == signal.SIGINT:
                if process.poll() is None:
                    process.send_signal(sig)
                    targets.append({'signal': sig.name, 'target': 'launch_parent'})
            elif owned_group_alive(process):
                os.killpg(process.pid, sig)
                targets.append({'signal': sig.name, 'target': 'owned_process_group'})
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=grace)
        except subprocess.TimeoutExpired:
            continue
        if wait_owned_group_exit(process, 2.0):
            return {'signal_targets': targets, 'signals': [entry['signal'] for entry in targets],
                    'launch_return_code': process.returncode, 'residual_owned_group': False,
                    'graceful_launch_exit': sig == signal.SIGINT and process.returncode == 0}
    raise RuntimeError('owned launch group still live after bounded shutdown escalation')


def server_wait_diagnostic(launch_log, owned_pgid, proc_root=Path('/proc')):
    """Bounded read-only /proc evidence, not a stack trace or clean-exit proof."""
    report = dict(read_only=True, root_cause_verified=False, threads=[], maximum_threads=256)
    try:
        matches = re.findall(r'\[INFO\] \[gzserver-\d+\]: process started with pid \[(\d+)\]',
                             launch_log.read_text())
        if len(matches) != 1 or owned_pgid is None:
            raise ValueError('unique owned native server identity unavailable')
        pid = int(matches[0])
        base = proc_root / str(pid)
        def identity():
            # comm can contain spaces and parentheses; fields after its final ')' are fixed.
            fields = (base / 'stat').read_text().rsplit(')', 1)[1].split()
            return dict(pid=pid, state=fields[0], pgid=int(fields[2]), start_ticks=int(fields[19]),
                        executable=str((base / 'exe').resolve(strict=True)))
        before = identity()
        if before['pgid'] != owned_pgid or Path(before['executable']).name != 'gzserver':
            raise ValueError('server is not the owned native executable/process group')
        report['identity'] = before
        tasks = sorted((base / 'task').iterdir(), key=lambda item: int(item.name))
        report.update(observed_thread_count=len(tasks), truncated=len(tasks) > 256)
        for task in tasks[:256]:
            row = dict(tid=int(task.name))
            for name in ('comm', 'wchan'):
                try:
                    with (task / name).open() as stream:
                        row[name] = stream.read(2048).strip()
                except OSError as error:
                    row[name + '_error'] = str(error)
            report['threads'].append(row)
        after = identity()
        report['identity_stable'] = all(before[key] == after[key]
                                        for key in ('pid', 'pgid', 'start_ticks', 'executable'))
        report['observed_live'] = report['identity_stable'] and after['state'] not in ('Z', 'X')
    except (OSError, ValueError, IndexError) as error:
        report['error'] = str(error)
    return report


def stop_gazebo_service(environment, launch_log, owned_pgid=None, *, debug_gazebo=False,attach_gazebo=False,
                        warmed_stop=False,recovery=False):
    """Request Stop in this runner's isolated transport partition, then bound the wait."""
    report = {'requested': True, 'acknowledged': False, 'clean_exit_observed': False}
    try:
        if recovery and not warmed_stop:
            raise ValueError('bounded retry requires the typed warmed Stop path')
        if warmed_stop:
            if debug_gazebo or attach_gazebo:
                raise ValueError('warmed Stop is not a debugger path')
            from panda_manipulation.gazebo_stop_ack import request_warmed_stop
            if recovery:
                request_warmed_stop(report,environment,recovery=True)
            else:
                request_warmed_stop(report,environment)
        else:
            result = subprocess.run([
                'gz', 'service', '-s', '/server_control', '--reqtype', 'gz.msgs.ServerControl',
                '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'stop: true',
            ], env=environment, capture_output=True, text=True, timeout=5)
            report.update(return_code=result.returncode, response=result.stdout.strip(), error=result.stderr.strip())
            report['acknowledged'] = result.returncode == 0 and result.stdout.strip() == 'data: true'
        if report['acknowledged']:
            label='gdb' if debug_gazebo else 'python3' if attach_gazebo else 'gzserver'
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                text=launch_log.read_text()
                if re.search(r'\[INFO\] \['+label+r'-\d+\]: process has finished cleanly', text):
                    report['clean_exit_observed'] = True
                    if debug_gazebo:
                        report['clean_exit_observed']=bool('PANDA_GAZEBO_EXITED_WITHOUT_STACK' in text
                            and native_debuggee_exit_evidence(launch_log,role='gazebo')['verified'])
                    break
                time.sleep(0.05)
            if not report['clean_exit_observed']:
                if attach_gazebo and owned_pgid is not None:
                    from owned_gazebo_attach import attach_after_failed_stop
                    report['post_stop_attach']=attach_after_failed_stop(launch_log,owned_pgid,environment)
                elif debug_gazebo and owned_pgid is not None:
                    from types import SimpleNamespace
                    report['debugger_snapshot']=interrupt_owned_native_debugger(
                        SimpleNamespace(pid=owned_pgid),launch_log,role='gazebo')
                else:
                    report['unconfirmed_exit_diagnostic'] = server_wait_diagnostic(launch_log, owned_pgid)
    except (subprocess.SubprocessError, OSError, ValueError) as error:
        report['error'] = str(error)
    return report


def debugger_profile(role):
    if role=='native_task':
        return ('PANDA_NATIVE_TASK','mtc_manipulation_smoke',ROOT/'scripts/diagnostics/native_task.gdb',
            ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/mtc_manipulation_smoke')
    if role=='gazebo':
        return ('PANDA_GAZEBO','gzserver',ROOT/'scripts/diagnostics/gazebo_shutdown.gdb',
            Path('/opt/ros/jazzy/lib/ros_gz_sim/gzserver'))
    raise ValueError('unknown owned debugger role')


def native_debuggee_exit_evidence(launch_log, *, proc_root=Path('/proc'), role='native_task'):
    """Check the separately grouped GDB inferior after cleanup, without signals."""
    report=dict(verified=False, observed_live=None)
    descriptor=None
    try:
        prefix,_,_,_=debugger_profile(role)
        markers=re.findall(prefix+r'_INFERIOR pid=(\d+) pgid=(\d+) start_ticks=(\d+)',launch_log.read_text())
        if len(markers)!=1:raise ValueError('unique debugger inferior identity unavailable')
        pid,group,ticks=map(int,markers[0]);report['identity']=dict(pid=pid,pgid=group,start_ticks=ticks)
        try:
            descriptor=os.pidfd_open(pid,0)
        except ProcessLookupError:
            report.update(verified=True,observed_live=False)
            return report
        fields=(proc_root/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
        same=int(fields[19])==ticks
        exited=bool(select.select([descriptor],[],[],0)[0]) if same else True
        report.update(verified=exited,observed_live=not exited,pid_reused=not same)
    except (OSError,ValueError,IndexError,AttributeError) as error:
        report['error']=str(error)
    finally:
        if descriptor is not None:os.close(descriptor)
    return report


def interrupt_owned_native_debugger(process, launch_log, *, proc_root=Path('/proc'), native_executable=None,
                                    role='native_task'):
    """Snapshot a live owned debuggee before peer shutdown; never signal a bare PID."""
    report = dict(requested=False, stack_complete=False, maximum_wait_s=5.,
                  root_cause_verified=False, debugger_interference=True)
    descriptor = child_descriptor = None
    started = time.monotonic()
    try:
        prefix,label,script,default_executable=debugger_profile(role)
        text = launch_log.read_text()
        if prefix+'_STACK_BEGIN' in text and prefix+'_STACK_END' in text:
            report.update(stack_complete=True, reason='debugger already captured a stop')
            report['debuggee_exit']=native_debuggee_exit_evidence(launch_log,proc_root=proc_root,role=role)
            return report
        if prefix+'_EXITED_WITHOUT_STACK' in text:
            report['reason'] = 'debugger already exited without a stack'
            return report
        matches = re.findall(r'\[INFO\] \[(?:'+label+r'|gdb)-\d+\]: process started with pid \[(\d+)\]', text)
        if len(matches) != 1:
            raise ValueError('unique native debugger launch identity unavailable')
        pid = int(matches[0])
        descriptor = os.pidfd_open(pid, 0)
        base = proc_root / str(pid)
        fields = (base/'stat').read_text().rsplit(')', 1)[1].split()
        executable = (base/'exe').resolve(strict=True)
        command = (base/'cmdline').read_bytes().rstrip(b'\0').split(b'\0')
        command = [os.fsdecode(arg) for arg in command]
        expected = (native_executable or default_executable).resolve(strict=True)
        if (int(fields[2]) != process.pid or executable.name != 'gdb' or '-x' not in command
                or command[command.index('-x')+1] != str(script) or '--args' not in command
                or Path(command[command.index('--args')+1]).resolve(strict=True) != expected):
            raise ValueError('process is not the owned native-task debugger')
        report['identity'] = dict(pid=pid, pgid=int(fields[2]), start_ticks=int(fields[19]),
                                  executable=str(executable), debuggee=str(expected))
        children=re.findall(prefix+r'_INFERIOR pid=(\d+) pgid=(\d+) start_ticks=(\d+)',text)
        if len(children)!=1:raise ValueError('unique owned native inferior identity unavailable')
        child,group,ticks=map(int,children[0])
        child_descriptor=os.pidfd_open(child,0)
        child_base=proc_root/str(child)
        child_fields=(child_base/'stat').read_text().rsplit(')',1)[1].split()
        if (int(child_fields[1])!=pid or int(child_fields[2])!=group or int(child_fields[19])!=ticks
                or (child_base/'exe').resolve(strict=True)!=expected):
            raise ValueError('native inferior identity changed or belongs to another debugger')
        report['inferior_identity']=dict(pid=child,pgid=group,start_ticks=ticks)
        signal.pidfd_send_signal(descriptor, signal.SIGINT)
        report.update(requested=True, signal='SIGINT', target='owned_native_debugger_pidfd',
                      debugger_termination_policy='kill_owned_debuggee_after_snapshot',role=role)
        deadline = time.monotonic()+5.
        while time.monotonic() < deadline:
            text = launch_log.read_text()
            report['stack_complete']=(prefix+'_STACK_BEGIN' in text and prefix+'_STACK_END' in text)
            if report['stack_complete'] and select.select([child_descriptor],[],[],0)[0]:
                break
            time.sleep(.05)
        if not select.select([child_descriptor],[],[],0)[0]:
            # The inferior can have its own process group. Its verified pidfd,
            # not group membership or a reused numeric PID, owns this cleanup.
            signal.pidfd_send_signal(child_descriptor,signal.SIGKILL)
            report['inferior_kill_after_diagnostic_deadline']=True
        report['inferior_exit_verified']=bool(select.select([child_descriptor],[],[],2.)[0])
    except (OSError, ValueError, IndexError, AttributeError) as error:
        report['error'] = str(error)
    finally:
        if child_descriptor is not None:
            os.close(child_descriptor)
        if descriptor is not None:
            os.close(descriptor)
        report['elapsed_s'] = time.monotonic()-started
    return report


def launch_command(out, debug_move_group=False, native_services=False, candidate_policy='legacy', hand_policy='legacy',
                   execution_policy='legacy', probe_hand_cancellation=False, verify_execution_scene=False,
                   payload_contact_policy='legacy', native_lift_probe_policy='none', native_probe_force_profile='none',
                   native_recovery_policy='none', native_source_fault_profile='none', task_geometry_policy='legacy',
                   controlled_target_snapshot_file='', start_scene_admission_policy='none', physical_trace_path='',
                   observe_transfer_rotation=False, grasp_selection_policy='none', arm_timing_policy='none',
                   native_payload_calibration_policy='none', debug_native_task=False, debug_gazebo=False,
                   computation_budget_policy='none',computation_budget_fault_profile='none',numeric_limits_policy='none',
                   probe_arm_cancellation=False,owned_execute_trajectory=False,command_clearance_policy='none',payload_settling_policy='none',
                   settling_disturbance_profile='none',placement_goal_xy=None,native_calibration_refresh_policy='none',calibration_refresh_stress_profile='none',
                   peer_flat_pad_urdf_sha256=None,verify_workcell_fk=False,native_center_stock_pinch=False,native_model_palm_clearance=False,
                   native_release_midpoints=False,stock_pitch_compensation=False,native_postplan_hold=False,
                   separate_rgbd_bridge=False,hand_release_waveform='linear',sdk_render_worker_profile='stock',
                   fixed_pad_scene='',pad_binding=None,pad_stop=False,transfer_wall_fit_profile='none'):
    from panda_manipulation.settling_disturbance import require_profile
    require_profile(settling_disturbance_profile,payload_settling_policy,
        debug_native_task or debug_move_group or debug_gazebo or probe_hand_cancellation or probe_arm_cancellation
        or native_probe_force_profile!='none' or native_source_fault_profile!='none' or computation_budget_fault_profile!='none')
    if settling_disturbance_profile!='none' and not (
            native_services and owned_execute_trajectory and physical_trace_path
            and native_payload_calibration_policy=='native_measured_attachment_pose_suffix_v2'):
        raise ValueError('settling disturbance requires guarded native physical execution')
    if sum((debug_native_task,debug_move_group,debug_gazebo))>1:
        raise ValueError('choose one explicitly scoped debugger target')
    if debug_gazebo and not native_services:
        raise ValueError('Gazebo debugger requires native simulation')
    command = ['ros2', 'launch']
    if debug_native_task:
        script = ROOT/'scripts/diagnostics/native_task.gdb'
        command.extend(['--launch-prefix',
            'gdb --batch --return-child-result -x '+shlex.quote(str(script))+' --args',
            '--launch-prefix-filter', '^mtc_manipulation_smoke$'])
    if debug_gazebo:
        script=ROOT/'scripts/diagnostics/gazebo_shutdown.gdb'
        command.extend(['--launch-prefix',
            'gdb --batch --return-child-result -x '+shlex.quote(str(script))+' --args',
            '--launch-prefix-filter','^gzserver$'])
    if debug_move_group:
        command.extend([
            '--launch-prefix',
            'gdb --batch --return-child-result -ex "handle SIGINT nostop noprint pass" '
            '-ex "set environment LD_DEBUG files" -ex run -ex "thread apply all bt 32" '
            '-ex "info registers rax rdi r12 rbx" -ex "x/4gx $rdi" '
            '-ex "info symbol $rax" -ex "info sharedlibrary" -ex "info proc mappings" --args',
            '--launch-prefix-filter', 'move_group',
        ])
    # Parent-only SIGINT requires forwarding even when the caller owns a terminal.
    command.extend(['--noninteractive', 'panda_manipulation', 'mtc_gazebo_execution.launch.py',
                    f'world:={out / "world.sdf"}', f'model_evidence_file:={out / "model_inputs.json"}'])
    from panda_manipulation.object_placement_goal import launch_arguments
    from panda_manipulation.finger_contact_geometry import native_fixed_pad_scope
    native_fixed_pad_scope(fixed_pad_scene,peer_flat_pad_urdf_sha256,
        guarded=(native_center_stock_pinch and native_postplan_hold and stock_pitch_compensation
            and native_release_midpoints and verify_workcell_fk and not probe_arm_cancellation
            and not probe_hand_cancellation and separate_rgbd_bridge and sdk_render_worker_profile=='llvmpipe_workers_8'),
        hand=execution_policy,release=hand_release_waveform,binding=pad_binding)
    if fixed_pad_scene:command.append('fixed_pad_scene:='+fixed_pad_scene)
    if pad_stop and not (peer_flat_pad_urdf_sha256 and probe_arm_cancellation and not probe_hand_cancellation
            and verify_workcell_fk and not fixed_pad_scene and separate_rgbd_bridge
            and execution_policy==BOUNDED_HAND_POLICY and hand_release_waveform=='quintic_release_v1'
            and sdk_render_worker_profile=='llvmpipe_workers_8'):
        raise ValueError('flat-pad stop command differs from the registered prefix probe')
    if peer_flat_pad_urdf_sha256 is not None:
        if not (re.fullmatch('[0-9a-f]{64}',peer_flat_pad_urdf_sha256) and native_services and verify_execution_scene
                and controlled_target_snapshot_file and owned_execute_trajectory
                and (pad_stop or observe_transfer_rotation and placement_goal_xy is not None)
                and start_scene_admission_policy=='shared_start_scene_admission_v1'):
            raise ValueError('native pad match requires a bound guarded simulation peer')
        command.append('peer_flat_pad_urdf_sha256:='+peer_flat_pad_urdf_sha256)
    command.extend(launch_arguments(placement_goal_xy))
    if candidate_policy != 'legacy':
        command.append(f'grasp_candidate_policy:={candidate_policy}')
    if hand_policy != 'legacy':
        command.append(f'gripper_command_policy:={hand_policy}')
    if execution_policy != 'legacy':
        command.append(f'gripper_execution_policy:={execution_policy}')
    if separate_rgbd_bridge:
        command.append('separate_rgbd_bridge:=true')
    if hand_release_waveform!='linear':
        if hand_release_waveform!='quintic_release_v1' or execution_policy!=BOUNDED_HAND_POLICY:
            raise ValueError('unsupported native release waveform for this hand policy')
        command.append(f'hand_release_waveform:={hand_release_waveform}')
    if probe_hand_cancellation:
        command.append('native_hand_cancel_probe:=true')
    if verify_execution_scene:
        command.append('verify_execution_scene:=true')
    if payload_contact_policy != 'legacy':
        command.append(f'payload_contact_policy:={payload_contact_policy}')
    if native_lift_probe_policy != 'none':
        command.append(f'native_lift_probe_policy:={native_lift_probe_policy}')
    if native_probe_force_profile != 'none':
        command.append(f'native_probe_force_profile:={native_probe_force_profile}')
    if native_recovery_policy != 'none':
        command.append(f'native_recovery_policy:={native_recovery_policy}')
    if native_source_fault_profile != 'none':
        command.append(f'native_source_fault_profile:={native_source_fault_profile}')
    if task_geometry_policy != 'legacy':
        command.append(f'task_geometry_policy:={task_geometry_policy}')
    if controlled_target_snapshot_file:
        command.append(f'controlled_target_snapshot_file:={controlled_target_snapshot_file}')
    if verify_workcell_fk:
        if start_scene_admission_policy=='none' or not controlled_target_snapshot_file:raise ValueError('FK check requires shared measured admission')
        command.append('verify_workcell_fk:=true')
    if native_center_stock_pinch:
        if not verify_workcell_fk or peer_flat_pad_urdf_sha256 and not fixed_pad_scene or grasp_selection_policy!='none':
            raise ValueError('native branch generator requires registered FK admission and native MTC solution cost')
        command.append('native_center_stock_pinch:=true')
    if native_model_palm_clearance:
        if not native_center_stock_pinch:raise ValueError('native palm clearance requires centered stock geometry')
        command.append('native_model_palm_clearance:=true')
    if native_release_midpoints:
        if not native_model_palm_clearance:raise ValueError('release midpoints require the stock palm clearance screen')
        command.append('native_release_midpoints:=true')
    if stock_pitch_compensation:
        if not native_release_midpoints:raise ValueError('stock pitch requires midpoint profile')
        command.append('stock_pitch_compensation:=true')
    if native_postplan_hold:
        if not stock_pitch_compensation:raise ValueError('postplan hold requires screened pivot geometry')
        command.append('native_postplan_hold:=true')
    if start_scene_admission_policy != 'none':
        command.append(f'start_scene_admission_policy:={start_scene_admission_policy}')
    if physical_trace_path:
        command.append(f'physical_trace_path:={physical_trace_path}')
    if observe_transfer_rotation:
        command.extend(['observe_payload_rotation:=true',
            f'transfer_diagnostics_csv_path:={out / "rotation_samples.csv"}',
            f'transfer_diagnostics_summary_path:={out / "rotation_summary.json"}'])
    if grasp_selection_policy!='none':
        command.append(f'grasp_selection_policy:={grasp_selection_policy}')
    if arm_timing_policy!='none':
        command.append(f'arm_timing_policy:={arm_timing_policy}')
    if native_payload_calibration_policy!='none':
        command.append(f'native_payload_calibration_policy:={native_payload_calibration_policy}')
    if native_calibration_refresh_policy!='none':
        if native_calibration_refresh_policy!='native_unapplied_suffix_refresh_v1':raise ValueError('unknown native refresh policy')
        command.append(f'native_calibration_refresh_policy:={native_calibration_refresh_policy}')
    if calibration_refresh_stress_profile!='none':
        from panda_manipulation.calibration_refresh_stress import spec
        spec(calibration_refresh_stress_profile)
        if native_calibration_refresh_policy!='native_unapplied_suffix_refresh_v1':raise ValueError('stress requires explicit refresh')
        command.append(f'calibration_refresh_stress_profile:={calibration_refresh_stress_profile}')
    if payload_settling_policy!='none':command.append(f'payload_settling_policy:={payload_settling_policy}')
    if settling_disturbance_profile!='none':command.append(f'settling_disturbance_profile:={settling_disturbance_profile}')
    if computation_budget_policy!='none':
        if computation_budget_policy!='shared_task_computation_budget_v1':raise ValueError('unknown computation budget policy')
        command.append(f'computation_budget_policy:={computation_budget_policy}')
    if probe_arm_cancellation:command.append('native_arm_cancel_probe:=true')
    if owned_execute_trajectory:command.append('owned_execute_trajectory:=true')
    if command_clearance_policy!='none':
        from panda_manipulation.command_clearance import validate_policy
        validate_policy(command_clearance_policy)
        if not owned_execute_trajectory:raise ValueError('command distances require owned execution capability')
        command.append(f'command_clearance_policy:={command_clearance_policy}')
    if numeric_limits_policy!='none':
        if numeric_limits_policy!='shared_planning_numeric_limits_v1' or computation_budget_policy=='none':
            raise ValueError('numeric limits require shared cumulative allowance')
        command.append(f'numeric_limits_policy:={numeric_limits_policy}')
    if transfer_wall_fit_profile!='none':
        if not (transfer_wall_fit_profile==regression_scene.PACED_055 and fixed_pad_scene
                and not pad_stop and arm_timing_policy=='shared_arm_timing_v1'
                and numeric_limits_policy=='shared_planning_numeric_limits_v1'):
            raise ValueError('transfer wall fit requires the registered paced native task')
        command.append(f'native_transfer_wall_fit_profile:={transfer_wall_fit_profile}')
    if computation_budget_fault_profile!='none':
        if computation_budget_fault_profile!='pre_command_delay_41s_v1' or computation_budget_policy=='none':
            raise ValueError('pre-command fault requires shared computation budget')
        command.append(f'computation_budget_fault_profile:={computation_budget_fault_profile}')
    if debug_move_group:
        command.append('sigterm_timeout:=30')
    if native_services:
        command.extend(['gazebo_server_backend:=native', 'move_group_lifecycle_fix:=true'])
    if sdk_render_worker_profile!='stock' and not (native_services and execution_policy==BOUNDED_HAND_POLICY
            and hand_release_waveform=='quintic_release_v1'):
        raise ValueError('native raster profile requires the guarded SDK and quintic release')
    return physics.gazebo_worker_command(command,sdk_render_worker_profile)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--timeout-s', type=float, default=180.0)
    parser.add_argument('--sensor-implementation',choices=['stock','serialized'],default=None)
    parser.add_argument('--sensor-binding',choices=['search_path','absolute_sdf'],default=None)
    parser.add_argument('--controller-clock-profile', type=Path)
    parser.add_argument('--separate-rgbd-bridge', action='store_true')
    parser.add_argument('--hand-release-waveform',default='linear',choices=('linear','quintic_release_v1'))
    parser.add_argument('--sdk-render-worker-profile',default='stock',choices=('stock','llvmpipe_workers_8'))
    parser.add_argument('--regression-scene',default=None)
    parser.add_argument('--simulation-pacing-profile',choices=[regression_scene.PACED_055])
    parser.add_argument('--target-pose-acquisition-profile',choices=[regression_scene.TARGET_POSE_100_HZ])
    parser.add_argument(EXIT_OPTION,choices=ORDERED_EXIT_POLICIES)
    parser.add_argument('--placement-goal-xy',nargs=2,type=float,default=None,metavar=('X','Y'))
    parser.add_argument('--peer-flat-pad-urdf-sha256',help='development only: require this exact peer planning URDF')
    parser.add_argument('--require-clean-shutdown', action='store_true')
    parser.add_argument('--debug-move-group', action='store_true',
                        help='development-only GDB shutdown diagnosis; requires local gdb')
    parser.add_argument('--debug-native-task', action='store_true',
        help='development-only owned-task stack snapshot on missing terminal; debugger stops and kills its debuggee')
    parser.add_argument('--debug-gazebo',action='store_true',
        help='development-only owned-server stack after failed cooperative exit; never formal reliability evidence')
    parser.add_argument('--native-services', action='store_true',
                        help='opt in to native gzserver and isolated MoveIt lifecycle entry point')
    parser.add_argument('--observe-home-feedback', action='store_true',
                        help='require the shared independent one-second post-terminal home window')
    parser.add_argument('--gripper-execution-policy', default='legacy',
                        choices=['legacy', HAND_EXECUTION_POLICY, BOUNDED_HAND_POLICY])
    parser.add_argument('--grasp-candidate-policy', default='legacy', choices=['legacy', 'shared_palm_v1'])
    parser.add_argument('--gripper-command-policy', default='legacy', choices=['legacy', 'shared_hand_goals_v1'])
    parser.add_argument('--probe-hand-cancellation', action='store_true',
                        help='development-only motion-triggered cancel; task and physical result stay FAILED')
    parser.add_argument('--verify-execution-scene', action='store_true',
                        help='bounded native payload/ACM readback after updates and immediately before commands')
    parser.add_argument('--payload-contact-policy', default='legacy', choices=['legacy', CONTACT_POLICY])
    parser.add_argument('--native-lift-probe-policy', default='none', choices=['none', LIFT_PROBE_POLICY])
    parser.add_argument('--native-recovery-policy', default='none', choices=['none', RECOVERY_POLICY])
    parser.add_argument('--native-calibration-refresh-policy',default='none',choices=['none','native_unapplied_suffix_refresh_v1'])
    from panda_manipulation.calibration_refresh_stress import PROFILES as STRESS_PROFILES
    parser.add_argument('--calibration-refresh-stress-profile',default='none',choices=['none']+list(STRESS_PROFILES))
    parser.add_argument('--task-geometry-policy', default='legacy', choices=['legacy', 'shared_nominal_geometry_v1'])
    parser.add_argument('--controlled-target-snapshot-file',default='')
    parser.add_argument('--observe-physical-trace',action='store_true')
    parser.add_argument('--observe-calibration-contact',action='store_true',
                        help='bounded passive raw pose/contact/joint receipts; never qualification')
    parser.add_argument('--observe-transfer-rotation',action='store_true')
    parser.add_argument('--grasp-selection-policy',default='none',choices=['none','upright_cost_bias_v1'])
    parser.add_argument('--arm-timing-policy',default='none',choices=['none','shared_arm_timing_v1'])
    parser.add_argument('--computation-budget-policy',default='none',choices=['none','shared_task_computation_budget_v1'])
    parser.add_argument('--numeric-limits-policy',default='none',choices=['none','shared_planning_numeric_limits_v1'])
    parser.add_argument('--probe-arm-cancellation',action='store_true')
    parser.add_argument('--owned-execute-trajectory',action='store_true')
    parser.add_argument('--command-clearance-policy',default='none',choices=['none','phase_world_clearance_v1'])
    parser.add_argument('--computation-budget-fault-profile',default='none',choices=['none','pre_command_delay_41s_v1'])
    parser.add_argument('--native-payload-calibration-policy', default='none',
                        choices=['none', 'native_measured_attachment_suffix_v1', 'native_measured_attachment_pose_suffix_v2'])
    parser.add_argument('--payload-settling-policy',default='none',choices=['none','shared_payload_settling_v1','shared_payload_settling_reset_v2'])
    from panda_manipulation.settling_disturbance import PROFILES as SETTLING_FAULT_PROFILES,require_profile as require_settling_fault
    parser.add_argument('--settling-disturbance-profile',default='none',choices=['none']+list(SETTLING_FAULT_PROFILES))
    parser.add_argument('--start-scene-admission-policy',default='none',choices=['none','shared_start_scene_admission_v1'])
    parser.add_argument('--verify-workcell-fk',action='store_true')
    parser.add_argument('--native-center-stock-pinch',action='store_true')
    parser.add_argument('--native-model-palm-clearance',action='store_true')
    parser.add_argument('--native-release-midpoints',action='store_true')
    parser.add_argument('--stock-pitch-compensation',action='store_true')
    parser.add_argument('--native-postplan-hold',action='store_true')
    parser.add_argument('--fixed-pad-diagnostic',action='store_true')
    parser.add_argument('--native-source-fault-profile', default='none', choices=['none'] + list(SOURCE_FAULT_PROFILES))
    parser.add_argument('--native-probe-force-profile', default='none', choices=['none', 'probe_down_8n_v1', 'probe_down_16n_v1','probe_down_8n_full_probe_v1'])
    args = parser.parse_args(argv)
    from panda_manipulation.arm_stop_clock import POLICY as STOP_CLOCK_POLICY
    from panda_manipulation.finger_contact_geometry import native_fixed_pad_scope,pad_source_binding
    pad_stop=args.probe_arm_cancellation and args.peer_flat_pad_urdf_sha256 is not None
    if pad_stop:
        try:
            from panda_manipulation.controlled_target_snapshot import load_snapshot
            from panda_manipulation.finger_contact_geometry import require_pad_stop
            require_pad_stop(load_snapshot(args.controlled_target_snapshot_file),args.peer_flat_pad_urdf_sha256,
                scene=args.regression_scene,guarded=bool(args.regression_scene and args.verify_workcell_fk
                    and args.native_services and args.verify_execution_scene and args.require_clean_shutdown
                    and args.owned_execute_trajectory and not args.probe_hand_cancellation and not args.fixed_pad_diagnostic
                    and args.controller_clock_profile and args.separate_rgbd_bridge
                    and args.gripper_execution_policy==BOUNDED_HAND_POLICY and args.hand_release_waveform=='quintic_release_v1'
                    and args.sdk_render_worker_profile=='llvmpipe_workers_8'))
        except (OSError,ValueError,TypeError) as error:parser.error(str(error))
    pad_binding=None
    if args.fixed_pad_diagnostic:
        try:
            if not args.regression_scene:raise ValueError('native fixed pad diagnostic requires a declared scene')
            from panda_manipulation.controlled_target_snapshot import load_snapshot
            if args.controlled_target_snapshot_file:
                pad_binding=pad_source_binding(load_snapshot(args.controlled_target_snapshot_file))
            native_fixed_pad_scope(args.regression_scene,args.peer_flat_pad_urdf_sha256,
                guarded=(args.native_center_stock_pinch and args.native_postplan_hold and args.stock_pitch_compensation
                    and args.native_release_midpoints and args.verify_workcell_fk and not args.probe_arm_cancellation
                    and not args.probe_hand_cancellation and args.separate_rgbd_bridge
                    and args.sdk_render_worker_profile=='llvmpipe_workers_8'),
                hand=args.gripper_execution_policy,release=args.hand_release_waveform,binding=pad_binding)
        except (OSError,ValueError) as error:parser.error(str(error))
    if args.peer_flat_pad_urdf_sha256 is not None and not (
            re.fullmatch('[0-9a-f]{64}',args.peer_flat_pad_urdf_sha256) and args.native_services and args.require_clean_shutdown
            and (pad_stop or args.observe_physical_trace and args.observe_home_feedback and args.observe_transfer_rotation)
            and args.owned_execute_trajectory and args.verify_execution_scene and args.regression_scene
            and args.controlled_target_snapshot_file and (pad_stop or args.placement_goal_xy is not None)):
        parser.error('flat-pad peer requires an explicit hash, controlled scene and full native observers')
    try:
        require_settling_fault(args.settling_disturbance_profile,args.payload_settling_policy,
            args.debug_native_task or args.debug_move_group or args.debug_gazebo or args.probe_hand_cancellation
            or args.probe_arm_cancellation or args.native_probe_force_profile!='none'
            or args.native_source_fault_profile!='none' or args.computation_budget_fault_profile!='none')
        if args.settling_disturbance_profile!='none' and not (
                args.native_services and args.require_clean_shutdown and args.owned_execute_trajectory
                and args.observe_home_feedback and args.observe_physical_trace
                and args.native_payload_calibration_policy=='native_measured_attachment_pose_suffix_v2'):
            raise ValueError('settling disturbance requires guarded native physical execution')
    except ValueError as error:parser.error(str(error))
    if args.native_calibration_refresh_policy!='none' and not (
            args.native_payload_calibration_policy=='native_measured_attachment_pose_suffix_v2'
            and args.payload_settling_policy=='shared_payload_settling_reset_v2'
            and args.computation_budget_policy=='shared_task_computation_budget_v1'
            and args.numeric_limits_policy=='shared_planning_numeric_limits_v1'
            and args.command_clearance_policy=='phase_world_clearance_v1'
            and args.native_services and args.require_clean_shutdown and args.owned_execute_trajectory
            and args.observe_home_feedback and args.observe_physical_trace
            and not (args.probe_hand_cancellation or args.probe_arm_cancellation or args.debug_gazebo
                or args.debug_move_group or args.debug_native_task or args.native_probe_force_profile!='none'
                or args.native_source_fault_profile!='none' or args.computation_budget_fault_profile!='none'
                or args.settling_disturbance_profile!='none')):
        parser.error('refresh is an explicit guarded native full-pose diagnostic without other faults')
    if args.calibration_refresh_stress_profile!='none' and (args.native_calibration_refresh_policy=='none' or args.placement_goal_xy is None):
        parser.error('controlled calibration stress requires explicit refresh and admitted object goal')
    if args.observe_calibration_contact and (args.native_calibration_refresh_policy=='none' or args.placement_goal_xy is None):
        parser.error('passive contact observation requires guarded refresh and an admitted object goal')
    if args.payload_settling_policy!='none' and (args.native_payload_calibration_policy!='native_measured_attachment_pose_suffix_v2'
            or args.computation_budget_policy=='none'):
        parser.error('payload settling requires full pose calibration and shared computation budget')
    from panda_manipulation import sensor_runtime
    if args.sensor_implementation is not None and (not args.native_services or not args.require_clean_shutdown
            or args.debug_gazebo or args.debug_move_group or args.debug_native_task):
        parser.error('sensor identity capture requires untraced strict native lifecycle')
    bounded = args.gripper_execution_policy == BOUNDED_HAND_POLICY
    bounded_stop=(bounded and args.probe_arm_cancellation and args.sdk_render_worker_profile=='llvmpipe_workers_8'
                  and args.hand_release_waveform=='quintic_release_v1'
                  and args.regression_scene in {s['scene_id'] for s in regression_scene.scenes('fixed')})
    if args.hand_release_waveform!='linear' and not (bounded and args.regression_scene):
        parser.error('native release waveform study requires a declared bounded task')
    if args.sdk_render_worker_profile!='stock' and not (
            bounded and args.hand_release_waveform=='quintic_release_v1'
            and (bounded_stop or isinstance(args.regression_scene,str)
                 and args.regression_scene.startswith(('obstacle.','fixed.','random.')))):
        parser.error('native raster profile requires a guarded declared task with the quintic release')
    clock_record = effort_inputs = bridge_partition = None
    if bounded or args.controller_clock_profile or args.separate_rgbd_bridge:
        if not (bounded and args.controller_clock_profile and args.separate_rgbd_bridge
                and args.sensor_implementation and args.controlled_target_snapshot_file
                and args.native_services and args.require_clean_shutdown and args.owned_execute_trajectory
                and (bounded_stop or args.observe_home_feedback and args.observe_physical_trace and args.stock_pitch_compensation)
                and args.verify_execution_scene and args.payload_contact_policy == CONTACT_POLICY
                and args.computation_budget_policy == 'shared_task_computation_budget_v1'
                and not (args.probe_hand_cancellation or args.probe_arm_cancellation and not bounded_stop
                         or args.computation_budget_fault_profile != 'none' or args.native_probe_force_profile != 'none'
                         or args.native_source_fault_profile != 'none' or args.settling_disturbance_profile != 'none'
                         or args.calibration_refresh_stress_profile != 'none')):
            parser.error('bounded native capture requires controlled RGB-D, guarded execution, pinned clock and split bridge')
        import controller_clock_diagnostic as clock
        from ament_index_python.packages import get_package_share_directory
        from panda_manipulation.rgbd_bridge_partition import partition
        try:
            clock_record = clock.freeze(args.controller_clock_profile)
            effort_inputs = TaskEffortRuntime.load_inputs()
            bridge_yaml = Path(get_package_share_directory('panda_manipulation')) / 'config/gazebo_bridge.yaml'
            bridge_partition = partition(bridge_yaml.read_bytes())[2]
        except (OSError, ValueError, TypeError, KeyError, ET.ParseError) as error:
            parser.error(str(error))
    try:
        regression_scene.require_capture_options(args.regression_scene,args.sensor_implementation,args.sensor_binding,
            controlled=True,snapshot_file=args.controlled_target_snapshot_file,geometry=args.task_geometry_policy,
            admission=args.start_scene_admission_policy)
        if args.simulation_pacing_profile and not (bounded and args.peer_flat_pad_urdf_sha256
                and (args.fixed_pad_diagnostic and pad_binding or pad_stop)):
            raise ValueError('paced native execution requires a guarded flat-pad task or stop')
        if args.control_bridge_exit_policy and not (bounded and args.peer_flat_pad_urdf_sha256
                and (args.fixed_pad_diagnostic and pad_binding or pad_stop) and args.separate_rgbd_bridge
                and args.native_services and args.require_clean_shutdown and not args.debug_gazebo
                and not args.debug_native_task and not args.debug_move_group):
            raise ValueError('ordered candidate exit requires an uninstrumented native flat-pad task or stop')
        base_world,scene_binding=regression_scene.prepare_world(physics.DEFAULT_WORLD_PATH.read_bytes(),
            args.regression_scene,pacing=args.simulation_pacing_profile,target_pose=args.target_pose_acquisition_profile)
        world_bytes,world_binding,sensor_binding,sensor_before=sensor_runtime.prepare_capture_sensor(
            ROOT,base_world,args.sensor_implementation,args.sensor_binding)
    except (OSError,ValueError) as error:parser.error(str(error))
    if args.command_clearance_policy!='none' and (not args.owned_execute_trajectory or args.numeric_limits_policy=='none'):
        parser.error('command distances require guarded owned numeric execution')
    transfer_wall_fit_profile=(args.simulation_pacing_profile or 'none') if args.fixed_pad_diagnostic else 'none'
    if args.owned_execute_trajectory and (not args.native_services or not args.require_clean_shutdown):
        parser.error('owned execution capability requires isolated native lifecycle capture')
    if args.probe_arm_cancellation and (not args.owned_execute_trajectory or args.numeric_limits_policy=='none'
            or args.observe_home_feedback or args.probe_hand_cancellation or args.native_probe_force_profile!='none'
            or args.native_source_fault_profile!='none' or args.computation_budget_fault_profile!='none'):
        parser.error('native arm probe requires owned capability/numeric profile and no home/other fault')
    if args.numeric_limits_policy!='none' and (args.timeout_s!=240. or args.computation_budget_policy=='none'
            or args.native_recovery_policy=='none'):parser.error('numeric limits require explicit 240 s deadline, cumulative budget and measured recovery')
    if args.computation_budget_fault_profile!='none' and (args.computation_budget_policy=='none'
            or args.native_probe_force_profile!='none' or args.native_source_fault_profile!='none' or args.probe_hand_cancellation):
        parser.error('pre-command budget fault requires shared allowance without force/source/cancel injection')
    if args.computation_budget_policy!='none' and (args.arm_timing_policy=='none' or not args.native_services
            or args.start_scene_admission_policy=='none' or not args.controlled_target_snapshot_file
            or args.debug_native_task or args.debug_gazebo or args.debug_move_group):
        parser.error('computation budget requires untraced guarded controlled native shared execution')
    if args.debug_gazebo and (args.debug_native_task or args.debug_move_group or not args.native_services):
        parser.error('Gazebo debugger requires native simulation and one debugger target')
    if args.debug_gazebo and (shutil.which('gdb') is None or not (ROOT/'scripts/diagnostics/gazebo_shutdown.gdb').is_file()):
        parser.error('Gazebo debugger requires local gdb and the tracked command script')
    if args.debug_native_task and (args.debug_move_group or not args.native_services):
        parser.error('native-task debugger requires native simulation and cannot share the MoveGroup debugger')
    if args.debug_native_task and (shutil.which('gdb') is None or not (ROOT/'scripts/diagnostics/native_task.gdb').is_file()):
        parser.error('native-task debugger requires local gdb and the tracked command script')
    if not math.isfinite(args.timeout_s) or not 60 <= args.timeout_s <= 300:
        parser.error('timeout must be finite and between 60 and 300 seconds')
    if args.debug_move_group and shutil.which('gdb') is None:
        parser.error('debug-move-group requires locally installed gdb')
    build_before = None
    controlled_snapshot=None
    if args.controlled_target_snapshot_file:
        from panda_manipulation.controlled_target_snapshot import load_snapshot
        controlled_snapshot=load_snapshot(args.controlled_target_snapshot_file)
        if args.task_geometry_policy=='legacy' or controlled_snapshot['body']['world_sha256']!=hashlib.sha256(world_bytes).hexdigest():
            parser.error('controlled target requires exact-world explicit nominal geometry')
    force_capture = args.native_probe_force_profile != 'none'
    if args.start_scene_admission_policy != 'none' and controlled_snapshot is None:
        parser.error('initial admission requires controlled RGB-D input')
    recovery_capture = args.native_recovery_policy != 'none'
    source_fault_capture = args.native_source_fault_profile != 'none'
    if source_fault_capture and (not recovery_capture or args.native_probe_force_profile != 'probe_down_8n_v1'):
        parser.error('source fault capture requires bounded native recovery and the actual 8 N failed-probe profile')
    failed_probe_capture = force_capture and not recovery_capture
    if recovery_capture and args.native_lift_probe_policy != LIFT_PROBE_POLICY:
        parser.error('native recovery requires the measured probe')
    if (args.native_lift_probe_policy != 'none' and args.payload_contact_policy != CONTACT_POLICY
            or failed_probe_capture and args.native_lift_probe_policy != LIFT_PROBE_POLICY):
        parser.error('native probe and force captures require guarded shared contacts and the measured probe policy')
    if args.payload_contact_policy != 'legacy' and not args.verify_execution_scene:
        parser.error('shared payload contacts require the scene readback guard')
    if args.verify_execution_scene and (not args.native_services or not args.require_clean_shutdown
            or not scene_guard_observation_supported(args) or args.probe_hand_cancellation
            or args.gripper_execution_policy not in (HAND_EXECUTION_POLICY, BOUNDED_HAND_POLICY)
            or args.gripper_command_policy != 'shared_hand_goals_v1' or args.grasp_candidate_policy != 'shared_palm_v1'):
        parser.error('scene guard capture requires native services, clean shutdown, home feedback and shared policies')
    if args.probe_hand_cancellation and (not args.native_services or not args.require_clean_shutdown
            or args.observe_home_feedback or args.gripper_execution_policy != HAND_EXECUTION_POLICY
            or args.gripper_command_policy != 'shared_hand_goals_v1'
            or args.grasp_candidate_policy != 'shared_palm_v1'):
        parser.error('native cancel probe requires native services, clean shutdown, shared policies and no home observer')
    if args.gripper_execution_policy != 'legacy' and args.gripper_command_policy != 'shared_hand_goals_v1':
        parser.error('shared hand execution requires explicit shared hand goals')
    if args.gripper_command_policy != 'legacy':
        if args.grasp_candidate_policy != 'shared_palm_v1':
            parser.error('shared hand goals require shared palm candidates')
        dirty = subprocess.check_output(['git', '-c', f'safe.directory={ROOT}', 'status', '--porcelain'], cwd=ROOT, text=True)
        if dirty.strip():
            parser.error('commit source before the shared hand development capture')
        from run_conditioning_single_copy import read_build_profile
        targets = ('mtc_manipulation_smoke', 'recovery_admission_audit') if args.native_lift_probe_policy != 'none' else ('mtc_manipulation_smoke',)
        if source_fault_capture:
            targets += ('native_source_fault_fixture',)
        build_before = bind_native_build_binary(read_build_profile(target_names=targets))
    out = args.output_dir.resolve()
    source_commit=subprocess.check_output(['git','-c',f'safe.directory={ROOT}','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    try:
        regression_scene.require_task_input(args.regression_scene,controlled_snapshot,world_bytes,source_commit)
    except (ValueError,KeyError,TypeError) as error:parser.error(str(error))
    out.mkdir(parents=True, exist_ok=False)
    manifest = physics.benchmark_source_manifest()
    if args.debug_native_task or args.debug_gazebo:
        path=debugger_profile('gazebo' if args.debug_gazebo else 'native_task')[2]
        manifest['files'][path.relative_to(ROOT).as_posix()]=hashlib.sha256(path.read_bytes()).hexdigest()
    for path in (Path(__file__), ROOT / 'scripts/run_mtc_plan_smoke.py', ROOT / 'scripts/check_ros_graph_smoke.py',
                 ROOT / 'scripts/normalize_native_install.cmake'):
        manifest['files'][path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    if build_before is not None:
        for relative in ('scripts/run_conditioning_single_copy.py', 'scripts/run_conditioning_ablation.py'):
            manifest['files'][relative] = hashlib.sha256((ROOT / relative).read_bytes()).hexdigest()
    if bounded:
        relative = 'scripts/controller_clock_diagnostic.py'
        manifest['files'][relative] = hashlib.sha256((ROOT / relative).read_bytes()).hexdigest()
    combined = hashlib.sha256()
    for name, digest in sorted(manifest['files'].items()):
        combined.update(name.encode() + b'\0' + digest.encode() + b'\n')
    manifest['sha256'] = combined.hexdigest()
    write_json(out / 'source_manifest.json', manifest)
    (out / 'world.sdf').write_bytes(world_bytes)
    from panda_manipulation.owned_execution_identity import execution_files
    execution_before = execution_files(ROOT) if args.owned_execute_trajectory else None
    environment = physics.isolated_trial_environment(0)
    if sensor_before is not None:environment=sensor_runtime.sensor_environment(environment,sensor_before['selected_sensor'])
    observe_maps = None
    if bounded:
        def observe_maps(lines):
            from panda_manipulation.native_hand_effort_readback import runtime_maps
            return dict(controller_clock=clock.observe_maps(clock_record, lines),
                        bounded_hand=runtime_maps(lines, effort_inputs))
    sensor_observer = (sensor_runtime.SensorRuntimeObserver(sensor_before, observe_maps=observe_maps,
                       worker_profile=args.sdk_render_worker_profile)
                       if sensor_before is not None else None)
    os.environ.update({key: environment[key] for key in ('ROS_DOMAIN_ID', 'GZ_PARTITION')})
    placement_goal=None
    if args.placement_goal_xy is not None:
        if args.task_geometry_policy!='shared_nominal_geometry_v1' or args.grasp_candidate_policy!='shared_palm_v1':
            raise ValueError('explicit object goal requires shared upright geometry/candidates')
        from panda_manipulation.object_placement_goal import admit
        placement_goal=admit(out/'world.sdf',ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro',args.placement_goal_xy)
    write_json(out / 'experiment_config.json', {
        'scope': 'development smoke, not formal acceptance', 'source_sha256': manifest['sha256'],
        **(dict(finger_contact_profile='flat_pad_v1',peer_flat_pad_urdf_sha256=args.peer_flat_pad_urdf_sha256)
           if args.peer_flat_pad_urdf_sha256 else {}),
        **({'fixed_pad_diagnostic':True} if args.fixed_pad_diagnostic else {}),
        **({'control_bridge_exit_policy':args.control_bridge_exit_policy} if args.control_bridge_exit_policy else {}),
        **({'stop_clock_alignment_policy':STOP_CLOCK_POLICY} if args.probe_arm_cancellation else {}),
        'runtime_package_versions': execution_runtime_versions(),
        'timeout_s': args.timeout_s, 'place_position': placement_goal['object_center'] if placement_goal else [0.45, -0.08, 0.041],
        'require_clean_shutdown': args.require_clean_shutdown,
        'early_native_failure_policy': EARLY_FAILURE_POLICY,
        'capture_log_policy': LOG_POLICY,
        'debug_move_group': args.debug_move_group,
        'debug_native_task': args.debug_native_task,
        'debug_gazebo':args.debug_gazebo,
        'debugger_observer_interference': args.debug_native_task or args.debug_gazebo or args.debug_move_group,
        'debugger_version': subprocess.check_output(['gdb','--version'],text=True,timeout=5).splitlines()[0]
            if args.debug_native_task or args.debug_gazebo or args.debug_move_group else None,
        'native_services': args.native_services,
        'observe_home_feedback': args.observe_home_feedback,
        'gripper_execution_policy': args.gripper_execution_policy,
        'hand_release_waveform': args.hand_release_waveform,
        **({'sdk_render_worker_profile':args.sdk_render_worker_profile}
           if args.sdk_render_worker_profile!='stock' else {}),
        **(dict(controller_clock_diagnostic=clock_record, bounded_hand_installed_inputs=effort_inputs,
                rgbd_bridge_partition=bridge_partition) if bounded else {}),
        'grasp_candidate_policy': args.grasp_candidate_policy,
        'gripper_command_policy': args.gripper_command_policy,
        'probe_hand_cancellation': args.probe_hand_cancellation,
        'probe_arm_cancellation':args.probe_arm_cancellation,
        'owned_execute_trajectory':args.owned_execute_trajectory,
        'owned_execution_files_before':execution_before,
        'sensor_implementation':args.sensor_implementation,'sensor_binding':sensor_binding,
        'sensor_world_binding':world_binding,'selected_sensor_runtime_before':sensor_before,
        'base_world_sha256':hashlib.sha256(base_world).hexdigest(),'regression_scene':scene_binding,
        'command_clearance_policy':args.command_clearance_policy,
        'verify_execution_scene': args.verify_execution_scene,
        'payload_contact_policy': args.payload_contact_policy,
        'native_lift_probe_policy': args.native_lift_probe_policy,
        'native_probe_force_profile': args.native_probe_force_profile,
        'native_recovery_completed': False,
        'native_recovery_policy': args.native_recovery_policy,
        'task_geometry_policy': args.task_geometry_policy,
        'controlled_target_snapshot': controlled_snapshot,
        'start_scene_admission_policy': args.start_scene_admission_policy,
        'verify_workcell_fk':args.verify_workcell_fk,
        'native_center_stock_pinch':args.native_center_stock_pinch,
        'native_model_palm_clearance':args.native_model_palm_clearance,
        'native_release_midpoints':args.native_release_midpoints,
        'observer_teardown_policy':'post_launch_observer_teardown_v1',
        'controller_gate_policy':'split_preplan_dispatch_v1' if args.stock_pitch_compensation else 'usual',
        'controller_start_order':'serial_broadcaster_arm_hand' if args.stock_pitch_compensation else 'parallel',
        **({'serial_controller_load_policy': LOAD_POLICY} if args.stock_pitch_compensation else {}),
        'stock_pitch_compensation':args.stock_pitch_compensation,
        'native_postplan_hold':args.native_postplan_hold,
        'observe_physical_trace': args.observe_physical_trace,
        'observe_transfer_rotation': args.observe_transfer_rotation,
        'grasp_selection_policy': args.grasp_selection_policy,
        'arm_timing_policy': args.arm_timing_policy,
        'computation_budget_policy':args.computation_budget_policy,
        'numeric_limits_policy':args.numeric_limits_policy,
        **({'native_transfer_wall_fit_profile':transfer_wall_fit_profile} if transfer_wall_fit_profile!='none' else {}),
        'computation_budget_fault_profile':args.computation_budget_fault_profile,
        'native_payload_calibration_policy': args.native_payload_calibration_policy,
        'payload_settling_policy':args.payload_settling_policy,
        'settling_disturbance_profile':args.settling_disturbance_profile,
        'native_source_fault_profile': args.native_source_fault_profile,
        'post_terminal_observer': 'source_fault_stationarity' if source_fault_capture else 'existing_policy_observer',
        'native_preclose_approach_policy': NATIVE_PRECLOSE_POLICY if args.payload_contact_policy != 'legacy' else 'none',
        'scene_readback_scope': 'target payload ownership, box transform, touch links and named ACM; not other geometry',
        'probe_trigger': ARM_PROBE_SPEC if args.probe_arm_cancellation else PROBE_SPEC if args.probe_hand_cancellation else None,
        'expected_task_state': 'FAILED' if args.probe_hand_cancellation or args.probe_arm_cancellation or failed_probe_capture or source_fault_capture else 'SUCCESS',
        'task_failure_promoted': False,
        'build_profile_before': build_before,
        'launch_sigterm_timeout_s': 30 if args.debug_move_group else 5,
        'debugger_version': subprocess.run(['gdb', '--version'], check=True, text=True,
                                          capture_output=True, timeout=5).stdout.splitlines()[0]
                            if args.debug_move_group else None,
        'minimum_lift_m': 0.05, 'place_tolerance_m': 0.05, 'maximum_tilt_deg': 15.0,
        'maximum_pose_receipt_age_s': 0.5, 'physical_trace_sample_period_s': 0.05,
        'target_orientation_policy': 'known upright box, visual center only',
        'vision_bias_policy': 'existing simulation-calibrated RGB-D offsets',
        'world_sha256': hashlib.sha256((out / 'world.sdf').read_bytes()).hexdigest(),
        'isolation': {key: environment[key] for key in ('ROS_DOMAIN_ID', 'GZ_PARTITION')},
        'source_commit': subprocess.run(['git', '-c', f'safe.directory={ROOT}', 'rev-parse', 'HEAD'],
                                       cwd=ROOT, check=True, text=True, capture_output=True).stdout.strip(),
    })
    if placement_goal is not None:
        config=json.loads((out/'experiment_config.json').read_text())
        config['explicit_object_placement_goal']=placement_goal
        write_json(out/'experiment_config.json',config)
    if args.native_calibration_refresh_policy!='none':
        config=json.loads((out/'experiment_config.json').read_text())
        config.update(native_calibration_refresh_policy=args.native_calibration_refresh_policy,
                      scope='explicit unapplied-suffix refresh diagnostic; never old qualification')
        write_json(out/'experiment_config.json',config)
    if args.calibration_refresh_stress_profile!='none':
        config=json.loads((out/'experiment_config.json').read_text())
        config.update(calibration_refresh_stress_profile=args.calibration_refresh_stress_profile,
            controlled_intervention=True,scope='controlled calibration stress diagnostic; never natural reliability or qualification')
        write_json(out/'experiment_config.json',config)
    if args.observe_calibration_contact:
        from panda_manipulation.calibration_contact_observer import Capture, POLICY as CONTACT_OBSERVER_POLICY, SCOPE as CONTACT_OBSERVER_SCOPE
        config=json.loads((out/'experiment_config.json').read_text())
        config.update(observe_calibration_contact=True,calibration_contact_observer_policy=CONTACT_OBSERVER_POLICY,
                      calibration_contact_base_scope=config['scope'],scope=CONTACT_OBSERVER_SCOPE)
        write_json(out/'experiment_config.json',config)
    import rclpy
    from geometry_msgs.msg import Pose
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    rclpy.init()
    from rclpy.parameter import Parameter
    node = rclpy.create_node('mtc_execution_evidence_collector',
                            parameter_overrides=[Parameter('use_sim_time', value=True)])
    started = time.monotonic()
    result, validation, samples, joints = {}, {}, [], []
    received_at = None
    joint_received_at = None
    invalid_pose = False
    early_native_failure = None
    home_report = stop_report = rollback_report = recovery_report = source_report = None
    home_observer = NativeHomeObserver() if args.observe_home_feedback and not failed_probe_capture and not source_fault_capture else None
    rollback_observer = RollbackStationarityObserver() if failed_probe_capture else None
    recovery_observer = RollbackStationarityObserver() if recovery_capture and force_capture and not source_fault_capture else None
    source_observer = RollbackStationarityObserver() if source_fault_capture else None
    recovery_checkpoint = {}
    contact_observer = Capture() if args.observe_calibration_contact else None
    contact_report = None
    def passive(stream,message):
        if contact_observer is None or contact_observer.finished:return
        from rosidl_runtime_py.convert import message_to_ordereddict
        try:
            data=(json.loads(message.data) if stream in ('progress','disturbance') else message_to_ordereddict(message))
            contact_observer.observe(stream,data,time.monotonic(),node.get_clock().now().nanoseconds)
        except (ValueError,TypeError,KeyError,OverflowError) as error:
            contact_observer.errors.append('message conversion: '+str(error));contact_observer.finished=True
    stop_observer = (NativeArmStopObserver(clock_aligned=True) if args.probe_arm_cancellation else
                     NativeHandStopObserver() if args.probe_hand_cancellation else None)

    def terminal(message, target, observe_home=False):
        try:
            payload = json.loads(message.data)
            if payload.get('final_state') in ('SUCCESS', 'FAILED'):
                if not target:
                    target.update(payload)
                    if observe_home and home_observer is not None:
                        home_observer.on_result(payload, time.monotonic())
                    if observe_home and stop_observer is not None:
                        stop_observer.on_result(payload, time.monotonic())
                    if observe_home and rollback_observer is not None:
                        rollback_observer.on_result(payload, time.monotonic())
                    if observe_home and source_observer is not None:
                        source_observer.on_result(payload, time.monotonic())
        except (ValueError, AttributeError):
            pass

    def pose(message):
        passive('pose',message)
        nonlocal received_at, invalid_pose
        received_at = time.monotonic()
        position = [message.position.x, message.position.y, message.position.z]
        orientation = [message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w]
        if not finite_numbers(position, 3) or not finite_numbers(orientation, 4):
            invalid_pose = True
            return
        elapsed = received_at - started
        if not samples or elapsed - samples[-1]['elapsed_s'] >= 0.05:
            samples.append({'elapsed_s': elapsed, 'position': position, 'orientation': orientation})

    def joint(message):
        passive('joints',message)
        nonlocal joints, joint_received_at
        joint_received_at = time.monotonic()
        if home_observer is not None:
            home_observer.on_joint(message, joint_received_at)
        if stop_observer is not None:
            if args.probe_arm_cancellation:stop_observer.on_joint(message,joint_received_at)
            else:stop_observer.on_joint(message,joint_received_at,node.get_clock().now().nanoseconds*1e-9)
        if rollback_observer is not None:
            rollback_observer.on_joint(message, joint_received_at, node.get_clock().now().nanoseconds * 1e-9)
        if recovery_observer is not None:
            recovery_observer.on_joint(message, joint_received_at, node.get_clock().now().nanoseconds * 1e-9)
        if source_observer is not None:
            source_observer.on_joint(message, joint_received_at, node.get_clock().now().nanoseconds * 1e-9)
        values = dict(zip(message.name, message.position))
        names = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
        joints = [values[name] for name in names] if all(name in values for name in names) else []

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    recovery_ack_publisher = node.create_publisher(String, '/native_recovery_stationarity', qos) if recovery_observer is not None else None
    node.create_subscription(String, '/mtc_plan_result', lambda message: terminal(message, result, True), qos)
    node.create_subscription(String, '/gazebo_pick_validation', lambda message: terminal(message, validation), qos)
    budget_fault_stop={}
    if args.computation_budget_fault_profile!='none':
        node.create_subscription(String,'/computation_budget_fault_stop',lambda message:terminal(message,budget_fault_stop),qos)
    node.create_subscription(Pose, '/gazebo/target_pose', pose, qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', joint, qos_profile_sensor_data)
    if args.probe_arm_cancellation:
        from panda_manipulation.arm_stop_clock import subscribe_clock
        subscribe_clock(node,lambda m:stop_observer.on_clock(m,time.monotonic()))
    if contact_observer is not None:
        from ros_gz_interfaces.msg import Contacts
        node.create_subscription(Contacts,'/gazebo/target_cube/contacts',lambda m:passive('contacts',m),qos_profile_sensor_data)
        node.create_subscription(String,'/pick_demo_state',lambda m:passive('progress',m),qos)
        node.create_subscription(String,'/physical_disturbance_event',lambda m:passive('disturbance',m),10)
    def checkpoint(message):
        try:
            payload = json.loads(message.data)
            if (isinstance(payload, dict) and not recovery_checkpoint and recovery_observer is not None
                    and not lift_probe_errors(payload, failed=True, pending=True)):
                recovery_checkpoint.update(payload)
                recovery_observer.on_result(payload, time.monotonic())
        except (ValueError, TypeError):
            pass
    node.create_subscription(String, '/native_recovery_checkpoint', checkpoint, qos)
    command = launch_command(out, args.debug_move_group, args.native_services,
                             args.grasp_candidate_policy, args.gripper_command_policy, args.gripper_execution_policy,
                             args.probe_hand_cancellation, args.verify_execution_scene, args.payload_contact_policy,
                             args.native_lift_probe_policy, args.native_probe_force_profile, args.native_recovery_policy,
                             args.native_source_fault_profile, args.task_geometry_policy, args.controlled_target_snapshot_file,
                             args.start_scene_admission_policy,
                             str(out/'validator_physical_pose_trace.json') if args.observe_physical_trace else '',
                             args.observe_transfer_rotation,args.grasp_selection_policy,args.arm_timing_policy,
                             args.native_payload_calibration_policy,args.debug_native_task,args.debug_gazebo,args.computation_budget_policy,
                             args.computation_budget_fault_profile,args.numeric_limits_policy,
                             args.probe_arm_cancellation,args.owned_execute_trajectory,args.command_clearance_policy,
                             payload_settling_policy=args.payload_settling_policy,
                             settling_disturbance_profile=args.settling_disturbance_profile,
                             placement_goal_xy=args.placement_goal_xy,native_calibration_refresh_policy=args.native_calibration_refresh_policy,
                             calibration_refresh_stress_profile=args.calibration_refresh_stress_profile,
                             peer_flat_pad_urdf_sha256=args.peer_flat_pad_urdf_sha256,verify_workcell_fk=args.verify_workcell_fk,
                             native_center_stock_pinch=args.native_center_stock_pinch,native_model_palm_clearance=args.native_model_palm_clearance,
                             native_release_midpoints=args.native_release_midpoints,stock_pitch_compensation=args.stock_pitch_compensation,
                             native_postplan_hold=args.native_postplan_hold,separate_rgbd_bridge=args.separate_rgbd_bridge,
                             fixed_pad_scene=args.regression_scene if args.fixed_pad_diagnostic else '',
                             pad_binding=pad_binding,
                             pad_stop=pad_stop,
                             hand_release_waveform=args.hand_release_waveform,
                             sdk_render_worker_profile=args.sdk_render_worker_profile,
                             transfer_wall_fit_profile=transfer_wall_fit_profile)
    cleanup = {}
    from panda_manipulation.observer_teardown import observer_teardown
    clock_scope = clock.isolated_child_environment(environment, clock_record) if bounded else nullcontext(environment)
    with clock_scope as environment, observer_teardown(out,node.destroy_node,rclpy.try_shutdown), NativeCaptureLog(out/'launch_raw.log') as log:
        live_log=log.path
        process = subprocess.Popen(command, cwd=ROOT, env=environment, stdout=log.stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while time.monotonic() - started < args.timeout_s:
                rclpy.spin_once(node, timeout_sec=0.1)
                if sensor_observer is not None:
                    sensor_observer.tick(live_log,process.pid,environment,time.monotonic())
                    if sensor_observer.errors:break
                if result.get('final_state')=='FAILED' and early_failure_observation_supported(args):
                    receipt=owned_precommand_failure(live_log.read_text(),result)
                    if receipt is not None:
                        early_native_failure=dict(receipt,observed_monotonic_s=time.monotonic(),
                                                  capture_elapsed_s=time.monotonic()-started)
                        break
                home_report = home_observer.tick(time.monotonic()) if home_observer is not None else None
                stop_report = stop_observer.tick(time.monotonic()) if stop_observer is not None else None
                rollback_report = rollback_observer.tick(time.monotonic()) if rollback_observer is not None else None
                recovery_report = recovery_observer.tick(time.monotonic()) if recovery_observer is not None else None
                source_report = source_observer.tick(time.monotonic()) if source_observer is not None else None
                if recovery_report is not None and recovery_report['final_state'] == 'SUCCESS':
                    acknowledgment = String()
                    acknowledgment.data = json.dumps(dict(policy=RECOVERY_POLICY,
                        opened_monotonic_s=recovery_checkpoint['native_recovery_rollback']['admission']['opened_monotonic_s'],
                        stationarity=recovery_report), allow_nan=False)
                    recovery_ack_publisher.publish(acknowledgment)
                if (result and validation and (home_observer is None or home_report is not None)
                        and (stop_observer is None or stop_report is not None)
                        and (rollback_observer is None or rollback_report is not None)
                        and (source_observer is None or source_report is not None)
                        and not recovery_wait_required(result,recovery_observer,recovery_report)
                        and (args.computation_budget_fault_profile=='none' or budget_fault_stop)):
                    break
                if process.poll() is not None:
                    break
            age = math.inf if received_at is None else time.monotonic() - received_at
            joint_age = math.inf if joint_received_at is None else time.monotonic() - joint_received_at
            if source_observer is not None:
                source_report = source_observer.finish(time.monotonic())
                from moveit_msgs.srv import GetPlanningScene
                authority = {}
                client = node.create_client(GetPlanningScene, '/get_planning_scene')
                acquired_at = time.monotonic()
                if client.wait_for_service(timeout_sec=2.):
                    request = GetPlanningScene.Request()
                    request.components.components = 1023
                    response = client.call_async(request)
                    rclpy.spin_until_future_complete(node, response, timeout_sec=max(0., 2.-(time.monotonic()-acquired_at)))
                    if response.done() and response.result() is not None:
                        completed_at = time.monotonic()
                        authority = dict(components=1023, requested_monotonic_s=acquired_at,
                            received_monotonic_s=completed_at, wall_s=completed_at-acquired_at,
                            scene_write=False, controller_command=False, **authority_representation(response.result().scene))
                    else:
                        client.remove_pending_request(response)
                node.destroy_client(client)
                logs = live_log.read_text().splitlines()
                events = fixture_events(logs)
                from panda_manipulation.shared_recovery import disturbance_events
                disturbance = disturbance_events(logs)
                errors = source_fault_errors(result, args.native_source_fault_profile, source_report, validation,
                                             events, authority, disturbance)
                write_json(out/'source_fault_stationarity.json', source_report)
                write_json(out/'source_fault_fixture.json', events)
                write_json(out/'source_fault_authority.json', authority)
                write_json(out/'disturbance_events.json', disturbance)
            elif rollback_observer is not None:
                rollback_report = rollback_observer.finish(time.monotonic())
                errors = lift_probe_errors(result, failed=True) + rollback_report['errors']
                if validation.get('final_state') == 'SUCCESS':
                    errors.append('failed native task was incorrectly promoted by physical validation')
                elif validation.get('final_state') != 'FAILED':
                    errors.append('failed native task physical-validation terminal evidence missing')
                from panda_manipulation.shared_recovery import disturbance_events, disturbance_lifecycle_errors
                events = disturbance_events(live_log.read_text().splitlines())
                errors.extend(disturbance_lifecycle_errors(events, args.native_probe_force_profile))
                probes = result.get('native_payload_probe_observations', [])
                try:
                    bound = (len(probes) == 1 and len(events) == 3
                             and probes[0]['started_monotonic_s']*1e9 <= events[0]['monotonic_ns']
                             < events[2]['monotonic_ns'] <= probes[0]['evaluated_monotonic_s']*1e9)
                except (KeyError, TypeError, IndexError):
                    bound = False
                if not bound:
                    errors.append('native real wrench did not bind the measured failed probe')
                write_json(out / 'rollback_stationarity.json', rollback_report)
                write_json(out / 'disturbance_events.json', events)
            elif stop_observer is not None:
                stop_report = stop_observer.finish(time.monotonic())
                errors = (native_arm_cancel_errors if args.probe_arm_cancellation else native_cancel_errors)(result, stop_report, validation)
                write_json(out / ('arm_stop_feedback.json' if args.probe_arm_cancellation else 'hand_stop_feedback.json'), stop_report)
            else:
                errors = execution_errors(result, validation, samples, age, joints, joint_age)
            if recovery_capture and not source_fault_capture and not args.probe_arm_cancellation:
                recovery_report = recovery_observer.finish(time.monotonic()) if recovery_observer is not None else None
                errors.extend(recovery_errors(result, recovery_checkpoint or None, recovery_report, disturbed=force_capture))
                write_json(out / 'recovery_checkpoint.json', recovery_checkpoint)
                write_json(out / 'recovery_stationarity.json', recovery_report)
                if force_capture:
                    from panda_manipulation.shared_recovery import disturbance_events, disturbance_lifecycle_errors,disturbance_probe_window_errors
                    events = disturbance_events(live_log.read_text().splitlines())
                    errors.extend(disturbance_lifecycle_errors(events, args.native_probe_force_profile))
                    try:
                        first = result['native_recovery_original']['native_payload_probe_observations'][0]
                        opened=result['native_recovery_original']['native_recovery_rollback']['admission']['opened_monotonic_s']
                        if disturbance_probe_window_errors(events,first,args.native_probe_force_profile,opened):
                            errors.append('native recovery disturbance does not bind the first failed probe')
                    except (KeyError, TypeError, IndexError):
                        errors.append('native recovery failed-probe disturbance evidence missing')
                    write_json(out / 'disturbance_events.json', events)
            if placement_goal is not None:
                from panda_manipulation.object_placement_goal import readback_errors as placement_errors
                errors.extend(placement_errors('native',placement_goal,result,validation))
            if result.get('gripper_execution_policy', 'legacy') != args.gripper_execution_policy:
                errors.append('native hand execution configuration differs from runtime')
            if result.get('task_geometry_policy', 'legacy') != args.task_geometry_policy:
                errors.append('native nominal geometry configuration differs from runtime')
            if args.task_geometry_policy != 'legacy':
                from panda_manipulation.shared_nominal_geometry import native_readback_errors
                errors.extend(native_readback_errors(result,scope='first_arm_prefix' if args.probe_arm_cancellation else 'full_task'))
            if controlled_snapshot is not None:
                from panda_manipulation.controlled_target_snapshot import native_readback_errors as input_errors
                errors.extend(input_errors(result,controlled_snapshot))
            if args.start_scene_admission_policy != 'none':
                from panda_manipulation.start_scene_admission import replay_readback
                try:
                    if result['start_scene_admission_policy'] != args.start_scene_admission_policy or result['start_scene_admission_verified'] is not True:
                        raise ValueError('native initial admission not verified')
                    replay_readback(result['start_scene_admission'])
                except (ValueError, KeyError, TypeError, AttributeError) as error:
                    errors.append('initial admission: '+str(error))
            if args.grasp_selection_policy!='none':
                from panda_manipulation.grasp_selection_bias import native_readback_errors as selection_errors
                errors.extend(selection_errors(result,args.grasp_selection_policy))
            if args.arm_timing_policy!='none':
                from panda_manipulation.shared_arm_timing import native_readback_errors as timing_errors
                errors.extend(timing_errors(result))
            from panda_manipulation.node_action_client_lifetime import native_readback_errors as client_lifetime_errors
            errors.extend(client_lifetime_errors(result,complete=not (
                args.probe_hand_cancellation or args.probe_arm_cancellation or failed_probe_capture or source_fault_capture)))
            if args.native_payload_calibration_policy!='none' and not args.probe_arm_cancellation:
                from panda_manipulation.native_payload_calibration import readback_errors as calibration_errors
                errors.extend(calibration_errors(result,requested_policy=args.native_payload_calibration_policy,
                    allow_refresh=args.native_calibration_refresh_policy!='none'))
            if result.get('native_calibration_refresh_policy','none')!=args.native_calibration_refresh_policy:
                errors.append('native refresh request/effective policy differs')
            if args.calibration_refresh_stress_profile!='none':
                from panda_manipulation.calibration_refresh_stress import report as stress_report
                stress=stress_report(live_log.read_text().splitlines(),result,args.calibration_refresh_stress_profile)
                write_json(out/'calibration_stress_report.json',stress)
                errors.extend(stress['injection_errors'])
            if args.payload_settling_policy!='none':
                from panda_manipulation.payload_settling import readback_errors as settling_errors
                if result.get('payload_settling_policy')!=args.payload_settling_policy:
                    errors.append('requested/effective payload settling policy differs')
                errors.extend(settling_errors(result,True,allow_native_refresh=args.native_calibration_refresh_policy!='none'))
            if args.computation_budget_policy!='none':
                from panda_manipulation.computation_budget import result_readback_errors
                if result.get('computation_budget_policy')!=args.computation_budget_policy:errors.append('actual computation budget policy missing')
                errors.extend(result_readback_errors(result,native=True))
            if args.numeric_limits_policy!='none':
                from panda_manipulation.shared_numeric_limits import readback_errors
                errors.extend(readback_errors(result,json.loads((out/'experiment_config.json').read_text()),True))
            if transfer_wall_fit_profile!='none':
                checked=result.get('native_transfer_wall_fit_checked')
                rejected=result.get('native_transfer_wall_fit_rejected')
                if (result.get('native_transfer_wall_fit_profile')!=transfer_wall_fit_profile
                        or type(checked) is not int or type(rejected) is not int or not 0<=rejected<=checked
                        or result.get('final_state')=='SUCCESS' and rejected==checked):
                    errors.append('native transfer wall-fit admission evidence is missing or inconsistent')
            if args.command_clearance_policy!='none':
                from panda_manipulation.command_clearance import readback_errors
                if result.get('command_clearance_policy')!=args.command_clearance_policy:errors.append('actual native command distance policy missing')
                errors.extend(readback_errors(result,True))
            if stop_observer is None:
                if bounded:
                    from panda_manipulation.native_hand_effort_readback import readback_errors as bounded_errors
                    if (result.get('native_bounded_hand_runtime') or {}).get('release_waveform','linear')!=args.hand_release_waveform:
                        errors.append('effective native release waveform differs')
                    errors.extend(bounded_errors(result))
                else:
                    errors.extend(hand_execution_errors(result, native=True))
            if result.get('verify_execution_scene', False) != args.verify_execution_scene:
                errors.append('scene readback guard configuration differs from runtime')
            if result.get('payload_contact_policy', 'legacy') != args.payload_contact_policy:
                errors.append('native payload contact configuration differs from runtime')
            if result.get('native_preclose_approach_policy', 'none') != (
                    NATIVE_PRECLOSE_POLICY if args.payload_contact_policy != 'legacy' else 'none'):
                errors.append('native planned-open configuration differs from runtime')
            if args.payload_contact_policy != 'legacy':
                if not failed_probe_capture and not source_fault_capture and not args.probe_arm_cancellation: errors.extend(contact_errors(result))
                if not args.probe_arm_cancellation:errors.extend(native_preclose_errors(result))
            if args.native_lift_probe_policy != 'none' and not failed_probe_capture and not source_fault_capture and not args.probe_arm_cancellation:
                errors.extend(lift_probe_errors(result))
            if args.native_lift_probe_policy != 'none':
                errors.extend(clock_alignment_errors(result))
            if args.verify_execution_scene:
                from panda_manipulation.execution_scene_readback import guard_errors, readback_errors
                scene_readback_errors = guard_errors if source_fault_capture or args.probe_arm_cancellation else readback_errors
                errors.extend(scene_readback_errors(result))
            if home_observer is not None:
                home_report = home_observer.finish(time.monotonic())
                errors.extend(native_home_errors(home_report, result))
                write_json(out / 'home_feedback.json', home_report)
            if args.native_center_stock_pinch:
                if result.get('native_postplan_hold',False)!=args.native_postplan_hold:
                    errors.append('requested postplan hold differs from task')
                if result.get('fixed_pad_diagnostic',False) is not args.fixed_pad_diagnostic:
                    errors.append('requested native pad scope differs from task')
                if args.native_postplan_hold:
                    from panda_manipulation.postplan_hold import hold_errors
                    errors.extend(hold_errors(result,require_witness=True))
                if args.stock_pitch_compensation and result.get('final_state')=='SUCCESS':
                    from panda_manipulation.controller_start import phase_readback
                    try:phase_readback(result['execution_events'])
                    except (ValueError,KeyError,TypeError) as error:errors.append('ordered readiness: '+str(error))
                if result.get('stock_pitch_compensation',False)!=args.stock_pitch_compensation:
                    errors.append('requested stock pitch differs from task')
                if result.get('native_release_midpoints',False)!=args.native_release_midpoints:
                    errors.append('native release grid configuration differs')
                if result.get('native_calibrated_floor_screen',False)!=args.native_release_midpoints:
                    errors.append('native calibrated release floor screen differs')
                if result.get('native_model_palm_clearance',False)!=args.native_model_palm_clearance:
                    errors.append('requested native palm geometry differs from the running task')
                from panda_manipulation.native_outside import readback_errors as outside_errors
                errors.extend(outside_errors(result))
            elif args.grasp_candidate_policy != 'legacy':
                from panda_manipulation.shared_grasp_candidates import native_readback_errors
                errors.extend(native_readback_errors(result))
            if args.gripper_command_policy != 'legacy' and stop_observer is None:
                from panda_manipulation.shared_hand_policy import native_readback_errors as hand_readback_errors
                errors.extend(hand_readback_errors(result))
            model_path = out / 'model_inputs.json'
            if args.peer_flat_pad_urdf_sha256 and (result.get('start_scene_admission') or {}).get('robot_description_sha256')!=args.peer_flat_pad_urdf_sha256:
                errors.append('native admitted URDF does not match the named peer')
            if not model_path.is_file():
                errors.append('effective collision model sidecar missing')
            else:
                try:
                    errors.extend(planning.model_input_errors(result, json.loads(model_path.read_text())))
                except (ValueError, TypeError):
                    errors.append('effective collision model sidecar malformed')
            if invalid_pose:
                errors.append('nonfinite physical feedback observed')
            fk_replay=None
            if args.verify_workcell_fk:
                from panda_manipulation.admission_model import verify_terminal
                try:fk_replay=verify_terminal(result,out/'world.sdf','flat_pad_v1' if args.peer_flat_pad_urdf_sha256 else 'stock')
                except (ValueError,TypeError,KeyError,ImportError,RuntimeError) as exc:errors.append('FK admission: '+str(exc))
            captured = {
                **({'fk_replay':fk_replay} if args.verify_workcell_fk else {}),
                'final_state': 'FAILED', 'capture_state':'AWAITING_SHUTDOWN', 'errors': errors,
                'native_result': result, 'physical_validation': validation,
                'latest_physical_pose_age_s': age if math.isfinite(age) else None,
                'latest_joint_receipt_age_s': joint_age if math.isfinite(joint_age) else None,
                'final_measured_joints': joints if finite_numbers(joints, 9) else None,
                'elapsed_s': time.monotonic() - started,
                'early_native_failure': early_native_failure,
            }
            if recovery_observer is not None:
                captured['recovery_wait_not_applicable']=(result.get('final_state') in ('SUCCESS','FAILED')
                    and type(result.get('native_recovery_attempt')) is int and result['native_recovery_attempt']==0)
            if args.computation_budget_fault_profile!='none':
                from panda_manipulation.computation_budget_fault import report_errors
                errors.extend(report_errors(budget_fault_stop))
                captured.update(independent_computation_budget_stop=budget_fault_stop,task_failure_promoted=False,
                    scope='one pre-command budget refusal; not active-motion stop or formal fault acceptance')
            if home_observer is not None:
                captured['independent_home_feedback'] = home_report
            if stop_observer is not None:
                captured.update(independent_stop_feedback=stop_report, task_failure_promoted=False,
                                invalid_physical_feedback=invalid_pose,
                                scope='single native development cancellation probe, not formal fault acceptance',
                                formal_fault_acceptance_completed=False)
            if rollback_observer is not None:
                captured.update(independent_rollback_stationarity=rollback_report, task_failure_promoted=False,
                                scope='single native real failed-probe rollback, not recovery or formal fault acceptance',
                                native_recovery_completed=False, formal_fault_acceptance_completed=False)
            if source_observer is not None:
                captured.update(independent_source_fault_stationarity=source_report,
                                task_failure_promoted=False, source_rpc_fault_profile=args.native_source_fault_profile,
                                scope='one complete-task source RPC fault capture, not repeated stable acceptance',
                                formal_fault_acceptance_completed=False)
            write_json(out / 'result.json', captured)
            write_json(out / 'physical_trace.json', samples)
        finally:
            if contact_observer is not None:
                try:
                    contact_report=contact_observer.report(time.monotonic())
                    write_json(out/'calibration_contact_receipts.json',contact_report)
                except (OSError,ValueError,TypeError,KeyError) as error:
                    errors.append('passive receipt preservation failed: '+str(error))
            debug_snapshot = (interrupt_owned_native_debugger(process, live_log)
                if args.debug_native_task and not result else None)
            native_exit = (wait_native_terminal_exit(live_log,debug_native_task=args.debug_native_task)
                           if args.native_lift_probe_policy != 'none' else None)
            server_stop = None
            if args.native_services:
                if args.control_bridge_exit_policy==ORDERED_RECOVERY_RGBD_EXIT:
                    server_stop=stop_gazebo_service(environment,live_log,process.pid,warmed_stop=True,recovery=True)
                elif args.control_bridge_exit_policy==ORDERED_WARMED_RGBD_EXIT:
                    server_stop=stop_gazebo_service(environment,live_log,process.pid,warmed_stop=True)
                elif args.debug_gazebo:
                    server_stop=stop_gazebo_service(environment,live_log,process.pid,debug_gazebo=True)
                else:
                    server_stop=stop_gazebo_service(environment,live_log,process.pid)
            order={}
            if args.control_bridge_exit_policy:
                from python_execution_lifecycle import stop_ordered_bridges
                order=stop_ordered_bridges(live_log,process.pid,environment,server_stop,args.control_bridge_exit_policy)
            cleanup = stop_owned_group(process, 40 if args.debug_move_group else 15)
            cleanup.update(order)
            log.confirm_writer_stopped(cleanup.get('residual_owned_group') is False)
            cleanup['native_terminal_exit'] = native_exit
            cleanup['gazebo_stop_service'] = server_stop
            cleanup['native_debugger_snapshot'] = debug_snapshot
            cleanup['native_debuggee_exit'] = (native_debuggee_exit_evidence(live_log)
                if args.debug_native_task else None)
            if args.debug_gazebo:
                cleanup['gazebo_debuggee_exit']=native_debuggee_exit_evidence(live_log,role='gazebo')
            write_json(out / 'cleanup.json', cleanup)
    try:
        raw_log=log.read_path.read_bytes()
        normalized_log=planning.sanitize_output(raw_log.decode('utf-8'))
    except (OSError,UnicodeError) as error:
        errors.append('native capture log unavailable after shutdown: '+str(error));raw_log=b'';normalized_log=''
    errors.extend(log_storage_errors(log.report,raw_log))
    (out/'launch.log').write_text(normalized_log,encoding='utf-8')
    log_normalization=dict(policy='native_launch_log_sanitization_v1',raw_file='launch_raw.log',normalized_file='launch.log',
        raw_sha256=hashlib.sha256(raw_log).hexdigest(),normalized_sha256=hashlib.sha256(normalized_log.encode()).hexdigest())
    health = graph_smoke.shutdown_report((out / 'launch.log').read_text(), cleanup.get('graceful_launch_exit', False))
    if args.native_services:
        health['gazebo_stop_acknowledged'] = cleanup['gazebo_stop_service']['acknowledged']
        health['verified'] = native_service_shutdown_verified(health,cleanup)
    if args.control_bridge_exit_policy:
        from python_execution_lifecycle import replay_ordered_exit
        try:
            health['ordered_bridge_exit_verified']=replay_ordered_exit(
                args.control_bridge_exit_policy,cleanup,raw_log.decode('utf-8'))
        except (ValueError,TypeError,KeyError) as error:
            errors.append('ordered bridge shutdown readback: '+str(error))
            health['ordered_bridge_exit_verified']=False
        health['verified']=health['verified'] and health['ordered_bridge_exit_verified']
    if args.debug_native_task:
        health['native_debuggee_exit_verified']=cleanup['native_debuggee_exit']['verified']
        health['verified']=bool(health['verified'] and health['native_debuggee_exit_verified'])
    if args.debug_gazebo:
        health['gazebo_debuggee_exit_verified']=cleanup['gazebo_debuggee_exit']['verified']
        health['debugger_observer_interference']=True
        health['verified']=bool(health['verified'] and health['gazebo_debuggee_exit_verified']
            and cleanup['gazebo_stop_service']['clean_exit_observed'])
    write_json(out / 'shutdown_health.json', health)
    planning_timing=None
    if args.native_services and args.payload_contact_policy!='legacy':
        from panda_manipulation.shared_arm_timing import ompl_response_timing_readback
        planning_timing=ompl_response_timing_readback(normalized_log,native=True)
        errors.extend(planning_timing['errors'])
    physical_state = 'FAILED' if args.probe_hand_cancellation or args.probe_arm_cancellation or failed_probe_capture or source_fault_capture or errors else 'SUCCESS'
    if args.require_clean_shutdown and not health['verified']:
        errors.append('complete launch shutdown health was not verified')
    if args.native_lift_probe_policy != 'none' and not cleanup['native_terminal_exit']['observed_clean_exit']:
        errors.append('owned native terminal process did not exit cleanly before parent shutdown')
    retained = json.loads((out / 'result.json').read_text())
    retained.update(capture_log=log.report,native_log_normalization=log_normalization)
    if planning_timing is not None:retained['planning_response_timing']=planning_timing
    if sensor_observer is not None:
        sensor_report=sensor_observer.report()
        retained['selected_sensor_runtime']=sensor_report
        write_json(out/'selected_sensor_runtime.json',sensor_report)
        if not sensor_report['verified']:errors.extend('selected SDK sensor: '+value for value in sensor_report['errors'])
    if bounded:
        from panda_manipulation.rgbd_bridge_partition import verify_log as verify_partition
        try:
            clock.verify_files(clock_record)
            if TaskEffortRuntime.load_inputs() != effort_inputs:
                raise ValueError('bounded hand installed controller or hardware inputs changed during capture')
            retained['observed_rgbd_bridge_partition'] = verify_partition(normalized_log.splitlines(), bridge_partition)
        except (OSError, ValueError, KeyError, TypeError, ET.ParseError) as error:
            errors.append('native bounded runtime binding: ' + str(error))
        runtime = result.get('native_bounded_hand_runtime') or {}
        if runtime.get('hold_interruption') is not None or result.get('reason') == 'bounded hand terminal hold was interrupted':
            from panda_manipulation.native_hand_effort_readback import verify_hold_interruption
            try:
                retained['replayed_hand_hold_interruption'] = verify_hold_interruption(result)
            except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError) as error:
                errors.append('native hand hold interruption evidence: ' + str(error))
    if args.observe_physical_trace:
        from panda_manipulation.physical_pose_trace import trace_file_errors
        errors.extend(trace_file_errors(out/'validator_physical_pose_trace.json'))
    if contact_observer is not None:
        from panda_manipulation.calibration_contact_observer import readback_errors as passive_contact_errors,raw_contact_summary
        contact_failures=passive_contact_errors(contact_report,result)
        errors.extend(contact_failures)
        retained['calibration_contact_observer_errors']=contact_failures
        if not contact_failures:
            write_json(out/'calibration_contact_summary.json',raw_contact_summary(contact_report))
    if args.observe_transfer_rotation:
        from panda_manipulation.payload_rotation import rotation_file_errors
        errors.extend(rotation_file_errors(out/'rotation_samples.csv',out/'rotation_summary.json'))
    if build_before is not None:
        from run_conditioning_single_copy import read_build_profile
        build_after = bind_native_build_binary(read_build_profile(target_names=targets))
        retained['build_profile_after'] = build_after
        retained['build_profile_unchanged'] = build_after == build_before
        if build_after != build_before:
            errors.append('native compiler/object/installed binary profile changed during capture')
    if execution_before is not None:
        execution_after = execution_files(ROOT)
        retained['owned_execution_files_after'] = execution_after
        retained['owned_execution_files_unchanged'] = execution_after == execution_before
        if execution_after != execution_before:
            errors.append('owned execution runtime files changed during capture')
    if args.settling_disturbance_profile!='none':
        from panda_manipulation.settling_disturbance import report,report_errors
        fault_report=report(normalized_log.splitlines(),result,args.settling_disturbance_profile)
        retained['settling_disturbance']=fault_report
        errors.extend(report_errors(fault_report))
    retained.update({'physical_execution_state': physical_state, 'shutdown_health_verified': health['verified'],
                     'capture_state':'FINALIZED','observer_teardown':json.loads((out/'observer_teardown.json').read_text()),
                     'errors': errors, 'final_state': 'FAILED' if errors else 'SUCCESS'})
    write_json(out / 'result.json', retained)
    print(('FAILED: ' + '; '.join(errors)) if errors else
          ('SUCCESS: complete-task source RPC failure closed; task and physics remain FAILED; restart required'
           if source_fault_capture else 'SUCCESS: native failed-probe rollback verified; task and physical trial remain FAILED; recovery incomplete'
           if failed_probe_capture else 'SUCCESS: native cancel probe verified; original task and physical trial remain FAILED'
           if args.probe_hand_cancellation or args.probe_arm_cancellation else 'SUCCESS: MTC controllers and independent physical evidence verified'))
    return 1 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
