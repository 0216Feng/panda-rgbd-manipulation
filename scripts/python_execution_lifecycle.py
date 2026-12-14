"""Bounded cooperative shutdown with the same native lifecycle checks as MTC."""

from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import threading
import time

from check_ros_graph_smoke import shutdown_report
from run_mtc_gazebo_smoke import stop_gazebo_service, stop_owned_group,native_debuggee_exit_evidence
from owned_gazebo_attach import CONTROL_BRIDGE
from panda_manipulation.gazebo_stop_ack import CLIENT_SHA_KEY, SUPERVISOR_SHA_KEY, has_warmed_ack
from panda_manipulation.rgbd_bridge_partition import (
    ORDERED_EXIT as ORDERED_BRIDGE_POLICY, ORDERED_ACQUISITION_EXIT, ORDERED_RGBD_EXIT,
    ORDERED_WARMED_RGBD_EXIT, ORDERED_RECOVERY_RGBD_EXIT, ORDERED_TYPED_RGBD_EXIT_POLICIES,
    ORDERED_SPLIT_EXIT_POLICIES, ORDERED_EXIT_POLICIES, exit_runtime,
)

BRIDGE_EXIT_WAIT_S=3.
CONTROL_NODE='gazebo_bridge'
ACQUISITION_NODE='gazebo_acquisition_pose_bridge'
RGBD_NODE='gazebo_rgbd_bridge'
CONTROL_CLOCK_ROUTE='Creating GZ->ROS Bridge: [/clock (gz.msgs.Clock) -> /clock (rosgraph_msgs/msg/Clock)]'
ACQUISITION_ROUTE=('Creating GZ->ROS Bridge: [/model/target_cube/pose (gz.msgs.Pose) -> '
                   '/gazebo/target_pose_acquired (geometry_msgs/msg/TransformStamped)]')
RGBD_ROUTES=(
    'Creating GZ->ROS Bridge: [/camera/image_raw (gz.msgs.Image) -> /camera/image_raw (sensor_msgs/msg/Image)]',
    'Creating GZ->ROS Bridge: [/camera/camera_info (gz.msgs.CameraInfo) -> /camera/camera_info (sensor_msgs/msg/CameraInfo)]',
    'Creating GZ->ROS Bridge: [/depth_camera/points (gz.msgs.PointCloudPacked) -> /camera/depth/points (sensor_msgs/msg/PointCloud2)]',
)
EXTRA_ROUTES={ACQUISITION_NODE:(ACQUISITION_ROUTE,),RGBD_NODE:RGBD_ROUTES}
ROLE_POLICIES={CONTROL_NODE:ORDERED_BRIDGE_POLICY,ACQUISITION_NODE:ORDERED_ACQUISITION_EXIT,RGBD_NODE:ORDERED_RGBD_EXIT}


def _bridge_route_label(text,pid,node,route):
    started=re.findall(rf'^\[INFO\] \[(parameter_bridge-\d+)\]: process started with pid \[{pid}\]$',text,re.MULTILINE)
    routes=re.findall(r'^\[(parameter_bridge-\d+)\] \[INFO\] \[[^\]]+\] \['+re.escape(node)
                      +r'\]: '+re.escape(route)+r'(?: \(Lazy [01]\))?$',text,re.MULTILINE)
    if len(started)!=1 or routes!=started:
        raise ValueError('unique bridge start and route not proved: '+node)
    return started[0]


def _extra_bridge_label(text,pid,node):
    labels={_bridge_route_label(text,pid,node,route) for route in EXTRA_ROUTES[node]}
    if len(labels)!=1:
        raise ValueError('configured bridge routes do not have one launch owner')
    return labels.pop()


def live_control_bridge(text,launch_pid,environment,*,proc_root=Path('/proc'),executable=CONTROL_BRIDGE,node=CONTROL_NODE):
    if node not in ROLE_POLICIES:
        raise ValueError('unowned bridge role')
    matches=re.findall(r'^\[INFO\] \[parameter_bridge-\d+\]: process started with pid \[(\d+)\]$',text,re.MULTILINE)
    choices=[]
    for candidate in matches:
        pid=int(candidate)
        proc=proc_root/candidate
        try:
            command=(proc/'cmdline').read_bytes().split(b'\0')
            role=os.fsencode('__node:='+node)
            if [arg for arg in command if arg.startswith(b'__node:=')]!=[role]:
                continue
            stat=(proc/'stat').read_text().rsplit(')',1)[1].split()
            partition=os.fsencode('GZ_PARTITION='+environment['GZ_PARTITION'])
            if (stat[0] not in ('Z','X','T','t') and [int(x) for x in stat[1:4]]==[launch_pid]*3
                    and (proc/'exe').resolve(strict=True)==executable.resolve(strict=True)
                    and partition in (proc/'environ').read_bytes().split(b'\0')):
                identity=dict(pid=pid,start_ticks=int(stat[19]),owner_launch_pid=launch_pid,
                              executable_sha256=sha256(executable.read_bytes()).hexdigest())
                if node in EXTRA_ROUTES:
                    identity.update(node=node,launch_label=_extra_bridge_label(text,pid,node))
                choices.append(identity)
        except (FileNotFoundError,ProcessLookupError):
            continue
    if len(choices)!=1:
        raise ValueError('unique live owned installed bridge not proved: '+node)
    return choices[0]


def control_terminal(text,pid):
    matcher=re.compile(rf'^\[(?:INFO|ERROR)\] \[parameter_bridge-\d+\]: process (?:has died|has finished cleanly) '
                       rf'\[pid {pid}(?:\]|,.*)$',re.MULTILINE)
    return matcher.findall(text)


def stop_control_bridge_before_parent(log_path,launch_pid,environment,server_stop,*,node=CONTROL_NODE):
    """Signal a pinned live child only after original SDK Stop and clean exit."""
    report=dict(policy=ROLE_POLICIES[node],
                verified=False,signalled=False)
    if not (server_stop['acknowledged'] is True and server_stop['clean_exit_observed'] is True):
        return dict(report,error='original SDK Stop/exit not proved')
    descriptor=None
    try:
        identity=live_control_bridge(log_path.read_text(),launch_pid,environment,node=node)
        descriptor=os.pidfd_open(identity['pid'])
        if select.select([descriptor],[],[],0)[0] or live_control_bridge(log_path.read_text(),launch_pid,environment,node=node)!=identity:
            raise ValueError('bridge exited or changed before ordered signal')
        sent=time.monotonic()
        signal.pidfd_send_signal(descriptor,signal.SIGINT)
        report.update(identity=identity,signalled=True,signal='SIGINT',sent_monotonic_s=sent)
        until=sent+BRIDGE_EXIT_WAIT_S
        if not select.select([descriptor],[],[],max(0.,until-time.monotonic()))[0]:
            raise ValueError('bridge native exit not observed before ordered deadline')
        while time.monotonic()<until:
            terminals=control_terminal(log_path.read_text(),identity['pid'])
            if terminals:
                report['terminal']=terminals
                if len(terminals)!=1 or 'has finished cleanly' not in terminals[0]:
                    raise ValueError('bridge did not exit cleanly on ordered SIGINT')
                report.update(verified=True,exit_observed_monotonic_s=time.monotonic())
                return report
            time.sleep(.02)
        raise ValueError('owned bridge terminal missing at ordered deadline')
    except (OSError,KeyError,ValueError,IndexError) as exc:
        report['error']=str(exc)
        return report
    finally:
        if descriptor is not None:os.close(descriptor)


def replay_ordered_bridge(report,text,server_stop,*,node=CONTROL_NODE):
    if node not in ROLE_POLICIES or report['policy']!=ROLE_POLICIES[node]:
        raise ValueError('unknown ordered bridge policy')
    if report['verified'] is not True:
        return False
    sent,ended,parent=(report[k] for k in ('sent_monotonic_s','exit_observed_monotonic_s','parent_shutdown_started_s'))
    if (not all(math.isfinite(v) for v in (sent,ended,parent)) or not 0<=ended-sent<=BRIDGE_EXIT_WAIT_S
            or ended>parent or report['signal']!='SIGINT' or report['signalled'] is not True
            or server_stop['acknowledged'] is not True or server_stop['clean_exit_observed'] is not True):
        raise ValueError('ordered bridge chronology differs')
    identity=report['identity']
    terminals=control_terminal(text,identity['pid'])
    if terminals!=report['terminal'] or len(terminals)!=1 or 'has finished cleanly' not in terminals[0]:
        raise ValueError('ordered bridge native receipt differs')
    if node in EXTRA_ROUTES:
        label=_extra_bridge_label(text,identity['pid'],node)
        if (identity['node']!=node or identity['launch_label']!=label or identity['start_ticks']<=0
                or not terminals[0].startswith(f'[INFO] [{label}]: ')):
            raise ValueError('ordered bridge identity differs: '+node)
    return True


def acquisition_bridge_configured(config):
    return (config.get('loaded_transfer_pose_clock')=='acquisition'
            or config.get('diagnose_late_held_state') is True
            or config.get('enable_held_dispatch') is True)


def extra_exit_roles(policy,acquisition_expected):
    roles=[]
    rgbd=policy in ORDERED_SPLIT_EXIT_POLICIES
    if (policy==ORDERED_ACQUISITION_EXIT or rgbd) and acquisition_expected:
        roles.append(('ordered_acquisition_bridge',ACQUISITION_NODE))
    if rgbd:
        roles.append(('ordered_rgbd_bridge',RGBD_NODE))
    return roles


def stop_ordered_bridges(log,launch_pid,environment,server_stop,policy,*,acquisition_expected=False):
    if policy not in ORDERED_EXIT_POLICIES:
        raise ValueError('unknown ordered exit policy')
    control=stop_control_bridge_before_parent(log,launch_pid,environment,server_stop)
    reports={'ordered_control_bridge':control}
    previous=control
    for key,node in extra_exit_roles(policy,acquisition_expected):
        if not previous['verified']:break
        previous=reports[key]=stop_control_bridge_before_parent(log,launch_pid,environment,server_stop,node=node)
    parent=time.monotonic()
    for report in reports.values():
        report['parent_shutdown_started_s']=parent
    return reports


def replay_ordered_exit(policy,cleanup,text,*,acquisition_expected=False):
    roles=extra_exit_roles(policy,acquisition_expected)
    extra_keys={'ordered_acquisition_bridge','ordered_rgbd_bridge'}
    wanted={key for key,_ in roles}
    if policy not in ORDERED_EXIT_POLICIES or (extra_keys & cleanup.keys())-wanted:
        raise ValueError('capture contains an unexpected ordered bridge policy or role')
    control=cleanup['ordered_control_bridge']
    server=cleanup['gazebo_stop_service']
    if policy in ORDERED_TYPED_RGBD_EXIT_POLICIES:
        if not has_warmed_ack(server,recovery=policy==ORDERED_RECOVERY_RGBD_EXIT):
            raise ValueError('typed SDK Stop acknowledgement missing or malformed')
    elif {'client_protocol',CLIENT_SHA_KEY,SUPERVISOR_SHA_KEY}&server.keys():
        raise ValueError('warmed SDK Stop receipt under a legacy exit policy')
    if not replay_ordered_bridge(control,text,server):
        return False
    if policy==ORDERED_BRIDGE_POLICY:
        return True
    first=control['identity']
    label=_bridge_route_label(text,first['pid'],CONTROL_NODE,CONTROL_CLOCK_ROUTE)
    if (not control['terminal'][0].startswith(f'[INFO] [{label}]: ')
            or first['start_ticks']<=0 or first['owner_launch_pid']<=0):
        raise ValueError('ordered control bridge role differs')
    if not acquisition_expected and f'[{ACQUISITION_NODE}]:' in text:
        raise ValueError('unconfigured acquisition bridge or exit receipt')
    prior=control;pids={first['pid']}
    for key,node in roles:
        bridge=cleanup[key]
        if not replay_ordered_bridge(bridge,text,server,node=node):return False
        child=bridge['identity']
        if (child['pid'] in pids or first['owner_launch_pid']!=child['owner_launch_pid']
                or first['executable_sha256']!=child['executable_sha256']
                or control['parent_shutdown_started_s']!=bridge['parent_shutdown_started_s']
                or prior['exit_observed_monotonic_s']>bridge['sent_monotonic_s']):
            raise ValueError('ordered bridge roles or chronology differ')
        pids.add(child['pid']);prior=bridge
    return True


def verify_frozen_bridge_exit(runtime,config,cleanup,health,text):
    expected=exit_runtime(runtime or {})
    policy=expected['policy'] if expected else None
    if config.get('control_bridge_exit_policy')!=policy:
        raise ValueError('capture exit policy differs from frozen runtime')
    if not expected:
        if any(k in cleanup for k in ('ordered_control_bridge','ordered_acquisition_bridge','ordered_rgbd_bridge')) or 'ordered_bridge_exit_verified' in health:
            raise ValueError('capture contains an unregistered ordered exit')
        return
    if policy in ORDERED_TYPED_RGBD_EXIT_POLICIES and (
            cleanup['gazebo_stop_service'].get(CLIENT_SHA_KEY)!=expected[CLIENT_SHA_KEY]):
        raise ValueError('SDK Stop client fingerprint differs from frozen runtime')
    if policy==ORDERED_RECOVERY_RGBD_EXIT and (
            cleanup['gazebo_stop_service'].get(SUPERVISOR_SHA_KEY)!=expected[SUPERVISOR_SHA_KEY]):
        raise ValueError('SDK Stop supervisor fingerprint differs from frozen runtime')
    order=cleanup['ordered_control_bridge']
    if (health.get('ordered_bridge_exit_verified') is not True
            or not replay_ordered_exit(policy,cleanup,text,acquisition_expected=acquisition_bridge_configured(config))
            or order['identity']['executable_sha256']!=expected['bridge_sha256']):
        raise ValueError('ordered exit receipt or installed bridge fingerprint differs')


def _terminal_quiescence_evidence(text):
    from panda_manipulation.terminal_quiescence import READY
    starts = list(re.finditer(r'^\[INFO\] \[(pick_plan_pipeline-\d+)\]: process started with pid \[(\d+)\]$',
                              text, re.MULTILINE))
    if len(starts) != 1:
        raise ValueError('unique task process start not found')
    label, pid = starts[0].groups()
    prefix = rf'^\[{re.escape(label)}\] \[INFO\] \[[^\]]+\] \[gazebo_pick_pipeline\]: '
    tokens = list(re.finditer(prefix + re.escape(READY) + r'([0-9a-f]{64})$', text, re.MULTILINE))
    if len(tokens) != 1:
        raise ValueError('unique terminal readiness not found')
    digest = tokens[0].group(1)
    payloads = re.finditer(prefix + r'(\{.*\})$', text, re.MULTILINE)
    matches = [match.group(1) for match in payloads
               if starts[0].end() < match.start() < tokens[0].start()
               and sha256(match.group(1).encode('utf-8')).hexdigest() == digest]
    published = json.loads(matches[0]) if len(matches) == 1 else {}
    if published.get('final_state') != 'SUCCESS':
        raise ValueError('terminal readiness does not match the successful result')
    return dict(label=label, pid=int(pid), terminal_sha256=digest), published, tokens[0].end()


def terminal_quiescence_identity(text):
    return _terminal_quiescence_evidence(text)[0]


def _quiescence_acknowledgement(identity):
    from panda_manipulation.terminal_quiescence import ACCEPTED
    return re.compile(rf'^\[{re.escape(identity["label"])}\] \[INFO\] \[[^\]]+\] \[gazebo_pick_pipeline\]: ' +
                      re.escape(ACCEPTED + identity['terminal_sha256']) + '$', re.MULTILINE)


def _clean_task_exit(identity):
    return f"[INFO] [{identity['label']}]: process has finished cleanly [pid {identity['pid']}]"


def verify_task_quiescence(directory, cleanup, health, text, *, terminal, expect_request):
    """Read back transport evidence; the caller independently decides observer eligibility.

    None denotes an unregistered route, False a registered route without all success
    observations, and True a registered route with all success observations.
    """
    from panda_manipulation.terminal_quiescence import ACCEPTED, POLICY, READY, REQUEST_FILENAME, request_path
    if expect_request is not None and type(expect_request) is not bool:
        raise ValueError('task quiescence expectation must be explicit')
    path = Path(directory).absolute() / REQUEST_FILENAME
    proof = cleanup.get('terminal_quiescence')
    if expect_request is None:
        if ('terminal_quiescence' in cleanup or 'terminal_quiescence_verified' in health
                or path.exists() or path.is_symlink() or READY in text or ACCEPTED in text):
            raise ValueError('unregistered task quiescence evidence')
        return
    if (not isinstance(proof, dict) or proof.get('policy') != POLICY
            or proof.get('requested') is not expect_request or proof.get('verified') is not expect_request
            or health.get('terminal_quiescence_verified') is not expect_request):
        raise ValueError('task quiescence receipt disagrees with independently expected request')
    if not expect_request:
        request_fields = {'identity', 'request_file', 'request_sha256', 'acknowledgement', 'terminal',
                          'requested_monotonic_s', 'acknowledged_monotonic_s', 'exit_observed_monotonic_s'}
        if (proof.get('error') != 'independent successful terminal observers not verified'
                or request_fields & proof.keys() or path.exists() or path.is_symlink() or ACCEPTED in text):
            raise ValueError('task quiescence request was not allowed')
        return

    identity, published, ready = _terminal_quiescence_evidence(text)
    if published != terminal or proof.get('identity') != identity:
        raise ValueError('task quiescence is not bound to this owned terminal')
    if proof.get('request_file') != path.name or not request_path(str(path)).is_file():
        raise ValueError('owned task quiescence request file missing')
    raw = path.read_bytes()
    if (proof.get('request_sha256') != sha256(raw).hexdigest()
            or json.loads(raw) != dict(policy=POLICY, terminal_sha256=identity['terminal_sha256'])):
        raise ValueError('task quiescence request bytes do not replay')

    acknowledgement = list(_quiescence_acknowledgement(identity).finditer(text))
    clean_exit = _clean_task_exit(identity)
    if (len(acknowledgement) != 1 or text.count(ACCEPTED) != 1 or proof.get('error')
            or proof.get('acknowledgement') != acknowledgement[0].group()
            or proof.get('terminal') != clean_exit or text.splitlines().count(clean_exit) != 1
            or not ready < acknowledgement[0].start() < text.index(clean_exit)):
        raise ValueError('owned task acknowledgement and clean exit are missing, duplicated or out of order')
    times = [proof.get(key) for key in ('requested_monotonic_s', 'acknowledged_monotonic_s',
                                      'exit_observed_monotonic_s', 'sdk_stop_started_monotonic_s')]
    if (any(type(t) not in (int, float) or not math.isfinite(t) or t <= 0. for t in times)
            or not times[0] <= times[1] <= times[2] < times[3]):
        raise ValueError('task quiescence did not finish before SDK Stop')


def qualified_observations(text):
    """Read only owned validator output received before cleanup began."""
    from panda_manipulation import qualified_python_success as profile
    from run_gazebo_physics_benchmark import parse_validation, parse_perception_validation, parse_home_feedback
    lines = text.splitlines()
    if lines.count(profile.OBSERVATIONS_END) != 1:
        raise ValueError('unique pre-cleanup observation boundary missing')
    prefix = '\n'.join(lines[:lines.index(profile.OBSERVATIONS_END)])

    def observed(executable, node, parse):
        label = rf'{executable}-\d+'
        starts = list(re.finditer(rf'^\[INFO\] \[(?P<label>{label})\]: process started with pid \[\d+\]$',
                                 prefix, re.MULTILINE))
        messages = re.finditer(rf'^\[(?P<label>{label})\] \[(?:INFO|WARN|ERROR)\] \[[^\]]+\] \[{node}\]: .+$',
                               prefix, re.MULTILINE)
        last = None
        for match in messages:
            value = parse(match.group())
            if value is None:
                continue
            if len(starts) != 1 or match.group('label') != starts[0].group('label') or match.start() <= starts[0].end():
                raise ValueError('pre-cleanup observation not bound to its owned validator: ' + node)
            last = value
        return last

    return (observed('gazebo_pick_validator', 'gazebo_pick_validator', parse_validation),
            observed('aruco_perception_validator', 'gazebo_rgbd_perception_validator', parse_perception_validation),
            observed('home_feedback_observer', 'home_feedback_observer', parse_home_feedback))


def verify_qualified_success_path(directory, config, task, physical, cleanup, health, text, *, policy):
    """Derive request eligibility from the observations retained before cleanup."""
    from panda_manipulation import qualified_python_success as profile
    from panda_manipulation.terminal_quiescence import observers_ready
    profile.require_policy(policy)
    if policy is None:
        if profile.FIELD in config or profile.FIELD in task or profile.OBSERVATIONS_END in text:
            raise ValueError('qualified Python success-path evidence is not admitted here')
        verify_task_quiescence(directory, cleanup, health, text, terminal=task, expect_request=None)
        return
    if config.get(profile.FIELD) != policy:
        raise ValueError('capture does not declare the frozen Python success path')
    profile.require_input(config['regression_scene']['scene_id'], config['controlled_target_snapshot'])
    profile.schedule_receipt(task)
    measured, perception, home = qualified_observations(text)
    if (physical.get('home_feedback') != home or physical.get('perception_validation_state') !=
            ('NOT_RECEIVED' if perception is None else perception['final_state'])):
        raise ValueError('retained Home or perception observations differ from the pre-cleanup log')
    expect_request = observers_ready(measured, perception, home, result_complete=True)
    if expect_request:
        from run_gazebo_physics_benchmark import merge_perception_validation, validation_to_row
        metrics = validation_to_row(1, merge_perception_validation(measured, perception, 'rgbd'),
                                    physical.get('elapsed_s'))
        fields = ('pipeline_state', 'initial_x', 'initial_y', 'initial_z', 'max_z',
                  'final_x', 'final_y', 'final_z', 'lift_delta_m', 'place_error_m', 'final_tilt_deg',
                  'perception_samples', 'perception_max_error_m')
        if any(physical.get(field) != metrics[field] for field in fields):
            raise ValueError('physical or perception metrics differ from independent pre-cleanup observations')
        from panda_manipulation.home_feedback import verify_home_feedback
        verify_home_feedback(home, task)
    elif physical.get('final_state') == 'SUCCESS':
        raise ValueError('successful physical row lacks the independent pre-cleanup observations')
    verify_task_quiescence(directory, cleanup, health, text, terminal=task, expect_request=expect_request)
    if expect_request and text.index(profile.OBSERVATIONS_END) >= text.index(cleanup['terminal_quiescence']['acknowledgement']):
        raise ValueError('task accepted an exit request before the independent observer boundary')


def quiesce_terminal_pipeline(log_path, launch_pid, environment):
    from panda_manipulation.resumable_experiment import atomic
    from panda_manipulation.terminal_quiescence import POLICY, REQUEST_ENV, REQUEST_FILENAME, observers_ready, request_path
    from panda_manipulation import qualified_python_success as profile
    report = dict(policy=POLICY, requested=False, verified=False)
    try:
        log_text = log_path.read_text()
        identity, terminal_result, _ = _terminal_quiescence_evidence(log_text)
        if profile.ENV in environment:
            profile.require_policy(environment[profile.ENV])
            profile.schedule_receipt(terminal_result)
            measured, perception, home = qualified_observations(log_text)
            if not observers_ready(measured, perception, home, result_complete=True):
                raise ValueError('owned pre-cleanup observers did not authorize task quiescence')
            from panda_manipulation.home_feedback import verify_home_feedback
            verify_home_feedback(home, terminal_result)
        pid = identity['pid']
        path = request_path(environment[REQUEST_ENV])
        if path != log_path.parent.resolve() / REQUEST_FILENAME or path.exists():
            raise ValueError('task request is not fresh and bound to this capture')
        observed_environment = (Path('/proc') / str(pid) / 'environ').read_bytes().split(b'\0')
        names = ('ROS_DOMAIN_ID', REQUEST_ENV) + ((profile.ENV,) if profile.ENV in environment else ())
        expected_environment = [os.fsencode(name + '=' + environment[name]) for name in names]
        if os.getpgid(pid) != launch_pid or not all(v in observed_environment for v in expected_environment):
            raise ValueError('task process is not in the owned isolated launch')
        report.update(identity=identity, requested=True, requested_monotonic_s=time.monotonic())
        atomic(path, dict(policy=POLICY, terminal_sha256=identity['terminal_sha256']))
        report.update(request_file=path.name, request_sha256=sha256(path.read_bytes()).hexdigest())
        acknowledgement = _quiescence_acknowledgement(identity)
        terminal = _clean_task_exit(identity)
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            text = log_path.read_text()
            matches = list(acknowledgement.finditer(text))
            if len(matches) > 1 or text.splitlines().count(terminal) > 1:
                raise ValueError('duplicate task quiescence or exit evidence')
            if matches:
                report.setdefault('acknowledged_monotonic_s', time.monotonic())
            if matches and terminal in text.splitlines() and matches[0].end() < text.index(terminal):
                report.update(verified=True, terminal=terminal, exit_observed_monotonic_s=time.monotonic(),
                              acknowledgement=matches[0].group())
                return report
            time.sleep(.02)
        raise ValueError('matching task acknowledgement and clean exit not observed')
    except (OSError, ValueError, KeyError, TypeError) as error:
        return dict(report, error=str(error))


def finish_launch(process, environment, log_path, *, debug_gazebo=False,attach_gazebo=False,attach_bridge=False,
                  ordered_bridge=False,bridge_exit_policy=None,acquisition_expected=False,
                  terminal_quiescence_diagnostic=False, terminal_observers_verified=False,
                  sdk_only=False):
    """Drain the owned launch pipe throughout Stop and SIGINT, retaining child exits."""
    drain_errors = []

    def drain():
        try:
            with log_path.open('a', encoding='utf-8') as log:
                for line in process.stdout:
                    log.write(line)
                    log.flush()
        except (OSError, ValueError) as exc:
            drain_errors.append(str(exc))

    thread = threading.Thread(target=drain, name='owned_shutdown_log_drain', daemon=True)
    thread.start()
    bridge=None
    if attach_bridge:
        from owned_gazebo_attach import start_control_bridge_witness
        bridge=start_control_bridge_witness(log_path,process.pid,environment)
    quiescence = None
    if terminal_quiescence_diagnostic:
        from panda_manipulation.terminal_quiescence import POLICY
        if terminal_observers_verified:
            quiescence = quiesce_terminal_pipeline(log_path, process.pid, environment)
        else:
            quiescence = dict(policy=POLICY, requested=False, verified=False,
                              error='independent successful terminal observers not verified')
        quiescence['sdk_stop_started_monotonic_s'] = time.monotonic()
    policy=ORDERED_BRIDGE_POLICY if ordered_bridge else bridge_exit_policy
    server_stop = (stop_gazebo_service(environment,log_path,process.pid,warmed_stop=True,recovery=True)
                   if policy==ORDERED_RECOVERY_RGBD_EXIT else
                   stop_gazebo_service(environment,log_path,process.pid,warmed_stop=True)
                   if policy==ORDERED_WARMED_RGBD_EXIT else
                   stop_gazebo_service(environment,log_path,process.pid,attach_gazebo=True) if attach_gazebo else
                   stop_gazebo_service(environment,log_path,process.pid,debug_gazebo=True) if debug_gazebo else
                   stop_gazebo_service(environment, log_path, process.pid))
    order=stop_ordered_bridges(log_path,process.pid,environment,server_stop,policy,
                               acquisition_expected=acquisition_expected) if policy else {}
    # With only the SDK in the launch, its exit also ends the launch parent.
    # Avoid interrupting the parent while it is returning its own exit status.
    if sdk_only and server_stop['clean_exit_observed']:
        try:
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            pass
    cleanup = stop_owned_group(process)
    cleanup.update(order)
    if quiescence is not None:
        cleanup['terminal_quiescence'] = quiescence
    thread.join(timeout=2.)
    cleanup.update(gazebo_stop_service=server_stop, log_drain_completed=not thread.is_alive(),
                   log_drain_errors=drain_errors)
    health = shutdown_report(log_path.read_text(), cleanup['graceful_launch_exit'])
    if bridge is not None:
        from owned_gazebo_attach import finish_control_bridge_witness
        cleanup['control_bridge_witness']=finish_control_bridge_witness(bridge,log_path.read_text())
    health['gazebo_stop_acknowledged'] = server_stop['acknowledged']
    if debug_gazebo:
        cleanup['gazebo_debuggee_exit']=native_debuggee_exit_evidence(log_path,role='gazebo')
        health['debugger_observer_interference']=True
        health['gazebo_debuggee_exit_verified']=cleanup['gazebo_debuggee_exit']['verified']
    health['verified'] = bool(health['verified'] and server_stop['acknowledged']
                              and server_stop['clean_exit_observed']
                              and cleanup['residual_owned_group'] is False
                              and cleanup['log_drain_completed'] and not drain_errors)
    if debug_gazebo:health['verified']=bool(health['verified'] and health['gazebo_debuggee_exit_verified'])
    if policy:
        try:
            health['ordered_bridge_exit_verified']=replay_ordered_exit(
                policy,cleanup,log_path.read_text(),acquisition_expected=acquisition_expected)
        except (ValueError,TypeError,KeyError) as error:
            health['ordered_bridge_exit_verified']=False
            order['ordered_control_bridge']['replay_error']=str(error)
        health['verified']=health['verified'] and health['ordered_bridge_exit_verified']
    if quiescence is not None:
        health['terminal_quiescence_verified'] = quiescence['verified']
        if terminal_observers_verified:
            health['verified'] = health['verified'] and quiescence['verified']
    return dict(cleanup=cleanup, shutdown_health=health,
                strict_shutdown_verified=health['verified'])
