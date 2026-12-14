#!/usr/bin/env python3
"""Single no-manipulation SDK shutdown diagnostic with failure-only owned attach."""
import argparse
from hashlib import sha256
import json
import os
import re
from pathlib import Path
import selectors
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/panda_manipulation'))
from panda_manipulation.sdk_exit_probe import Activity, SPEC
from panda_manipulation import sensor_runtime
from run_gazebo_physics_benchmark import DEFAULT_WORLD_PATH, benchmark_source_manifest, gazebo_diagnostic_command, isolated_trial_environment
from python_execution_lifecycle import finish_launch

SDK = sensor_runtime.SDK
STOCK_SENSOR = sensor_runtime.STOCK_SENSOR
SENSOR_NAME = sensor_runtime.SENSOR_NAME
SENSOR_LIBRARY_PATTERN = sensor_runtime.SENSOR_LIBRARY_PATTERN


def write(path, value):path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def select_sensor_library(implementation):
    return sensor_runtime.select_sensor_library(ROOT, implementation, stock_sensor=STOCK_SENSOR)


sensor_environment = sensor_runtime.sensor_environment
verify_selected_sensor = sensor_runtime.verify_selected_sensor
bind_sensor_world = sensor_runtime.bind_sensor_world


def retained_hand_process(log_path, group, *, proc_root=Path('/proc'),hand_effort=False):
    actor='hand_effort_sdk_probe' if hand_effort else 'gazebo_gripper_smoke_test'
    matches = re.findall(r'\[INFO\] \['+re.escape(actor)+r'-\d+\]: process started with pid \[(\d+)\]', log_path.read_text())
    if len(matches) != 1:raise ValueError('unique exercise process missing')
    pid = int(matches[0]); base = proc_root / str(pid)
    fields = (base / 'stat').read_text().rsplit(')', 1)[1].split()
    command = (base / 'cmdline').read_bytes().split(b'\0')
    expected = os.fsencode(str(ROOT / 'install/panda_manipulation/lib/panda_manipulation'/actor))
    if (int(fields[1]) != group or int(fields[2]) != group or fields[0] in ('Z', 'X') or expected not in command
            or (base / 'exe').resolve(strict=True) != Path(sys.executable).resolve()):
        raise ValueError('exercise process not live/owned/expected interpreter')
    return dict(pid=pid, parent=group, group=group, start_ticks=int(fields[19]),
                alive_before_sdk_stop=True, read_only=True, python_heap_inspected=False)


def owned_maps(log_path, group, environment, *, proc_root=Path('/proc'), library_root=Path('/opt/ros/jazzy'), sensor_selection=None):
    markers = [json.loads(line.split('PANDA_GAZEBO_ATTACHABLE ', 1)[1])
               for line in log_path.read_text().splitlines() if 'PANDA_GAZEBO_ATTACHABLE ' in line]
    if len(markers) != 1:raise ValueError('unique SDK wrapper identity missing')
    marker = markers[0]; base = proc_root / str(marker['pid'])
    def identity():
        fields = (base / 'stat').read_text().rsplit(')', 1)[1].split()
        return dict(parent=int(fields[1]), group=int(fields[2]), ticks=int(fields[19]),
                    executable=str((base / 'exe').resolve(strict=True)))
    before = identity()
    if (marker['owner_pid'] != os.getpid() or marker['pgid'] != group or before['group'] != group
            or before['parent'] != group or before['ticks'] != marker['start_ticks'] or before['executable'] != str(SDK.resolve())
            or marker['sha256'] != sha256(SDK.read_bytes()).hexdigest()
            or os.fsencode('GZ_PARTITION=' + environment['GZ_PARTITION']) not in (base / 'environ').read_bytes().split(b'\0')):
        raise ValueError('SDK ownership/partition/executable changed')
    paths = set(); mapped_sensors = set()
    for line in (base / 'maps').read_text().splitlines():
        fields = line.split(None, 5)
        if len(fields) != 6:continue
        mapped = fields[5]
        if mapped.startswith(str(library_root) + '/') and '.so' in mapped:paths.add(Path(mapped).resolve(strict=True))
        if sensor_selection is not None and SENSOR_LIBRARY_PATTERN.fullmatch(Path(mapped.removesuffix(' (deleted)')).name):
            if mapped.endswith(' (deleted)'):raise ValueError('selected sensor map refers to a deleted library')
            mapped_sensors.add(Path(mapped).resolve(strict=True))
    if not paths:raise ValueError('loaded ROS library set is empty')
    hashes = {str(path): sha256(path.read_bytes()).hexdigest() for path in sorted(paths)}
    selected = verify_selected_sensor(mapped_sensors, sensor_selection) if sensor_selection is not None else None
    if identity() != before:raise ValueError('SDK identity changed during loaded-library read')
    result = dict(identity=before, sdk_sha256=marker['sha256'], loaded_ros_libraries=hashes,
                  actual_process_maps=True, read_only=True, root_cause_verified=False)
    if selected is not None:result['selected_sensor'] = selected
    return result


def main(*, interaction_mode=False,hand_effort_mode=False):
    if hand_effort_mode:interaction_mode=True
    parser = argparse.ArgumentParser(description='Owned SDK graph/hand interaction diagnostic' if interaction_mode else __doc__)
    if hand_effort_mode:
        parser.set_defaults(graph='control_only',exercise='bounded_effort')
    elif interaction_mode:
        parser.add_argument('--graph', choices=['control_only', 'extended_moveit'], required=True)
        parser.add_argument('--exercise', choices=['idle', 'hand'], required=True)
        parser.add_argument('--require-hand-startup-admission', action='store_true',
                            help='require original-deadline active-controller readback before first child hand goal')
    else:
        parser.add_argument('--profile', choices=['sensors_only', 'robot_idle'], required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--sensor-implementation', choices=['stock', 'serialized'], default='stock',
                        help='explicit process-local plugin selection, verified against actual SDK maps')
    parser.add_argument('--sensor-binding', choices=['search_path', 'absolute_sdf'], default='search_path',
                        help='absolute_sdf changes only the derived world Sensors filename; never the base world')
    args = parser.parse_args(); out = args.output_dir.resolve()
    interaction = None
    if hand_effort_mode:
        args.profile='robot_idle'
        if args.sensor_implementation!='serialized' or args.sensor_binding!='absolute_sdf':
            parser.error('bounded effort SDK probe requires explicit serialized sensor and absolute_sdf binding')
    elif interaction_mode:
        from panda_manipulation.sdk_interaction_probe import Interaction
        interaction = Interaction(args.graph, args.exercise, require_startup_admission=args.require_hand_startup_admission); args.profile = 'robot_idle'
    if out.exists() or not out.is_relative_to(ROOT / 'artifacts/runs'):parser.error('choose a new ignored output; no replacements')
    git = ['git', '-c', f'safe.directory={ROOT}','-c','core.autocrlf=false','-c','core.safecrlf=false']
    commit = subprocess.check_output(git + ['rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    if subprocess.check_output(git + ['status', '--porcelain'], cwd=ROOT, text=True).strip():parser.error('commit source first')
    if shutil.which('gdb') is None:parser.error('failure-only diagnostic requires local GDB')
    try:selection = select_sensor_library(args.sensor_implementation)
    except (OSError, ValueError) as error:parser.error(str(error))
    base_world = DEFAULT_WORLD_PATH.read_bytes()
    world_bytes, world_binding = (bind_sensor_world(base_world, selection) if args.sensor_binding == 'absolute_sdf' else (base_world, None))
    out.mkdir(parents=True); (out / 'world.sdf').write_bytes(world_bytes)
    manifest = benchmark_source_manifest()
    for path in ('scripts/run_sdk_exit_probe.py', 'scripts/diagnostics/allow_owned_gazebo_attach.py',
                 'scripts/owned_gazebo_attach.py', 'scripts/python_execution_lifecycle.py',
                 'scripts/run_mtc_gazebo_smoke.py', 'scripts/check_ros_graph_smoke.py'):
        manifest['files'][path] = sha256((ROOT / path).read_bytes()).hexdigest()
    if interaction_mode:
        path = 'scripts/run_sdk_interaction_probe.py'; manifest['files'][path] = sha256((ROOT / path).read_bytes()).hexdigest()
    if hand_effort_mode:
        path='scripts/run_bounded_hand_effort_probe.py';manifest['files'][path]=sha256((ROOT/path).read_bytes()).hexdigest()
    combined = sha256()
    for path, value in sorted(manifest['files'].items()):combined.update(path.encode() + b'\0' + value.encode() + b'\n')
    manifest.update(source_commit=commit, sha256=combined.hexdigest()); write(out / 'source_manifest.json', manifest)
    environment = sensor_environment(isolated_trial_environment(0), selection)
    isolation_keys=('ROS_DOMAIN_ID','GZ_PARTITION')
    if hand_effort_mode:
        environment.update(ROS_LOCALHOST_ONLY='1',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        for key in ('ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
            environment.pop(key,None);os.environ.pop(key,None)
        isolation_keys+=('ROS_LOCALHOST_ONLY','ROS_AUTOMATIC_DISCOVERY_RANGE')
        from panda_manipulation.hand_effort_exercise import EffortInteraction
        interaction=EffortInteraction(environment)
    for key in isolation_keys:os.environ[key] = environment[key]
    from ament_index_python.packages import get_package_share_directory
    versions = {name: ET.parse(Path(get_package_share_directory(name)) / 'package.xml').getroot().findtext('version')
                for name in ('ros_gz_sim', 'ros_gz_bridge', 'gz_ros2_control', 'controller_manager')}
    if hand_effort_mode:
        versions.update({name:ET.parse(Path(get_package_share_directory(name))/'package.xml').getroot().findtext('version')
            for name in ('joint_trajectory_controller','control_toolbox')})
    config = dict(source_commit=commit, source_sha256=manifest['sha256'], spec=SPEC, profile=args.profile, scope='no-manipulation SDK component exit diagnostic',
                  world_sha256=sha256((out / 'world.sdf').read_bytes()).hexdigest(), package_versions=versions,
                  base_world_sha256=sha256(base_world).hexdigest(), sensor_binding=args.sensor_binding, world_binding=world_binding,
                  sdk_sha256=sha256(SDK.read_bytes()).hexdigest(), debugger_observer_interference=True,
                  sensor_selection=selection, sensor_plugin_search_path=environment['GZ_SIM_SYSTEM_PLUGIN_PATH'],
                  isolation={key: environment[key] for key in isolation_keys})
    if interaction_mode:
        config.update(scope='graph/retained-hand exercise SDK exit diagnostic; not a pick task',
                      interaction=interaction.report(), activity_spec_scope='read-only observer only, not child exercise')
    if hand_effort_mode:config['scope']='loopback-only bounded-effort empty-hand SDK diagnostic; not a pick task'
    write(out / 'experiment_config.json', config)
    launch_arguments = (['hand_effort_sdk_probe.launch.py'] if hand_effort_mode else
        ['sdk_interaction_probe.launch.py','graph:='+args.graph,'exercise:='+args.exercise] if interaction_mode
        else ['sdk_exit_probe.launch.py','profile:='+args.profile])
    command = gazebo_diagnostic_command(['ros2', 'launch', 'panda_manipulation'] + launch_arguments +
        ['world:=' + str(out / 'world.sdf')], False, True)
    import rclpy
    from sensor_msgs.msg import Image, JointState, PointCloud2
    from rosgraph_msgs.msg import Clock
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(); node = rclpy.create_node('sdk_exit_activity_observer')
    activity = Activity(args.profile)
    subscriptions = []
    for topic, kind, stream in (('/clock', Clock, 'clock'), ('/camera/image_raw', Image, 'image'),
                                ('/camera/depth/points', PointCloud2, 'points'), ('/joint_states', JointState, 'joints')):
        if args.profile == 'sensors_only' and stream == 'joints':continue
        subscriptions.append(node.create_subscription(kind, topic, lambda message, name=stream: activity.observe(name, message, time.monotonic()), qos_profile_sensor_data))
    if interaction_mode:
        from std_msgs.msg import String
        def hand_report(message):
            try:interaction.observe_hand(json.loads(message.data))
            except (ValueError, TypeError):interaction.errors.append('malformed hand exercise report')
        topic='/bounded_hand_effort_result' if hand_effort_mode else '/gazebo_gripper_result'
        subscriptions.append(node.create_subscription(String,topic,hand_report,10))
    client = future = None; requested = 0.; next_query = 0.
    if args.profile == 'robot_idle':
        from controller_manager_msgs.srv import ListControllers
        client = node.create_client(ListControllers, '/controller_manager/list_controllers')
    log_path = out / 'launch.log'; log_path.touch()
    selector = selectors.DefaultSelector()
    try:
        process = subprocess.Popen(command, cwd=ROOT, env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, bufsize=1, start_new_session=True)
    except Exception:
        selector.close(); node.destroy_node(); rclpy.try_shutdown(); raise
    started = time.monotonic(); ready_at = None; errors = []; maps = None; lifecycle = None; next_graph_read = 0.
    observation = None; observation_end = started
    retained_exercise = None
    try:
        selector.register(process.stdout, selectors.EVENT_READ)
        with log_path.open('a') as log:
            while process.poll() is None:
                for key, _ in selector.select(timeout=0):
                    line = key.fileobj.readline()
                    if line:log.write(line); log.flush()
                rclpy.spin_once(node, timeout_sec=.02)
                now = time.monotonic()
                if interaction_mode and now >= next_graph_read:
                    interaction.observe_services(node.get_service_names_and_types()); next_graph_read = now + 1.
                if interaction_mode and interaction.errors:
                    errors.extend(interaction.errors); break
                if client is not None and ready_at is None:
                    if future is not None and future.done():
                        response = future.result()
                        if response is not None:activity.controllers = {value.name: value.state for value in response.controller}
                        future = None; next_query = now + .2
                    elif future is not None and now - requested >= 1.:
                        client.remove_pending_request(future); future = None; next_query = now + .2
                    if future is None and now >= next_query and client.service_is_ready():
                        future = client.call_async(ListControllers.Request()); requested = now
                if interaction_mode and maps is None and activity.ready(now):
                    maps = owned_maps(log_path, process.pid, environment, sensor_selection=selection)
                    write(out / 'owned_loaded_libraries.json', maps)
                    if hand_effort_mode:interaction.observe_maps(maps)
                if ready_at is None and activity.ready(now) and (not interaction_mode or interaction.ready(now - started)):
                    ready_at = now
                    if future is not None:client.remove_pending_request(future); future = None
                    if maps is None:
                        maps = owned_maps(log_path, process.pid, environment, sensor_selection=selection)
                        write(out / 'owned_loaded_libraries.json', maps)
                        if hand_effort_mode:interaction.observe_maps(maps)
                if ready_at is not None and now - ready_at >= SPEC['dwell_s']:break
                if ready_at is None and now - started >= SPEC['readiness_timeout_s']:
                    errors.append('component readiness deadline exceeded'); break
            observation_end = time.monotonic()
            if ready_at is None:errors.append('required live component activity not established')
            if not activity.ready(observation_end):errors.append('component receipt activity incomplete or stale')
            if interaction_mode and not interaction.ready(observation_end - started):errors.append('graph/exercise gate not established')
            if ready_at is not None and observation_end - ready_at < SPEC['dwell_s']:errors.append('component dwell did not complete')
    except (OSError, ValueError, RuntimeError) as error:errors.append('diagnostic observation: ' + str(error))
    finally:
        observation_end = time.monotonic(); observation = activity.report(observation_end)
        if interaction_mode and (args.exercise=='hand' or hand_effort_mode) and interaction.hand is not None:
            try:retained_exercise = (retained_hand_process(log_path,process.pid,hand_effort=True) if hand_effort_mode
                                    else retained_hand_process(log_path,process.pid))
            except (OSError, ValueError, IndexError) as error:errors.append('exercise retention: ' + str(error))
        selector.close()
        try:
            if future is not None:client.remove_pending_request(future)
            lifecycle = finish_launch(process, environment, log_path, attach_gazebo=True)
            write(out / 'cleanup.json', lifecycle['cleanup']); write(out / 'shutdown_health.json', lifecycle['shutdown_health'])
        finally:
            node.destroy_node(); rclpy.try_shutdown()
    if not lifecycle['strict_shutdown_verified']:errors.append('SDK/launch strict shutdown not verified')
    runtime_files_unchanged = True
    try:
        if config['sdk_sha256'] != sha256(SDK.read_bytes()).hexdigest():
            errors.append('SDK binary changed during probe'); runtime_files_unchanged = False
        if selection['sha256'] != sha256(Path(selection['library_path']).read_bytes()).hexdigest():
            errors.append('selected sensor library changed during probe'); runtime_files_unchanged = False
        if maps is not None and any(sha256(Path(path).read_bytes()).hexdigest() != value for path, value in maps['loaded_ros_libraries'].items()):
            errors.append('loaded SDK library files changed during probe'); runtime_files_unchanged = False
    except OSError as error:
        errors.append('SDK/library identity: ' + str(error)); runtime_files_unchanged = False
    text = log_path.read_text()
    if interaction_mode:
        expected = 2 if args.exercise == 'hand' or hand_effort_mode else 0
        if text.count('Received new action goal') != expected or '[panda_arm_controller]: Received new action goal' in text:
            errors.append('unexpected or missing controller action activity')
        if 'pick_plan_pipeline' in text or 'gazebo_ready_pose' in text:errors.append('unexpected arm/task node')
    elif any(marker in text for marker in ('Received new action goal', 'gazebo_ready_pose', 'gazebo_gripper_smoke_test', 'pick_plan_pipeline')):
        errors.append('unexpected manipulation/action activity in component probe')
    result = dict(final_state='FAILED' if errors else 'SUCCESS', errors=errors, profile=args.profile,
                  observation=observation, ready_observed=ready_at is not None,
                  elapsed_s=time.monotonic() - started, dwell_completed=ready_at is not None and observation_end - ready_at >= SPEC['dwell_s'],
                  observed_dwell_s=observation_end - ready_at if ready_at is not None else None,
                  sdk_maps_verified=maps is not None, strict_shutdown_verified=lifecycle['strict_shutdown_verified'],
                  selected_sensor_verified=maps is not None and maps.get('selected_sensor') == selection,
                  runtime_files_unchanged=runtime_files_unchanged,
                  debugger_observer_interference=True, manipulation_success_claimed=False, root_cause_verified=False)
    if interaction_mode:
        result['read_only_observation'] = result.pop('observation')
        result['read_only_observation']['scope'] = 'collector only, excludes separately launched child exercise'
        result['interaction'] = interaction.report()
        result['retained_exercise_process'] = retained_exercise
    write(out / 'result.json', result); print(json.dumps(result))
    return 1 if errors else 0


if __name__ == '__main__':raise SystemExit(main())
