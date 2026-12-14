"""Shared file and owned untraced SDK identity checks; no signal is sent."""
import ast
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import pytest

from panda_manipulation import sensor_runtime as runtime

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import capture_controlled_rgbd_snapshot as capture


def fixture(tmp_path):
    sdk = tmp_path / 'gzserver'; sdk.write_bytes(b'SDK fixture')
    library = tmp_path / 'libgz-sim-sensors-system.so'; library.write_bytes(b'sensor fixture')
    selection = dict(policy='sdk_sensor_selection_v2', implementation='serialized', library_path=str(library), sha256=sha256(library.read_bytes()).hexdigest())
    frozen = runtime.freeze_sensor_runtime(selection, sdk=sdk)
    base = tmp_path / 'proc/123'; base.mkdir(parents=True)
    fields = ['S', '222', '222'] + ['0'] * 19; fields[19] = '100'
    (base / 'stat').write_text('123 (gzserver) ' + ' '.join(fields))
    (base / 'status').write_text('Name:\tgzserver\nTracerPid:\t0\n')
    (base / 'exe').symlink_to(sdk)
    (base / 'environ').write_bytes(b'GZ_PARTITION=owned\0')
    (base / 'maps').write_text('1000-2000 r-xp 0 00:00 1 ' + str(library) + '\n')
    log = tmp_path / 'launch.log'; log.write_text('[INFO] [gzserver-1]: process started with pid [123]\n')
    return sdk, library, selection, frozen, base, fields, log


@pytest.mark.parametrize('fault', ['none', 'parent', 'group', 'dead', 'stopped', 'traced', 'trace_missing', 'partition',
                                 'executable', 'no_marker', 'two_markers', 'wrong_library', 'two_libraries', 'deleted', 'sdk_changed', 'sensor_changed'])
def test_actual_sensor_read_requires_direct_owned_untraced_sdk_and_frozen_files(tmp_path, fault):
    sdk, library, selection, frozen, base, fields, log = fixture(tmp_path)
    if fault == 'parent':fields[1] = '999'
    elif fault == 'group':fields[2] = '999'
    elif fault == 'dead':fields[0] = 'Z'
    elif fault == 'stopped':fields[0] = 'T'
    elif fault == 'traced':(base / 'status').write_text('TracerPid:\t333\n')
    elif fault == 'trace_missing':(base / 'status').write_text('Name:\tgzserver\n')
    elif fault == 'partition':(base / 'environ').write_bytes(b'GZ_PARTITION=foreign\0')
    elif fault == 'executable':
        other = tmp_path / 'other'; other.write_bytes(b'other'); (base / 'exe').unlink(); (base / 'exe').symlink_to(other)
    elif fault == 'no_marker':log.write_text('[INFO] [gdb-1]: process started with pid [123]\n')
    elif fault == 'two_markers':log.write_text(log.read_text() * 2)
    elif fault in ('wrong_library', 'two_libraries'):
        other = tmp_path / 'libgz-sim8-sensors-system.so.8.11.0'; other.write_bytes(b'other')
        value = ('1000-2000 r-xp 0 00:00 1 ' + str(library) + '\n') if fault == 'two_libraries' else ''
        (base / 'maps').write_text(value + '2000-3000 r-xp 0 00:00 1 ' + str(other) + '\n')
    elif fault == 'deleted':(base / 'maps').write_text((base / 'maps').read_text().rstrip() + ' (deleted)\n')
    elif fault == 'sdk_changed':sdk.write_bytes(b'changed')
    elif fault == 'sensor_changed':library.write_bytes(b'changed')
    (base / 'stat').write_text('123 (gzserver) ' + ' '.join(fields))
    if fault == 'none':
        result = runtime.read_owned_sdk_sensor(log, 222, dict(GZ_PARTITION='owned'), frozen, proc_root=tmp_path / 'proc')
        assert result['selected_sensor'] == selection and result['identity']['tracer_pid'] == 0
        assert result['read_only'] and result['actual_process_maps']
        assert result['debugger_involved'] is result['process_signals_sent'] is False
    else:
        with pytest.raises((ValueError, OSError)):
            runtime.read_owned_sdk_sensor(log, 222, dict(GZ_PARTITION='owned'), frozen, proc_root=tmp_path / 'proc')


@pytest.mark.parametrize('changed', ['ticks', 'tracer', 'stopped'])
def test_identity_or_trace_change_during_read_does_not_return_verified_map(tmp_path, monkeypatch, changed):
    sdk, library, selection, frozen, base, fields, log = fixture(tmp_path)
    real = runtime.verify_selected_sensor
    def change(paths, value):
        result = real(paths, value)
        if changed == 'ticks':
            fields[19] = '101'; (base / 'stat').write_text('123 (gzserver) ' + ' '.join(fields))
        elif changed == 'tracer':(base / 'status').write_text('TracerPid:\t333\n')
        else:
            fields[0] = 'T'; (base / 'stat').write_text('123 (gzserver) ' + ' '.join(fields))
        return result
    monkeypatch.setattr(runtime, 'verify_selected_sensor', change)
    with pytest.raises(ValueError):runtime.read_owned_sdk_sensor(log, 222, dict(GZ_PARTITION='owned'), frozen, proc_root=tmp_path / 'proc')


def test_frozen_runtime_owns_a_copy_and_detects_changes(tmp_path):
    sdk, library, selection, frozen, *_ = fixture(tmp_path)
    selection['sha256'] = 'f' * 64
    assert not runtime.runtime_file_errors(frozen)
    library.write_bytes(b'changed')
    assert runtime.runtime_file_errors(frozen)


@pytest.mark.parametrize('mode', ['legacy', 'bounded', 'wrong_sdk', 'changed_world', 'observer', 'different_policy'])
def test_bounded_pad_runtime_pins_sdk_world_and_uninstrumented_opt_in(tmp_path, monkeypatch, mode):
    from panda_manipulation import sensor_regression

    sdk = tmp_path / 'gzserver'
    sdk.write_bytes(b'pinned sdk')
    library = tmp_path / 'install/panda_gazebo_sensors/lib/panda_gazebo_sensors' / runtime.SENSOR_NAME
    library.parent.mkdir(parents=True)
    legacy = b'serialized legacy library'
    bounded = b'opt-in\0' + runtime.BOUNDED_RENDER_POLICY.encode('ascii') + b'\0'
    world = (b'<sdf><world><plugin name="gz::sim::systems::Sensors" '
             b'filename="gz-sim-sensors-system"/></world></sdf>')
    for key, content in (('sdk_sha256', sdk.read_bytes()), ('base_world_sha256', world), ('sensor_sha256', legacy)):
        monkeypatch.setitem(sensor_regression.SPEC, key, sha256(content).hexdigest())
    library.write_bytes({
        'legacy': legacy, 'observer': bounded + b'panda_wait_trace\0', 'different_policy': bounded[:-1] + b'2\0',
    }.get(mode, bounded))
    if mode == 'wrong_sdk':
        sdk.write_bytes(b'other sdk')
    if mode == 'changed_world':
        world += b'\n'
    if mode in ('legacy', 'different_policy'):
        assert runtime.bounded_pad_sensor_runtime(tmp_path, world, sdk=sdk) is None
    elif mode != 'bounded':
        with pytest.raises(ValueError):
            runtime.bounded_pad_sensor_runtime(tmp_path, world, sdk=sdk)
    else:
        result = runtime.bounded_pad_sensor_runtime(tmp_path, world, sdk=sdk)
        selected = result['selected_sensor_runtime']['selected_sensor']
        bound, evidence = runtime.bind_sensor_world(world, selected)
        assert result[runtime.BOUNDED_RENDER_KEY] == runtime.BOUNDED_RENDER_POLICY
        assert selected['sha256'] == sha256(bounded).hexdigest() and evidence['world_geometry_changed'] is False
        assert result['base_runtime_reference_world_sha256'] == sha256(bound).hexdigest()


def test_raster_proof_is_inside_the_owned_sdk_identity_check(tmp_path):
    _,_,_,frozen,base,_,log=fixture(tmp_path)
    env=dict(GZ_PARTITION='owned')
    (base/'environ').write_bytes(b'GZ_PARTITION=owned\0LP_NUM_THREADS=8\0')
    for n in range(8):
        tid=base/'task'/str(123+n)
        tid.mkdir(parents=True)
        (tid/'comm').write_text(f'llvmpipe-{n}\n')
    kwargs=dict(proc_root=tmp_path/'proc',worker_profile='llvmpipe_workers_8')
    evidence=runtime.read_owned_sdk_sensor(log,222,env,frozen,**kwargs)
    assert evidence['raster_workers']['sdk_pid']==evidence['identity']['pid']==123
    assert len(evidence['raster_workers']['threads'])==8
    (base/'task/130/comm').write_text('unknown\n')
    with pytest.raises(runtime.SensorRuntimePending):runtime.read_owned_sdk_sensor(log,222,env,frozen,**kwargs)
    (base/'task/130/comm').write_text('llvmpipe-8\n')
    with pytest.raises(ValueError):runtime.read_owned_sdk_sensor(log,222,env,frozen,**kwargs)


@pytest.mark.parametrize('implementation,binding,expected', [('stock', None, 'search_path'),
    ('serialized', None, 'absolute_sdf'), ('stock', 'absolute_sdf', 'absolute_sdf')])
def test_binding_defaults_keep_stock_bytes_and_explicitly_load_serialized(implementation, binding, expected):
    source = (ROOT / 'src/panda_manipulation/worlds/panda_table.sdf').read_bytes()
    selection = dict(implementation=implementation, library_path='/explicit/library.so')
    value, record, method = runtime.prepare_sensor_world(source, selection, binding)
    assert method == expected
    if expected == 'search_path':assert value == source and record is None
    else:assert record['base_world_sha256'] == sha256(source).hexdigest() and record['derived_world_sha256'] == sha256(value).hexdigest()
    with pytest.raises(ValueError):runtime.prepare_sensor_world(source, selection, 'unknown')


@pytest.mark.parametrize('fault', ['none', 'health', 'ack', 'sdk_exit', 'group'])
def test_source_shutdown_keeps_original_sdk_exit_and_owned_cleanup_requirements(fault):
    health = dict(verified=True)
    cleanup = dict(residual_owned_group=False, gazebo_stop_service=dict(acknowledged=True, clean_exit_observed=True))
    if fault == 'health':health['verified'] = False
    elif fault == 'ack':cleanup['gazebo_stop_service']['acknowledged'] = False
    elif fault == 'sdk_exit':cleanup['gazebo_stop_service']['clean_exit_observed'] = False
    elif fault == 'group':cleanup['residual_owned_group'] = True
    assert bool(capture.source_shutdown_errors(health, cleanup)) == (fault != 'none')


@pytest.mark.parametrize('fault', ['none', 'missing_rgbd', 'unverified_rgbd', 'client', 'bridge', 'replay', 'crashed'])
@pytest.mark.parametrize('policy',capture.ORDERED_TYPED_RGBD_EXIT_POLICIES)
def test_ordered_source_exit_requires_both_bridge_receipts_without_an_acquisition_bridge(monkeypatch, fault, policy):
    import python_execution_lifecycle as lifecycle

    contract=dict(policy=policy,bridge_sha256='b'*64,
                  **{capture.CLIENT_SHA_KEY:'c'*64})
    health=dict(verified=fault!='crashed')
    cleanup=dict(residual_owned_group=False,
        gazebo_stop_service=dict(acknowledged=True,clean_exit_observed=True,**{capture.CLIENT_SHA_KEY:'c'*64}),
        ordered_control_bridge=dict(verified=True,identity=dict(executable_sha256='b'*64)),
        ordered_rgbd_bridge=dict(verified=True,identity=dict(executable_sha256='b'*64)))
    if policy==capture.ORDERED_RECOVERY_RGBD_EXIT:
        contract[capture.SUPERVISOR_SHA_KEY]='e'*64
        cleanup['gazebo_stop_service'][capture.SUPERVISOR_SHA_KEY]='e'*64
    if fault=='missing_rgbd':cleanup.pop('ordered_rgbd_bridge')
    if fault=='unverified_rgbd':cleanup['ordered_rgbd_bridge']=dict(verified=False,error='unit evidence absent')
    if fault=='client':cleanup['gazebo_stop_service'][capture.CLIENT_SHA_KEY]='d'*64
    if fault=='bridge':cleanup['ordered_control_bridge']['identity']['executable_sha256']='d'*64
    calls=[]
    def replay(policy,record,log,*,acquisition_expected):
        assert policy==contract['policy'] and record is cleanup and log=='sealed log'
        assert acquisition_expected is False
        calls.append(log)
        return fault!='replay'
    monkeypatch.setattr(lifecycle,'replay_ordered_exit',replay)
    assert bool(capture.source_shutdown_errors(health,cleanup,ordered_exit=contract,log='sealed log'))==(fault!='none')
    assert bool(calls)==(fault not in ('missing_rgbd','unverified_rgbd','client','bridge'))


@pytest.mark.parametrize('policy,bridge_failure', [
    (None,False),
    *((policy,failed) for policy in capture.ORDERED_TYPED_RGBD_EXIT_POLICIES for failed in (False,True)),
])
def test_source_shutdown_dispatches_the_frozen_client_before_bridge_and_parent_cleanup(monkeypatch,policy,bridge_failure):
    from types import SimpleNamespace
    import python_execution_lifecycle as lifecycle

    process = SimpleNamespace(pid=17)
    env = {'GZ_PARTITION':'source-shutdown-unit'}
    log = Path('/unit/source-launch.log')
    service = {'acknowledged':True,'clean_exit_observed':True}
    calls,errors = [],[]

    def sdk(environment, path, pid, **options):
        assert (environment,path,pid)==(env,log,process.pid)
        calls.append(('sdk',options))
        return service

    def bridges(path,pid,environment,receipt,selected,*,acquisition_expected):
        assert (path,pid,environment,receipt,selected,acquisition_expected)==(log,process.pid,env,service,policy,False)
        calls.append(('bridges',policy))
        if bridge_failure:
            raise ValueError('unit bridge failure')
        return {'ordered_rgbd_bridge':{'verified':True}}

    def parent(which, timeout):
        assert (which,timeout)==(process,15)
        calls.append(('parent',timeout))
        return {'residual_owned_group':False}

    monkeypatch.setattr(capture,'stop_gazebo_service',sdk)
    monkeypatch.setattr(capture,'stop_owned_group',parent)
    monkeypatch.setattr(lifecycle,'stop_ordered_bridges',bridges)
    ordered = {'policy':policy} if policy is not None else None
    result = capture.shutdown_source_capture(process,env,log,ordered,errors)
    expected = {} if policy is None else {'warmed_stop':True}
    if policy==capture.ORDERED_RECOVERY_RGBD_EXIT:
        expected['recovery']=True
    assert calls==[('sdk',expected)]+([('bridges',policy)] if ordered else [])+[('parent',15)]
    assert result['gazebo_stop_service'] is service
    assert ('ordered_rgbd_bridge' in result)==(ordered is not None and not bridge_failure)
    assert errors==(['source ordered exit: unit bridge failure'] if bridge_failure else [])


def test_ordered_source_launch_enables_the_split_bridge_only_for_ordered_exit():
    plain=capture.capture_launch_command('/unit/world.sdf',ordered_exit=False,observe_start=False)
    ordered=capture.capture_launch_command('/unit/world.sdf',ordered_exit=True,observe_start=False)
    assert ordered==plain+['separate_rgbd_bridge:=true']


@pytest.mark.parametrize('mode',['legacy','task_only','ordered_source'])
@pytest.mark.parametrize('policy',capture.ORDERED_TYPED_RGBD_EXIT_POLICIES)
def test_source_command_selects_ordering_from_the_frozen_runtime(tmp_path, mode, policy):
    from types import SimpleNamespace
    from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY
    from run_resumable_random_regression import command

    runtime={}
    if mode!='legacy':
        runtime[EXIT_RUNTIME_KEY]=dict(policy=policy,bridge_sha256='b'*64,
                                      **{capture.CLIENT_SHA_KEY:'c'*64})
        if policy==capture.ORDERED_RECOVERY_RGBD_EXIT:
            runtime[EXIT_RUNTIME_KEY][capture.SUPERVISOR_SHA_KEY]='e'*64
    ordered=mode=='ordered_source'
    if ordered:
        runtime[capture.SOURCE_EXIT_RUNTIME_KEY]=dict(runtime[EXIT_RUNTIME_KEY])
    store=SimpleNamespace(root=tmp_path,plan=dict(body=dict(runtime=runtime)))
    argv=command(store,'sources',dict(scene_id='random.center_y.01'),tmp_path/'source')
    assert (capture.SOURCE_EXIT_OPTION in argv)==ordered
    if ordered:
        assert argv[-2:]==[capture.SOURCE_EXIT_OPTION,policy]
        runtime[capture.SOURCE_EXIT_RUNTIME_KEY]['bridge_sha256']='d'*64
        with pytest.raises(ValueError,match='same warmed client and bridge identities'):
            capture.source_exit_contract(runtime)


def test_source_capture_remains_action_free_and_shared_module_never_signals_or_attaches():
    assert not capture.source_motion_errors('[INFO] [gzserver-1]: process has finished cleanly')
    assert capture.source_motion_errors('[panda_hand_controller]: Received new action goal')
    source = (ROOT / 'scripts/capture_controlled_rgbd_snapshot.py').read_text()
    calls = [node.func.attr for node in ast.walk(ast.parse(source)) if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)]
    assert 'create_publisher' not in calls and 'send_goal_async' not in calls and 'ActionClient' not in source
    shared = (ROOT / 'src/panda_manipulation/panda_manipulation/sensor_runtime.py').read_text()
    assert 'ptrace(' not in shared and 'pidfd_send_signal' not in shared and 'os.kill' not in shared


@pytest.mark.parametrize('fault', ['none', 'pending', 'failed', 'duplicate'])
def test_source_waits_for_existing_spawner_initialization_without_moving_or_extending_deadline(fault):
    starts = ''.join(f'[INFO] [spawner-{i}]: process started with pid [{i}]\n' for i in (1, 2, 3))
    ends = ''.join(f'[INFO] [spawner-{i}]: process has finished cleanly [pid {i}]\n' for i in (1, 2, 3))
    if fault == 'pending':ends = ''
    elif fault == 'failed':ends = ends.replace('finished cleanly [pid 3]', 'died [pid 3, exit code 1]')
    elif fault == 'duplicate':starts += '[INFO] [spawner-3]: process started with pid [3]\n'
    assert capture.source_initialization_complete(starts + ends) == (fault == 'none')


def test_declared_source_keeps_original_input_and_shutdown_thresholds():
    protocol = json.loads((ROOT / 'docs/protocols/shared_sensor_rgbd_source_v1.json').read_text())
    assert protocol['acquisition_timeout_s'] == 120 and protocol['matched_original_observations'] == 10
    assert protocol['maximum_header_age_s'] == .5 and protocol['maximum_stability_spread_m'] == .001
    assert protocol['minimum_received_span_s'] == .2 and protocol['stop_exit_wait_s'] == 5
    assert protocol['manipulation_commands_allowed'] == 0 and protocol['zero_tracer_pid_required']
    assert protocol['debugger_or_attach_wrapper_allowed'] is protocol['full_task_or_stable_qualification_claimed'] is False
    assert protocol['base_world_sha256'] == sha256((ROOT / 'src/panda_manipulation/worlds/panda_table.sdf').read_bytes()).hexdigest()
