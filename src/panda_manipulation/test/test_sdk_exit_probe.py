"""Offline component activity and read-only process identity checks."""
import ast
from hashlib import sha256
import importlib.util
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import pytest
from panda_manipulation.sdk_exit_probe import Activity, CONTROLLERS, SPEC

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import run_sdk_exit_probe as probe


def test_machine_protocol_matches_activity_bounds_and_counterbalanced_six_case_design():
    protocol = json.loads((ROOT / 'docs/protocols/sdk_exit_components_v1.json').read_text())
    assert protocol['activity_spec'] == SPEC and len(protocol['cases']) == 6
    assert [case['profile'] for case in protocol['cases']] == ['sensors_only', 'robot_idle', 'robot_idle', 'sensors_only', 'sensors_only', 'robot_idle']
    assert len({case['case_id'] for case in protocol['cases']}) == 6
    assert protocol['no_replacements'] and protocol['stop_exit_wait_s'] == protocol['gdb_snapshot_timeout_s'] == 5.
    assert protocol['root_cause_claimed'] is protocol['formal_reliability_claimed'] is False


def message(stream, index):
    stamp = NS(sec=1, nanosec=index * 100000000)
    if stream == 'clock':return NS(clock=stamp)
    header = NS(stamp=stamp)
    if stream == 'image':return NS(header=header, width=2, height=2, step=6, data=bytes(12))
    if stream == 'points':return NS(header=header, width=1, height=1, point_step=12, row_step=12,
                                    data=bytes(12), fields=[NS(name=axis) for axis in 'xyz'])
    return NS(header=header, name=[f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2'], position=[0.] * 9)


def observed(profile):
    activity = Activity(profile)
    for index in range(5):
        for stream in activity.streams:
            if profile == 'sensors_only' and stream == 'joints':continue
            activity.observe(stream, message(stream, index), 1. + index * .1)
    activity.controllers = {name: 'active' for name in CONTROLLERS}
    return activity


@pytest.mark.parametrize('profile', ['sensors_only', 'robot_idle'])
def test_live_profiles_require_nonempty_advancing_receipts_and_freeze_pre_stop_report(profile):
    activity = observed(profile)
    assert activity.ready(1.45)
    report = activity.report(1.45)
    assert report['ready'] and report['no_action_clients'] and report['no_command_publishers']
    assert not report['point_geometry_or_perception_accuracy_claimed']
    activity.observe('clock', message('clock', 5), 1.5)
    assert report['streams']['clock']['messages'] == 5 and activity.streams['clock']['messages'] == 6
    assert len(report['streams']['image']['first_payload_sha256']) == 64
    assert not activity.ready(2.1)


@pytest.mark.parametrize('fault', ['image', 'points', 'joints', 'clock', 'controllers', 'receipt_time', 'stamp_reversal'])
def test_bad_payloads_incomplete_controllers_or_stale_identity_never_establish_robot_readiness(fault):
    activity = observed('robot_idle')
    if fault == 'controllers':activity.controllers['panda_hand_controller'] = 'inactive'
    else:
        stream = fault if fault in activity.streams else 'image'
        value = message(stream, 5); now = 1.5
        if fault in ('image', 'points'):value.data = b''
        elif fault == 'joints':value.position = [float('nan')] * 9
        elif fault == 'clock':value.clock.nanosec = -1
        elif fault == 'receipt_time':now = .1
        else:value.header.stamp.sec = 0
        activity.observe(stream, value, now)
    assert not activity.ready(1.5)


def test_repeated_stamps_do_not_count_as_active_sensor_stream():
    activity = Activity('sensors_only')
    for index in range(5):
        for stream in ('clock', 'image', 'points'):activity.observe(stream, message(stream, 0), 1. + index * .1)
    assert not activity.ready(1.45)
    with pytest.raises(ValueError):Activity('full_pick')
    assert SPEC['readiness_timeout_s'] == 60. and SPEC['dwell_s'] == 20.


def test_initialization_motion_separates_revolute_radians_from_prismatic_meters():
    activity = observed('robot_idle'); value = message('joints', 5)
    value.position[0] = .02; value.position[7] = .04
    activity.observe('joints', value, 1.5)
    report = activity.report(1.5)
    assert report['maximum_initialization_arm_delta_rad'] == .02
    assert report['maximum_initialization_finger_delta_m'] == .04
    assert 'maximum_initialization_joint_delta_rad' not in report


def test_no_joint_subscription_does_not_claim_zero_arm_or_finger_motion():
    report = observed('sensors_only').report(1.45)
    assert report['maximum_initialization_arm_delta_rad'] is None
    assert report['maximum_initialization_finger_delta_m'] is None


@pytest.mark.parametrize('profile,expected', [('sensors_only', 2), ('robot_idle', 1)])
def test_launch_conditions_isolate_sensors_or_disable_ready_and_gripper_actions(profile, expected):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    path = ROOT / 'src/panda_manipulation/launch/sdk_exit_probe.launch.py'
    spec = importlib.util.spec_from_file_location('_sdk_exit_launch_test', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    context = LaunchContext(); context.launch_configurations['profile'] = profile
    context.launch_configurations['world'] = '/tmp/panda_table.sdf'
    actions = [action for action in module.generate_launch_description().entities if not isinstance(action, DeclareLaunchArgument)]
    enabled = [action for action in actions if action.condition.evaluate(context)]
    assert len(enabled) == expected
    source = path.read_text()
    assert "'move_to_ready': 'false'" in source and "'run_gripper_test': 'false'" in source
    assert 'moveit' not in source.lower() and 'pick_plan_pipeline' not in source


def test_collector_only_subscribes_and_uses_read_only_controller_query():
    tree = ast.parse((ROOT / 'scripts/run_sdk_exit_probe.py').read_text())
    calls = [node.func.attr for node in ast.walk(tree) if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)]
    assert 'create_publisher' not in calls and 'send_goal_async' not in calls and 'create_subscription' in calls
    assert 'ActionClient' not in (ROOT / 'scripts/run_sdk_exit_probe.py').read_text()
    assert 'ListControllers.Request()' in (ROOT / 'scripts/run_sdk_exit_probe.py').read_text()


@pytest.mark.parametrize('fault', ['none', 'owner', 'parent', 'ticks', 'partition', 'sdk_hash', 'empty_maps'])
def test_loaded_library_snapshot_requires_exact_owned_sdk_identity_and_never_signals(tmp_path, monkeypatch, fault):
    sdk = tmp_path / 'sdk'; sdk.write_text('SDK fixture')
    libraries = tmp_path / 'ros'; libraries.mkdir(); library = libraries / 'libexample.so'; library.write_text('library fixture')
    proc = tmp_path / 'proc'; base = proc / '123'; base.mkdir(parents=True)
    fields = ['S', '222', '222'] + ['0'] * 19; fields[19] = '100'
    if fault == 'parent':fields[1] = '999'
    (base / 'stat').write_text('123 (gzserver) ' + ' '.join(fields))
    (base / 'exe').symlink_to(sdk)
    (base / 'environ').write_bytes(b'GZ_PARTITION=' + (b'foreign' if fault == 'partition' else b'owned') + b'\0')
    (base / 'maps').write_text('' if fault == 'empty_maps' else '1000-2000 r-xp 0 00:00 1 ' + str(library) + '\n')
    marker = dict(pid=123, pgid=222, owner_pid=os.getpid(), start_ticks=100, sha256=sha256(sdk.read_bytes()).hexdigest())
    if fault == 'owner':marker['owner_pid'] += 1
    if fault == 'ticks':marker['start_ticks'] += 1
    if fault == 'sdk_hash':marker['sha256'] = 'f' * 64
    log = tmp_path / 'log'; log.write_text('PANDA_GAZEBO_ATTACHABLE ' + json.dumps(marker) + '\n')
    monkeypatch.setattr(probe, 'SDK', sdk)
    if fault == 'none':
        report = probe.owned_maps(log, 222, dict(GZ_PARTITION='owned'), proc_root=proc, library_root=libraries)
        assert report['read_only'] and report['actual_process_maps'] and not report['root_cause_verified']
        assert report['loaded_ros_libraries'] == {str(library): sha256(library.read_bytes()).hexdigest()}
    else:
        with pytest.raises(ValueError):probe.owned_maps(log, 222, dict(GZ_PARTITION='owned'), proc_root=proc, library_root=libraries)
