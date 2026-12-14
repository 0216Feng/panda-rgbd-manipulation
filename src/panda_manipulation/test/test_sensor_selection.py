"""Explicit diagnostic plugin selection requires the actual native SDK map."""
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import run_sdk_exit_probe as probe
import run_gazebo_physics_benchmark as physics


@pytest.mark.parametrize('implementation', ['stock', 'serialized'])
def test_selection_is_explicit_hashed_and_environment_change_is_process_local(tmp_path, monkeypatch, implementation):
    stock = tmp_path / 'sdk' / probe.SENSOR_NAME
    stock.parent.mkdir(); stock.write_bytes(b'stock fixture')
    candidate = tmp_path / 'install/panda_gazebo_sensors/lib/panda_gazebo_sensors' / probe.SENSOR_NAME
    candidate.parent.mkdir(parents=True); candidate.write_bytes(b'serialized fixture')
    monkeypatch.setattr(probe, 'ROOT', tmp_path); monkeypatch.setattr(probe, 'STOCK_SENSOR', stock)
    selection = probe.select_sensor_library(implementation)
    expected = stock if implementation == 'stock' else candidate
    assert selection == dict(policy='sdk_sensor_selection_v2', implementation=implementation,
        library_path=str(expected), sha256=sha256(expected.read_bytes()).hexdigest())
    env = {'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(['/inherited', str(expected.parent)]), 'GZ_PARTITION': 'owned'}
    changed = probe.sensor_environment(env, selection)
    assert changed['GZ_SIM_SYSTEM_PLUGIN_PATH'] == os.pathsep.join([str(expected.parent), '/inherited'])
    assert env['GZ_SIM_SYSTEM_PLUGIN_PATH'].startswith('/inherited') and changed['GZ_PARTITION'] == 'owned'


def test_missing_or_unknown_selection_fails_before_launch(tmp_path, monkeypatch):
    monkeypatch.setattr(probe, 'ROOT', tmp_path)
    with pytest.raises(OSError):probe.select_sensor_library('serialized')
    with pytest.raises(ValueError):probe.select_sensor_library('other')


@pytest.mark.parametrize('fault', ['none', 'missing', 'wrong', 'both', 'changed'])
def test_actual_map_must_contain_only_the_expected_sensor_with_preflight_hash(tmp_path, fault):
    expected = tmp_path / 'selected' / probe.SENSOR_NAME; expected.parent.mkdir(); expected.write_bytes(b'selected')
    other = tmp_path / 'other' / probe.SENSOR_NAME; other.parent.mkdir(); other.write_bytes(b'other')
    selection = dict(policy='sdk_sensor_selection_v1', implementation='serialized', library_path=str(expected),
                     sha256=sha256(expected.read_bytes()).hexdigest())
    paths = {'none': {expected}, 'missing': set(), 'wrong': {other}, 'both': {expected, other}, 'changed': {expected}}[fault]
    if fault == 'changed':expected.write_bytes(b'changed')
    if fault == 'none':assert probe.verify_selected_sensor(paths, selection) == selection
    else:
        with pytest.raises(ValueError):probe.verify_selected_sensor(paths, selection)


@pytest.mark.parametrize('selected_name', ['libgz-sim-sensors-system.so', 'libgz-sim8-sensors-system.so.8.11.0'])
@pytest.mark.parametrize('fault', ['none', 'stock_instead', 'duplicate', 'deleted'])
def test_owned_sdk_map_verification_includes_selected_library_outside_ros_prefix(tmp_path, monkeypatch, fault, selected_name):
    sdk = tmp_path / 'sdk'; sdk.write_bytes(b'SDK')
    ros = tmp_path / 'ros'; ros.mkdir(); core = ros / 'libgz-sim8.so.8.11.0'; core.write_bytes(b'core')
    selected = tmp_path / 'isolated' / selected_name; selected.parent.mkdir(); selected.write_bytes(b'selected')
    stock = ros / probe.SENSOR_NAME; stock.write_bytes(b'stock')
    selection = dict(library_path=str(selected), sha256=sha256(selected.read_bytes()).hexdigest(),
                     policy='sdk_sensor_selection_v1', implementation='serialized')
    base = tmp_path / 'proc/123'; base.mkdir(parents=True)
    fields = ['S', '222', '222'] + ['0'] * 19; fields[19] = '100'
    (base / 'stat').write_text('123 (gzserver) ' + ' '.join(fields))
    (base / 'exe').symlink_to(sdk); (base / 'environ').write_bytes(b'GZ_PARTITION=owned\0')
    paths = [core, stock if fault == 'stock_instead' else selected]
    if fault == 'duplicate':paths.append(stock)
    (base / 'maps').write_text(''.join('1000-2000 r-xp 0 00:00 1 ' + str(path) +
        (' (deleted)' if fault == 'deleted' and path == selected else '') + '\n' for path in paths))
    marker = dict(pid=123, pgid=222, owner_pid=os.getpid(), start_ticks=100, sha256=sha256(sdk.read_bytes()).hexdigest())
    log = tmp_path / 'log'; log.write_text('PANDA_GAZEBO_ATTACHABLE ' + json.dumps(marker) + '\n')
    monkeypatch.setattr(probe, 'SDK', sdk)
    if fault == 'none':
        result = probe.owned_maps(log, 222, dict(GZ_PARTITION='owned'), proc_root=tmp_path / 'proc',
                                  library_root=ros, sensor_selection=selection)
        assert result['selected_sensor'] == selection and str(selected) not in result['loaded_ros_libraries']
    else:
        with pytest.raises((OSError, ValueError)):
            probe.owned_maps(log, 222, dict(GZ_PARTITION='owned'), proc_root=tmp_path / 'proc',
                             library_root=ros, sensor_selection=selection)


def test_source_manifest_covers_new_native_package_implementation_and_build_inputs():
    files = physics.benchmark_source_manifest()['files']
    for path in ('src/panda_gazebo_sensors/third_party/gz_sim8/Sensors.cc',
                 'src/panda_gazebo_sensors/third_party/gz_sim8/Sensors.hh',
                 'src/panda_gazebo_sensors/third_party/gz_sim8/UPSTREAM.json',
                 'src/panda_gazebo_sensors/CMakeLists.txt', 'src/panda_gazebo_sensors/package.xml'):
        assert files[path] == sha256((ROOT / path).read_bytes()).hexdigest()


@pytest.mark.parametrize('version', ['v1', 'v2', 'v3'])
def test_protocol_keeps_same_world_graph_actions_deadlines_and_counterbalanced_four_per_impl(version):
    from collections import Counter
    from panda_manipulation.sdk_interaction_probe import SPEC
    protocol = json.loads((ROOT / ('docs/protocols/sdk_sensor_selection_' + version + '.json')).read_text())
    assert protocol['warmup_floor_s'] == SPEC['warmup_floor_s'] == 30.
    assert protocol['readiness_timeout_s'] == SPEC['readiness_timeout_s'] == 60.
    assert protocol['dwell_s'] == SPEC['dwell_s'] == 20.
    assert protocol['stop_exit_wait_s'] == protocol['gdb_snapshot_timeout_s'] == 5.
    assert protocol['graph'] == 'extended_moveit' and protocol['exercise'] == 'hand'
    assert protocol['world_sha256'] == sha256(physics.DEFAULT_WORLD_PATH.read_bytes()).hexdigest()
    assert protocol['hand_targets_m'] == SPEC['expected_hand_targets_m'] == [.015, .04]
    values = [case['sensor_implementation'] for case in protocol['cases']]
    assert len(protocol['cases']) == len({case['case_id'] for case in protocol['cases']}) == 8
    assert Counter(values) == dict(stock=4, serialized=4)
    assert values == ['stock', 'serialized', 'serialized', 'stock', 'serialized', 'stock', 'stock', 'serialized']
    assert protocol['root_cause_claimed'] is protocol['full_task_repair_claimed'] is False


def test_pinned_native_source_extensions_keep_lf_when_cloned_on_windows():
    attributes = (ROOT / '.gitattributes').read_text().splitlines()
    assert '*.cc text eol=lf' in attributes and '*.hh text eol=lf' in attributes


def test_stock_symlink_canonicalizes_to_versioned_sdk_library_without_losing_map_identity(tmp_path, monkeypatch):
    canonical = tmp_path / 'libgz-sim8-sensors-system.so.8.11.0'
    canonical.write_bytes(b'canonical stock')
    alias = tmp_path / probe.SENSOR_NAME; alias.symlink_to(canonical)
    monkeypatch.setattr(probe, 'STOCK_SENSOR', alias)
    selection = probe.select_sensor_library('stock')
    assert selection['library_path'] == str(canonical)
    assert probe.verify_selected_sensor({canonical}, selection) == selection


@pytest.mark.parametrize('implementation', ['stock', 'serialized'])
def test_absolute_world_binding_preserves_every_other_xml_field_and_base_bytes(tmp_path, implementation):
    source = physics.DEFAULT_WORLD_PATH.read_bytes()
    original_root = ET.fromstring(source, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    expected = ET.tostring(original_root)
    selected = str(tmp_path / implementation / probe.SENSOR_NAME)
    output, report = probe.bind_sensor_world(source, dict(library_path=selected))
    root = ET.fromstring(output, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    sensors = [node for node in root.findall('./world/plugin') if node.get('name') == 'gz::sim::systems::Sensors']
    assert len(sensors) == 1 and sensors[0].get('filename') == selected
    sensors[0].set('filename', 'gz-sim-sensors-system')
    assert ET.tostring(root) == expected and physics.DEFAULT_WORLD_PATH.read_bytes() == source
    assert report == dict(policy='sdk_absolute_sensor_world_v1', base_world_sha256=sha256(source).hexdigest(),
        derived_world_sha256=sha256(output).hexdigest(), normalized_base_xml_sha256=sha256(expected).hexdigest(),
        original_sensor_filename='gz-sim-sensors-system', selected_sensor_filename=selected,
        only_sensor_plugin_filename_changed=True, world_geometry_changed=False)


@pytest.mark.parametrize('fault', ['missing', 'duplicate', 'nested', 'other_filename', 'relative'])
def test_absolute_world_binding_refuses_ambiguous_plugins_or_relative_paths(fault):
    plugin = '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>'
    if fault == 'missing':plugin = ''
    if fault == 'duplicate':plugin += plugin
    if fault == 'nested':plugin = '<model name="nested">' + plugin + '</model>'
    if fault == 'other_filename':plugin = plugin.replace('filename="gz-sim-sensors-system"', 'filename="already_changed"')
    source = ('<sdf version="1.9"><world name="test">' + plugin + '</world></sdf>').encode()
    with pytest.raises(ValueError):
        probe.bind_sensor_world(source, dict(library_path='relative.so' if fault == 'relative' else '/explicit/library.so'))
