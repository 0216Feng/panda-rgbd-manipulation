"""Replay must check the raw scene, not trust a native 'match' label."""
import copy

import pytest
import yaml

from panda_manipulation.execution_scene_readback import POLICY, readback_errors, snapshot_errors


def snapshot(attached=False):
    pose = {'position': dict(x=0.0, y=0.0, z=0.0), 'orientation': dict(x=0.0, y=0.0, z=0.0, w=1.0)}
    obj = dict(id='target_cube', operation=0, header={'frame_id': 'panda_hand' if attached else 'panda_link0'},
               pose=copy.deepcopy(pose), primitives=[dict(type=1, dimensions=[0.05, 0.05, 0.08])],
               primitive_poses=[copy.deepcopy(pose)], meshes=[], mesh_poses=[], planes=[], plane_poses=[],
               subframe_names=[], subframe_poses=[])
    return dict(world={'collision_objects': [] if attached else [obj]},
                robot_state={'attached_collision_objects': [dict(link_name='panda_hand', object=obj,
                    touch_links=['panda_leftfinger', 'panda_rightfinger'])] if attached else []},
                allowed_collision_matrix=dict(entry_names=['target_cube', 'table'],
                    entry_values=[{'enabled': [False, False]}, {'enabled': [False, False]}],
                    default_entry_names=[], default_entry_values=[]))


def result():
    events = []
    for index in range(10):
        stage = f'stage {index}'
        data = yaml.safe_dump(snapshot(attached=3 <= index <= 7))
        for checkpoint in ('after_apply', 'before_command'):
            if checkpoint == 'after_apply':
                events.append(dict(event='scene_applied', stage=stage))
            events.append(dict(event='execution_scene_readback', stage=stage, checkpoint=checkpoint,
                               sequence=2 * index + (1 if checkpoint == 'after_apply' else 2),
                               elapsed_s=0.01, match=True, errors=[], expected_yaml=data, observed_yaml=data))
        events.append(dict(event='controller_command', stage=stage))
    return dict(final_state='SUCCESS', verify_execution_scene=True,
                execution_scene_readback_policy=POLICY, execution_scene_readback_count=20, execution_events=events)


def test_complete_raw_snapshot_replay():
    assert readback_errors(result()) == []


@pytest.mark.parametrize('policy',['native_measured_attachment_suffix_v1','native_measured_attachment_pose_suffix_v2','unknown'])
def test_calibration_guard_accepts_only_declared_policies_and_keeps_immediate_readback(policy):
    from panda_manipulation.execution_scene_readback import guard_errors
    data=result();data['native_payload_calibration_policy']=policy
    # Place the model update between complete guarded commands.
    at=next(i for i,e in enumerate(data['execution_events']) if e['event']=='scene_applied' and e['stage']=='stage 4')
    text=yaml.safe_dump(snapshot(True))
    guard=dict(event='execution_scene_readback',checkpoint='before_calibration',stage='calibrated attachment',
        payload_contact_phase='ATTACHED_LIFT',sequence=1,elapsed_s=.01,match=True,errors=[],expected_yaml=text,observed_yaml=text)
    applied=dict(event='scene_applied',stage='calibrated attachment')
    after=dict(guard,checkpoint='after_apply')
    data['execution_events'][at:at]=[guard,applied,after]
    guards=[e for e in data['execution_events'] if e['event']=='execution_scene_readback']
    for i,e in enumerate(guards,1):e['sequence']=i
    data['execution_scene_readback_count']=len(guards)
    assert bool(guard_errors(data))==(policy=='unknown')
    if policy!='unknown':
        data['execution_events'][at+1]['stage']='other'
        assert guard_errors(data)


@pytest.mark.parametrize('attached', [False, True])
def test_single_ownership_and_quaternion_double_cover(attached):
    first = snapshot(attached)
    second = copy.deepcopy(first)
    obj = second['robot_state']['attached_collision_objects'][0]['object'] if attached else second['world']['collision_objects'][0]
    obj['pose']['orientation']['w'] = -1
    assert snapshot_errors(first, second) == []


@pytest.mark.parametrize('field,value', [('match', False), ('errors', ['bad']), ('elapsed_s', float('nan')),
                                        ('elapsed_s', 2.051), ('elapsed_s', True), ('sequence', 5),
                                        ('observed_yaml', None), ('observed_yaml', '{}')])
def test_rejects_false_or_missing_guard_evidence(field, value):
    data = result()
    data['execution_events'][1][field] = value
    assert readback_errors(data)


def test_rejects_raw_geometry_mismatch_even_if_native_claims_match():
    data = result()
    actual = snapshot()
    actual['world']['collision_objects'][0]['pose']['position']['x'] = 0.01
    data['execution_events'][1]['observed_yaml'] = yaml.safe_dump(actual)
    assert readback_errors(data)


@pytest.mark.parametrize('change', ['missing', 'dual', 'foreign', 'touch', 'frame', 'shape', 'pose', 'acm', 'default', 'ragged'])
def test_rejects_ownership_pose_contact_corruption(change):
    first, second = snapshot(True), snapshot(True)
    attachment = second['robot_state']['attached_collision_objects'][0]
    obj = attachment['object']
    if change == 'missing': second['robot_state']['attached_collision_objects'] = []
    if change == 'dual': second['world'] = snapshot()['world']
    if change == 'foreign': obj['id'] = 'other'
    if change == 'touch': attachment['touch_links'].append('panda_hand')
    if change == 'frame': obj['header']['frame_id'] = 'world'
    if change == 'shape': obj['primitives'][0]['dimensions'][0] = float('inf')
    if change == 'pose': obj['pose']['orientation']['w'] = 0
    if change == 'acm': second['allowed_collision_matrix']['entry_values'][0]['enabled'][1] = True
    if change == 'default': second['allowed_collision_matrix'].update(default_entry_names=['other'], default_entry_values=[True])
    if change == 'ragged': second['allowed_collision_matrix']['entry_values'][0]['enabled'] = []
    assert snapshot_errors(first, second)


def test_matrix_order_and_pose_composition():
    first, second = snapshot(), snapshot()
    second['allowed_collision_matrix']['entry_names'].reverse()
    second['world']['collision_objects'][0]['pose']['position']['z'] = 0.02
    second['world']['collision_objects'][0]['primitive_poses'][0]['position']['z'] = -0.02
    assert snapshot_errors(first, second) == []


@pytest.mark.parametrize('change', ['missing_before', 'wrong_stage', 'missing_after', 'count', 'task_failed'])
def test_no_command_without_its_own_immediate_guard(change):
    data = result()
    if change == 'missing_before': del data['execution_events'][2]
    if change == 'wrong_stage': data['execution_events'][2]['stage'] = 'different'
    if change == 'missing_after': data['execution_events'][1]['checkpoint'] = 'before_command'
    if change == 'count': data['execution_scene_readback_count'] = 0
    if change == 'task_failed': data['final_state'] = 'FAILED'
    assert readback_errors(data)


def test_launch_guard_is_explicit_and_legacy_default_is_unchanged():
    from test_mtc_gazebo_smoke import load_runner
    from pathlib import Path
    runner = load_runner()
    assert 'verify_execution_scene:=true' not in runner.launch_command(Path('/tmp/out'))
    assert 'verify_execution_scene:=true' in runner.launch_command(Path('/tmp/out'), verify_execution_scene=True)


def test_guard_capture_rejects_incomplete_admission_before_launch(tmp_path):
    from test_mtc_gazebo_smoke import load_runner
    with pytest.raises(SystemExit):
        load_runner().main(['--output-dir', str(tmp_path / 'out'), '--verify-execution-scene'])
    assert not (tmp_path / 'out').exists()


def test_frozen_checker_replays_its_hash_bound_geometry_dependency():
    from test_mtc_gazebo_smoke import load_runner
    runner = load_runner()
    import archive_hand_execution_checks as archive
    paths = [f'src/panda_manipulation/panda_manipulation/{name}.py' for name in ('geometry', 'execution_scene_readback')]
    sources = {path: (runner.ROOT / path).read_bytes() for path in paths}
    manifest = {'files': {path: archive.digest(source) for path, source in sources.items()}}
    checker = archive.frozen_scene_checker('unit_test', manifest, lambda commit, name: sources[name])
    assert checker(result()) == []
    manifest['files'][paths[0]] = '0' * 64
    with pytest.raises(ValueError, match='source differs'):
        archive.frozen_scene_checker('unit_test', manifest, lambda commit, name: sources[name])


@pytest.mark.parametrize('key,value', [('operation', False), ('type', True), ('frame_id', True)])
def test_boolean_cannot_impersonate_typed_ros_fields(key, value):
    first, second = snapshot(), snapshot()
    obj = second['world']['collision_objects'][0]
    if key == 'type': obj['primitives'][0][key] = value
    elif key == 'frame_id': obj['header'][key] = value
    else: obj[key] = value
    assert snapshot_errors(first, second)


def test_empty_touch_links_preserve_explicit_acm_policy_not_a_new_permission():
    first, second = snapshot(True), snapshot(True)
    second['robot_state']['attached_collision_objects'][0]['touch_links'] = []
    assert snapshot_errors(first, second)
    first['robot_state']['attached_collision_objects'][0]['touch_links'] = []
    assert snapshot_errors(first, second) == []


@pytest.mark.parametrize('defaults,flags,allowed', [([], [], True), (['target_cube'], [True], False),
                                                 (['target_cube', 'table'], [True, False], True)])
def test_dropped_false_row_respects_default_permissions(defaults, flags, allowed):
    first, second = snapshot(), snapshot()
    for value in (first, second):
        value['allowed_collision_matrix'].update(default_entry_names=defaults, default_entry_values=flags)
    second['allowed_collision_matrix'].update(entry_names=['target_cube'], entry_values=[{'enabled': [False]}])
    assert (snapshot_errors(first, second) == []) is allowed


def test_dropped_allowed_row_is_not_equivalent():
    first, second = snapshot(), snapshot()
    first['allowed_collision_matrix']['entry_values'][0]['enabled'][1] = True
    first['allowed_collision_matrix']['entry_values'][1]['enabled'][0] = True
    second['allowed_collision_matrix'].update(entry_names=['target_cube'], entry_values=[{'enabled': [False]}])
    assert snapshot_errors(first, second)


def test_finite_inputs_cannot_hide_overflow_in_composed_position():
    value = snapshot()
    obj = value['world']['collision_objects'][0]
    obj['pose']['position']['x'] = 1e308
    obj['primitive_poses'][0]['position']['x'] = 1e308
    assert snapshot_errors(value, value)
