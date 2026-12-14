"""Offline recipe/admission tests; no new physical samples or cohort passes."""
import ast
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import pytest

from panda_manipulation import regression_scene as scene
from panda_manipulation import regression_cohorts, sensor_regression, sensor_runtime
from panda_manipulation.controlled_target_snapshot import canonical_id

ROOT = Path(__file__).resolve().parents[3]
BASE = (ROOT / 'src/panda_manipulation/worlds/panda_table.sdf').read_bytes()
sys.path.insert(0, str(ROOT / 'scripts'))


def sensor():
    selection = dict(policy='sdk_sensor_selection_v2', implementation='serialized',
                     library_path='/fixture/libgz-sim-sensors-system.so', sha256=sensor_regression.SPEC['sensor_sha256'])
    return dict(policy='pinned_sdk_sensor_runtime_v1', sdk_path='/fixture/gzserver',
                sdk_sha256=sensor_regression.SPEC['sdk_sha256'], selected_sensor=selection)


def input_fixture(scene_id='random.negative_y.01', *, pacing=None, target_pose=None):
    world, _ = scene.prepare_world(BASE, scene_id, pacing=pacing, target_pose=target_pose)
    derived, _, _ = sensor_runtime.prepare_sensor_world(world, sensor()['selected_sensor'], 'absolute_sdf')
    path = ROOT / 'artifacts/baselines/shared_sensor_runtime_20261018/evidence/captures/serialized_source_01/snapshot.json'
    from test_controlled_target_snapshot import snapshot as synthetic_snapshot
    value = json.loads(path.read_text()) if path.is_file() else synthetic_snapshot()
    value['body']['world_sha256'] = sha256(derived).hexdigest()
    value['snapshot_id'] = canonical_id(value['body'])
    return value, world, derived


def parse(value):
    return ET.fromstring(value, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))


def test_default_world_is_byte_identical_and_does_not_rebind_old_protocols():
    assert scene.prepare_world(BASE) == (BASE, None)
    assert json.loads((ROOT / 'docs/regression_cohorts_v1.json').read_text()) == regression_cohorts.protocol_manifest()
    assert json.loads((ROOT / 'docs/regression_cohorts_v2.json').read_text()) == sensor_regression.protocol_manifest()


@pytest.mark.parametrize('family',['fixed','random','obstacle'])
def test_pacing_changes_only_the_sdk_factor_and_cannot_reuse_a_nominal_snapshot(family):
    scene_id=scene.scenes(family)[0]['scene_id']
    pacing=scene.PACED_055
    previous,original,base_derived=input_fixture(scene_id)
    paced,world,derived=input_fixture(scene_id,pacing=pacing)
    a,b=parse(original),parse(world)
    field='./world/physics/real_time_factor'
    assert a.findtext(field)=='1.0' and b.findtext(field)=='0.55'
    b.find(field).text='1.0'
    assert ET.tostring(a)==ET.tostring(b)
    assert paced['snapshot_id']!=previous['snapshot_id'] and base_derived!=derived
    context=scene.capture_context(scene_id,paced,BASE,sensor(),pacing=pacing)
    spec,captured=scene.validate_capture_context(context,paced,BASE,sensor(),pacing=pacing)
    assert captured==world and spec['fixed_world_sha256']==paced['body']['world_sha256']
    with pytest.raises(ValueError,match='source world differ'):
        scene.validate_capture_context(context,paced,BASE,sensor())
    with pytest.raises(ValueError,match='exact-world'):
        scene.require_task_input(scene_id,previous,derived,previous['body']['source_commit'])


def test_pacing_profile_has_no_effect_when_absent_and_rejects_unregistered_values():
    assert scene.pacing_args({})==[]
    with pytest.raises(ValueError):scene.pacing_args({scene.PACING_KEY:None})
    with pytest.raises(ValueError):scene.pacing_args({scene.PACING_KEY:'0.8'})
    with pytest.raises(ValueError):scene.prepare_world(BASE,pacing=scene.PACED_055)


@pytest.mark.parametrize('family', ['fixed', 'random', 'obstacle'])
def test_target_pose_profile_changes_the_single_publisher_and_binds_its_world(family):
    scene_id=scene.scenes(family)[0]['scene_id']
    original, original_record=scene.prepare_world(BASE,scene_id,pacing=scene.PACED_055)
    assert 'target_pose_acquisition' not in original_record
    world, record=scene.prepare_world(BASE,scene_id,pacing=scene.PACED_055,target_pose=scene.TARGET_POSE_100_HZ)
    before, after=parse(original),parse(world)
    assert before.findtext(scene.TARGET_POSE_FREQUENCY)=='30'
    assert after.findtext(scene.TARGET_POSE_FREQUENCY)=='100'
    after.find(scene.TARGET_POSE_FREQUENCY).text='30'
    assert ET.tostring(before)==ET.tostring(after)
    assert record['target_pose_acquisition']==dict(policy=scene.TARGET_POSE_100_HZ,from_hz=30,to_hz=100,
                                                  prior_scene_world_sha256=sha256(original).hexdigest())
    assert record['base_world_sha256']==sha256(BASE).hexdigest()
    assert record['scene_world_sha256']==sha256(world).hexdigest()
    assert not record['setup_truth_used_for_planner_target'] and not record['formal_cohort_qualified']


def test_target_pose_profile_reproduces_the_independently_verified_scene_bytes():
    scene_id='obstacle.negative_y_barrier.06'
    world,_=scene.prepare_world(BASE,scene_id,pacing=scene.PACED_055,target_pose=scene.TARGET_POSE_100_HZ)
    assert sha256(world).hexdigest()=='ff5b6764c379d876f1afea8d7d0fab489cdba3d3760b67c4aeda08d0b77bd156'


def test_target_pose_profile_rejects_mixed_source_and_task_worlds():
    layout='obstacle.negative_y_barrier.06'
    common=dict(pacing=scene.PACED_055)
    options=dict(common,target_pose=scene.TARGET_POSE_100_HZ)
    old,_,old_task_world=input_fixture(layout,**common)
    fresh,world,task_world=input_fixture(layout,**options)
    context=scene.capture_context(layout,fresh,BASE,sensor(),**options)
    spec,context_world=scene.validate_capture_context(context,fresh,BASE,sensor(),**options)
    assert world==context_world and spec['fixed_world_sha256']==fresh['body']['world_sha256']
    assert fresh['snapshot_id']!=old['snapshot_id']
    commit=fresh['body']['source_commit']
    scene.require_task_input(layout,fresh,task_world,commit)
    with pytest.raises(ValueError,match='source world differ'):
        scene.capture_context(layout,old,BASE,sensor(),**options)
    with pytest.raises(ValueError,match='source world differ'):
        scene.validate_capture_context(context,fresh,BASE,sensor(),**common)
    for snapshot,other_world in ((old,task_world),(fresh,old_task_world)):
        with pytest.raises(ValueError,match='exact-world'):
            scene.require_task_input(layout,snapshot,other_world,commit)


def test_target_pose_profile_requires_declaration_pacing_and_unchanged_base():
    layout='obstacle.negative_y_barrier.06'
    policy=scene.TARGET_POSE_100_HZ
    assert scene.target_pose_profile({}) is None
    assert scene.target_pose_profile({scene.TARGET_POSE_PROFILE_KEY:policy})==policy
    with pytest.raises(ValueError,match='unregistered'):
        scene.target_pose_profile({scene.TARGET_POSE_PROFILE_KEY:None})
    with pytest.raises(ValueError,match='registered profile'):
        scene.prepare_world(BASE,layout,pacing=scene.PACED_055,target_pose='gazebo_target_pose_200hz_v1')
    with pytest.raises(ValueError,match='paced declared scene'):
        scene.prepare_world(BASE,layout,target_pose=policy)
    with pytest.raises(ValueError,match='declared scene'):
        scene.prepare_world(BASE,pacing=scene.PACED_055,target_pose=policy)
    with pytest.raises(ValueError,match='unchanged pinned base world'):
        scene.prepare_world(BASE+b'\n',layout,pacing=scene.PACED_055,target_pose=policy)


def test_target_pose_profile_uses_existing_pad_plan_validation_after_unwrapping():
    from capture_controlled_rgbd_snapshot import planned_source_binding
    from panda_manipulation.bounded_obstacle_qualification import pad_formal_registry

    layout='obstacle.negative_y_barrier.06'
    commit='a'*40
    original=pad_formal_registry.plan(commit,'obstacle','cohort','b'*32)
    expected=planned_source_binding(original,layout,commit)
    wrapped=scene.bind_target_pose_acquisition(original,layout)
    assert wrapped['plan_id']!=original['plan_id']
    options=dict(pacing=scene.PACED_055,target_pose=scene.TARGET_POSE_100_HZ)
    plan, pose_plan_id=scene.resolve_target_pose_acquisition(wrapped,layout,**options)
    assert pose_plan_id==wrapped['plan_id']
    assert planned_source_binding(plan,layout,commit)==expected
    assert scene.resolve_target_pose_acquisition(original,layout)==(original,None)
    for invalid in (None,original):
        with pytest.raises(ValueError,match='profile differs'):
            scene.resolve_target_pose_acquisition(invalid,layout,**options)
    with pytest.raises(ValueError,match='profile differs'):
        scene.resolve_target_pose_acquisition(wrapped,layout,pacing=scene.PACED_055)
    with pytest.raises(ValueError,match='plan changed'):
        scene.resolve_target_pose_acquisition(wrapped,'obstacle.negative_y_barrier.03',**options)
    modified=deepcopy(original)
    modified['body']['run_id']='c'*32
    new_wrapper=scene.bind_target_pose_acquisition(modified,layout)
    bad_parent,_=scene.resolve_target_pose_acquisition(new_wrapper,layout,**options)
    with pytest.raises(ValueError,match='stock plan differs'):
        planned_source_binding(bad_parent,layout,commit)


@pytest.mark.parametrize('family', ['fixed','random','obstacle'])
def test_thirty_declared_scenes_cover_exact_original_paired_order(family):
    values = scene.scenes(family)
    cases = regression_cohorts.matrix(family)
    assert len(values) == len({value['scene_id'] for value in values}) == (10 if family=='fixed' else 30)
    assert [case['case_id'].rsplit('.', 1)[0] for case in cases[::2]] == [value['scene_id'] for value in values]
    for value, first, second in zip(values, cases[::2], cases[1::2]):
        assert first['target_xy'] == second['target_xy'] == value['target_xy']
        assert {first['backend'], second['backend']} == {'native', 'python'}
        world, record = scene.prepare_world(BASE, value['scene_id'])
        assert record['formal_cohort_qualified'] is False and record['setup_truth_used_for_planner_target'] is False
        assert record['scene_world_sha256'] == sha256(world).hexdigest()
        assert scene.prepare_world(BASE, value['scene_id']) == (world, record)
        original, changed = parse(BASE), parse(world)
        changed.find('./world/model[@name="target_cube"]/pose').text = original.find('./world/model[@name="target_cube"]/pose').text
        if family == 'obstacle':
            a = original.find('./world/model[@name="obstacle_block"]')
            b = changed.find('./world/model[@name="obstacle_block"]')
            b.find('pose').text = a.find('pose').text
            for left, right in zip(a.findall('.//box/size'), b.findall('.//box/size')):
                right.text = left.text
        assert ET.tostring(original) == ET.tostring(changed), 'non-declared world content changed'


@pytest.mark.parametrize('value', ['random.negative_y.0', 'fixed.nominal.00', 'random.negative_y.01.native',
                                  'random.negative_y.11', 'obstacle.unknown.01', '', True, None])
def test_undeclared_scene_cannot_be_used_as_an_input_context(value):
    with pytest.raises(ValueError):scene.definition(value)


def test_changed_base_and_non_sensor_world_edits_fail_closed():
    with pytest.raises(ValueError, match='pinned base'):
        scene.prepare_world(BASE.replace(b'0.52', b'0.53'), 'random.negative_y.01')
    value, _, _ = input_fixture()
    context = scene.capture_context('random.negative_y.01', value, BASE, sensor())
    spec, world = scene.validate_capture_context(context, value, BASE, sensor())
    assert sha256(world).hexdigest() == spec['base_world_sha256']
    assert spec['fixed_world_sha256'] == value['body']['world_sha256']
    assert all(spec[key] == sensor_regression.SPEC[key] for key in regression_cohorts.SPEC
               if key not in ('fixed_snapshot_id', 'fixed_world_sha256'))
    with pytest.raises(ValueError):sensor_regression.validate_context(context, value)


@pytest.mark.parametrize('fault', ['scene', 'bool_type', 'world', 'snapshot', 'scope', 'runtime', 'sdk', 'input_world'])
def test_context_and_sensor_identity_cannot_be_relabelled(fault):
    value, _, _ = input_fixture()
    runtime = sensor()
    context = scene.capture_context('random.negative_y.01', value, BASE, runtime)
    if fault == 'scene':context['body']['scene']['scene_id'] = 'random.center_y.01'
    elif fault == 'bool_type':context['body']['scene']['formal_cohort_qualified'] = 0
    elif fault == 'world':context['body']['derived_world_sha256'] = 'a' * 64
    elif fault == 'snapshot':context['body']['snapshot_id'] = 'a' * 64
    elif fault == 'scope':context['body']['scope'] = 'formal gate passed'
    elif fault == 'runtime':runtime['selected_sensor']['sha256'] = 'a' * 64
    elif fault == 'sdk':runtime['sdk_sha256'] = 'a' * 64
    else:
        value['body']['world_sha256'] = 'a' * 64
        value['snapshot_id'] = canonical_id(value['body'])
    with pytest.raises(ValueError):scene.validate_capture_context(context, value, BASE, runtime)


@pytest.mark.parametrize('implementation,binding', [('stock', 'absolute_sdf'), ('serialized', 'search_path'), (None, None)])
def test_changed_scene_requires_explicit_sensor_and_controlled_input(implementation, binding):
    with pytest.raises(ValueError):scene.require_capture_options('random.negative_y.01', implementation, binding)


@pytest.mark.parametrize('fault', ['missing', 'geometry', 'admission', 'world', 'source'])
def test_task_refuses_invalid_options_or_old_source_before_motion(fault):
    options = dict(controlled=True, snapshot_file='/snapshot', geometry='shared_nominal_geometry_v1', admission='shared_start_scene_admission_v1')
    if fault == 'missing':options['snapshot_file'] = ''
    elif fault == 'geometry':options['geometry'] = 'legacy'
    elif fault == 'admission':options['admission'] = 'none'
    value, _, derived = input_fixture()
    if fault in ('missing', 'geometry', 'admission'):
        with pytest.raises(ValueError):scene.require_capture_options('random.negative_y.01', 'serialized', 'absolute_sdf', **options)
    else:
        if fault == 'world':derived += b'\n'
        commit = 'a' * 40 if fault == 'source' else value['body']['source_commit']
        with pytest.raises(ValueError):scene.require_task_input('random.negative_y.01', value, derived, commit)


@pytest.mark.parametrize('backend', ['native', 'python'])
def test_changed_scene_command_keeps_full_fixed_execution_limits(backend):
    from panda_manipulation.fixed_regression import command, matrix
    case = next(value for value in matrix('fixed') if value['backend'] == backend)
    expected = command(case, '/out', '/snapshot', '/python')
    assert scene.command(backend, 'random.center_y.01', '/out', '/snapshot', '/python') == expected + [
        '--sensor-implementation', 'serialized', '--sensor-binding', 'absolute_sdf', '--regression-scene', 'random.center_y.01']


@pytest.mark.parametrize('script', ['capture_controlled_rgbd_snapshot.py', 'run_shared_hand_python_smoke.py', 'run_mtc_gazebo_smoke.py'])
def test_each_capture_entrypoint_routes_setup_and_identity_through_shared_recipe(script):
    source = (ROOT / 'scripts' / script).read_text()
    assert "parser.add_argument('--regression-scene',default=None)" in source
    call, = [n for n in ast.walk(ast.parse(source)) if isinstance(n, ast.Call)
             and ast.unparse(n.func) == 'regression_scene.prepare_world']
    assert [ast.unparse(arg) for arg in call.args] == [
        'physics.DEFAULT_WORLD_PATH.read_bytes()', 'args.regression_scene']
    assert {kw.arg: ast.unparse(kw.value) for kw in call.keywords} == {
        'pacing': 'args.simulation_pacing_profile',
        'target_pose': 'args.target_pose_acquisition_profile'}
    assert 'regression_scene.require_capture_options(' in source
    if script != 'capture_controlled_rgbd_snapshot.py':
        assert 'regression_scene.require_task_input(' in source


from test_fixed_regression_runner import synthetic_capture


def declared_capture_fixture(fixture, *, pacing=None, runtime=None):
    """Rebind offline test data only; this does not create a physical observation."""
    import run_fixed_regression as runner
    base, backend, commit = fixture
    config = runner.read(base / 'experiment_config.json')
    result = runner.read(base / 'result.json')
    runtime = sensor() if runtime is None else runtime
    world, record = scene.prepare_world(BASE, 'random.negative_y.01', pacing=pacing)
    derived, binding, _ = sensor_runtime.prepare_sensor_world(world, runtime['selected_sensor'], 'absolute_sdf')
    value = deepcopy(config['controlled_target_snapshot'])
    old_id = value['snapshot_id']
    value['body'].update(world_sha256=sha256(derived).hexdigest(), source_commit=commit)
    value['snapshot_id'] = canonical_id(value['body'])
    def rebind(item):
        if isinstance(item, dict):
            if set(item) == {'snapshot_id', 'body'} and item['snapshot_id'] == old_id:return deepcopy(value)
            return {key: rebind(child) for key, child in item.items()}
        if isinstance(item, list):return [rebind(child) for child in item]
        return value['snapshot_id'] if isinstance(item, str) and item == old_id else item
    result = rebind(result)
    config.update(controlled_target_snapshot=value, regression_scene=record,
        base_world_sha256=sha256(world).hexdigest(), world_sha256=sha256(derived).hexdigest(),
        selected_sensor_runtime_before=runtime, sensor_implementation='serialized',
        sensor_binding='absolute_sdf', sensor_world_binding=binding)
    config['runtime_package_versions'] = {'unit_fixture_only': 'not-a-physical-runtime'}
    result['selected_sensor_runtime'] = dict(policy='full_capture_sensor_runtime_v1', frozen_runtime=runtime,
        verified=True, files_unchanged=True, errors=[], observed_sdk=dict(policy='owned_sdk_sensor_maps_v1',
        identity=dict(pid=123, parent=222, group=222, start_ticks=100, executable=runtime['sdk_path'], state='S', tracer_pid=0),
        selected_sensor=runtime['selected_sensor'], sdk_sha256=runtime['sdk_sha256'], observed_monotonic_s=1.,
        actual_process_maps=True, read_only=True, debugger_involved=False, process_signals_sent=False))
    (base / 'world.sdf').write_bytes(derived)
    for name, data in (('experiment_config.json', config), ('result.json', result)):
        (base / name).write_text(json.dumps(data, allow_nan=False))
    expected = dict(selected_sensor_runtime=runtime, execution_files=config['owned_execution_files_before'],
                    package_versions=config['runtime_package_versions'])
    expected['native' if backend == 'native' else 'prediction'] = config['build_profile_before' if backend == 'native' else 'prediction_build_profile_before']
    if pacing is not None:expected[scene.PACING_KEY]=pacing
    context = scene.capture_context(record['scene_id'], value, BASE, runtime, pacing=pacing)
    return base, backend, commit, value, expected, context


@pytest.mark.parametrize('fault', ['none', 'old_fixed_context', 'scene', 'source', 'world', 'runtime', 'live_guard', 'mixed_context'])
def test_independent_capture_reader_requires_exact_scene_visual_adoption_and_unchanged_full_gates(synthetic_capture, fault):
    import run_fixed_regression as runner
    base, backend, commit, value, expected, context = declared_capture_fixture(synthetic_capture)
    options = dict(source_check=lambda *args: None, expected_runtime=expected, scene_context=context)
    if fault == 'old_fixed_context':
        options.pop('scene_context')
        options['protocol_context'] = sensor_regression.protocol_manifest()
    elif fault == 'mixed_context':options['protocol_context'] = sensor_regression.protocol_manifest()
    elif fault == 'runtime':expected['selected_sensor_runtime']['sdk_sha256'] = 'a' * 64
    elif fault == 'world':(base / 'world.sdf').write_bytes(b'wrong')
    elif fault in ('scene', 'source'):
        config = runner.read(base / 'experiment_config.json')
        if fault == 'scene':config['regression_scene']['target_xy'][0] += .01
        else:config['source_commit'] = 'a' * 40
        (base / 'experiment_config.json').write_text(json.dumps(config))
        if fault == 'source':commit = 'a' * 40
    elif fault == 'live_guard':
        result = runner.read(base / 'result.json')
        task = result['native_result' if backend == 'native' else 'pipeline_result']
        task['controlled_target_snapshot'] = None
        (base / 'result.json').write_text(json.dumps(result))
    result = runner.grade_capture(base, backend, commit, value, **options)
    assert result['passed'] is (fault == 'none'), result['errors']
    if fault != 'none':assert result['errors']


def test_independent_task_reader_accepts_bound_pacing_but_not_nominal_runtime(synthetic_capture):
    import run_fixed_regression as runner
    base, backend, commit, value, expected, context = declared_capture_fixture(
        synthetic_capture, pacing=scene.PACED_055)
    options=dict(source_check=lambda *args:None,scene_context=context)
    result=runner.grade_capture(base,backend,commit,value,expected_runtime=expected,**options)
    assert result['passed'],result['errors']
    nominal=dict(expected);del nominal[scene.PACING_KEY]
    rejected=runner.grade_capture(base,backend,commit,value,expected_runtime=nominal,**options)
    assert not rejected['passed'] and not rejected['integrity_verified']


@pytest.mark.parametrize('fault', ['none', 'untagged', 'changed_file', 'forged_policy', 'observed_library'])
def test_bounded_render_input_and_task_replay_bind_the_installed_variant(synthetic_capture, tmp_path, monkeypatch, fault):
    import run_fixed_regression as runner

    sdk = tmp_path / 'gzserver'
    sdk.write_bytes(b'pinned SDK for replay fixture')
    monkeypatch.setitem(sensor_regression.SPEC, 'sdk_sha256', sha256(sdk.read_bytes()).hexdigest())
    library = tmp_path / sensor_runtime.SENSOR_NAME
    library.write_bytes(b'test fixture\0' + sensor_runtime.BOUNDED_RENDER_POLICY.encode('ascii') + b'\0')
    selection = dict(sensor()['selected_sensor'], library_path=str(library), sha256=sha256(library.read_bytes()).hexdigest())
    runtime = sensor_runtime.freeze_sensor_runtime(selection, sdk=sdk)
    key = sensor_runtime.BOUNDED_RENDER_KEY
    assert runtime[key] == sensor_runtime.BOUNDED_RENDER_POLICY
    base, backend, commit, value, expected, context = declared_capture_fixture(
        synthetic_capture, pacing=scene.PACED_055, runtime=runtime)
    spec, _ = scene.validate_capture_context(context, value, BASE, runtime, pacing=scene.PACED_055)
    assert spec['sensor_sha256'] == selection['sha256'] and spec[key] == runtime[key]
    assert sensor_regression.SPEC['sensor_sha256'] != spec['sensor_sha256']
    if fault == 'untagged':
        runtime.pop(key)
    elif fault == 'changed_file':
        library.write_bytes(library.read_bytes() + b'edited')
    elif fault == 'forged_policy':
        library.write_bytes(b'different library without the compiled marker')
        runtime['selected_sensor']['sha256'] = sha256(library.read_bytes()).hexdigest()
    elif fault == 'observed_library':
        report = runner.read(base / 'result.json')
        report['selected_sensor_runtime']['observed_sdk']['selected_sensor']['sha256'] = sensor_regression.SPEC['sensor_sha256']
        (base / 'result.json').write_text(json.dumps(report))
    graded = runner.grade_capture(base, backend, commit, value, source_check=lambda *args: None,
                                  expected_runtime=expected, scene_context=context)
    assert graded['passed'] is (fault == 'none'), graded['errors']
    assert graded['integrity_verified'] is (fault == 'none')
