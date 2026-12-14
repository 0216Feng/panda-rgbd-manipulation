"""Offline flat-pad corpus coverage; no source acquisition or motion commands."""

from hashlib import sha256

import pytest

from panda_manipulation import bounded_obstacle_qualification as pad, moving_stop_regression as stop
from panda_manipulation import prospective_scene_regression as prospective, regression_scene as scene
from panda_manipulation import sensor_regression, sensor_runtime as sensor
from panda_manipulation.controlled_target_snapshot import canonical_id
from test_regression_scene import BASE, input_fixture


COMMIT = 'a' * 40


@pytest.fixture
def runtime(tmp_path, monkeypatch):
    sdk = tmp_path / 'gzserver'
    sdk.write_bytes(b'pinned SDK fixture')
    monkeypatch.setitem(sensor_regression.SPEC, 'sdk_sha256', sha256(sdk.read_bytes()).hexdigest())
    library = tmp_path / sensor.SENSOR_NAME
    library.write_bytes(b'library fixture\0' + sensor.BOUNDED_RENDER_POLICY.encode('ascii') + b'\0')
    selection = dict(policy='sdk_sensor_selection_v2', implementation='serialized',
                     library_path=str(library), sha256=sha256(library.read_bytes()).hexdigest())
    return dict(source_commit=COMMIT, dirty='', selected_sensor_runtime=sensor.freeze_sensor_runtime(selection, sdk=sdk),
                **{sensor.BOUNDED_RENDER_KEY: sensor.BOUNDED_RENDER_POLICY})


def recorded_sources(registry, frozen, runtime):
    journal = registry.initial_journal(frozen)
    selected = runtime['selected_sensor_runtime']
    for row in journal['sources']:
        name = row['scene_id']
        snapshot, before, _ = input_fixture(name, pacing=scene.PACED_055)
        derived, _ = sensor.bind_sensor_world(before, selected['selected_sensor'])
        snapshot['body'].update(source_commit=COMMIT, world_sha256=sha256(derived).hexdigest())
        snapshot['snapshot_id'] = canonical_id(snapshot['body'])
        context = scene.capture_context(name, snapshot, BASE, selected, pacing=scene.PACED_055)
        row.update(status='RECORDED', collector_return_code=0, verdict=dict(passed=True, integrity_verified=True,
            errors=[], input_binding=dict(scene_id=name, snapshot_id=snapshot['snapshot_id'], context=context,
                world_sha256=sha256(derived).hexdigest(), files_sha256={name: 'f' * 64 for name in registry.SOURCE_FILES},
                acquisition_binding=registry.source_capture_binding(frozen, name))))
    return journal


@pytest.mark.parametrize('family', ('fixed', 'random', 'obstacle', 'stop'))
@pytest.mark.parametrize('mode', ('qualification', 'cohort'))
def test_only_registered_pad_families_seal_typed_inputs_without_changing_the_schedule(runtime, family, mode):
    if family == 'stop':
        registry = stop.pad
        frozen = registry.plan(COMMIT, mode, '1' * 32)
    else:
        registry = pad.pad_qualification_registry if mode == 'qualification' else pad.pad_formal_registry
        frozen = registry.plan(COMMIT, family, mode, '1' * 32)
    journal = recorded_sources(registry, frozen, runtime)
    corpus = registry.make_corpus(frozen, journal, runtime)
    assert len(corpus['body']['inputs']) == len(frozen['body']['sources'])
    assert corpus['body']['plan_id'] == frozen['plan_id']
    assert all(x['context']['body']['sensor_runtime'] == runtime['selected_sensor_runtime'] for x in corpus['body']['inputs'])
    assert all(row['status'] == 'UNRUN' for row in journal['tasks'])


def test_historical_prospective_and_eight_worker_stop_cannot_enroll_the_new_binary(runtime):
    for registry, args in ((prospective, (COMMIT, 'fixed', 'qualification', '2' * 32)),
                           (stop.eight, (COMMIT, 'qualification', '2' * 32))):
        frozen = registry.plan(*args)
        journal = recorded_sources(registry, frozen, runtime)
        with pytest.raises(ValueError, match='pinned input protocol'):
            registry.make_corpus(frozen, journal, runtime)


@pytest.mark.parametrize('damage', ('outer_policy', 'other_context', 'library', 'incomplete'))
def test_flat_pad_seal_rejects_mixed_unverified_or_incomplete_input(runtime, damage):
    registry = pad.pad_qualification_registry
    frozen = registry.plan(COMMIT, 'obstacle', 'qualification', '3' * 32)
    journal = recorded_sources(registry, frozen, runtime)
    if damage == 'outer_policy':
        del runtime[sensor.BOUNDED_RENDER_KEY]
    elif damage == 'other_context':
        binding = journal['sources'][1]['verdict']['input_binding']
        body = binding['context']['body']
        body['sensor_runtime']['selected_sensor']['sha256'] = sensor_regression.SPEC['sensor_sha256']
        binding['context'] = prospective.envelope(body, 'context_id')
    elif damage == 'library':
        from pathlib import Path
        Path(runtime['selected_sensor_runtime']['selected_sensor']['library_path']).write_bytes(b'changed')
    else:
        row = journal['sources'][-1]
        row.update(status='UNRUN', verdict=None)
    with pytest.raises(ValueError):
        registry.make_corpus(frozen, journal, runtime)
