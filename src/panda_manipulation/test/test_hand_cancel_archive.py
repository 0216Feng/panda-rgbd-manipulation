import hashlib
import importlib.util
from pathlib import Path
import sys

import pytest

from test_hand_stop_feedback import pipeline, observed


def archive():
    root = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(root / 'scripts'))
    spec = importlib.util.spec_from_file_location('hand_cancel_archive_test', root / 'scripts/archive_hand_cancel_checks.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    paths = ['src/panda_manipulation/panda_manipulation/' + name + '.py' for name in
             ('hand_cancellation', 'home_feedback', 'shared_hand_execution', 'hand_stop_feedback')]
    paths.append('scripts/run_shared_hand_cancel_smoke.py')
    blobs = {path: (root / path).read_bytes() for path in paths}
    manifest = dict(files={path: hashlib.sha256(blob).hexdigest() for path, blob in blobs.items()})
    return module, manifest, blobs


def test_hash_bound_checker_replays_failure_scope_independently_of_current_imports(monkeypatch):
    import panda_manipulation.hand_stop_feedback as current
    module, manifest, blobs = archive()
    checker, extract = module.frozen_checker('unit_test_source', manifest, lambda commit, name: blobs[name])
    data, report = pipeline(), observed().result(11.)
    monkeypatch.setattr(current, 'probe_errors', lambda value: ['changed current verifier'])
    row = dict(final_state='FAILED', pipeline_state='FAILED',
               reason='pick pipeline failed: gripper_open: development hand cancellation probe',
               lifecycle=dict(strict_shutdown_verified=True))
    assert checker(data, report, row) == []
    assert extract('') == {}
    assert not any(name.startswith('_panda_owned_cancel_frozen_unit_test_source') for name in sys.modules)


@pytest.mark.parametrize('name', ['hand_cancellation', 'hand_stop_feedback', 'wrapper'])
def test_changed_hash_bound_source_cannot_be_replayed(name):
    module, manifest, blobs = archive()
    path = ('scripts/run_shared_hand_cancel_smoke.py' if name == 'wrapper'
            else 'src/panda_manipulation/panda_manipulation/' + name + '.py')
    manifest['files'][path] = '0' * 64
    with pytest.raises(ValueError, match='hash differs'):
        module.frozen_checker('unit_test_source', manifest, lambda commit, path: blobs[path])
    assert not any(key.startswith('_panda_owned_cancel_frozen_unit_test_source') for key in sys.modules)


def native_archive():
    module, manifest, blobs = archive()
    path = 'src/panda_manipulation/panda_manipulation/native_hand_cancel.py'
    blobs[path] = (Path(__file__).resolve().parents[3] / path).read_bytes()
    manifest['files'][path] = hashlib.sha256(blobs[path]).hexdigest()
    return module, manifest, blobs


@pytest.mark.parametrize('case',['copy','link','foreign_link','mismatched_link_hash','unknown','mixed'])
def test_native_archive_distinguishes_link_identity_from_rpath_normalized_copy(case):
    module,_,_=archive();name='mtc_manipulation_smoke'
    target=dict(build_binary_sha256='a'*64,normalized_build_sha256='b'*64,installed_sha256='b'*64,
                build_install_normalization='cmake_rpath_remove_v1')
    if case in ('link','foreign_link','mismatched_link_hash'):
        target.update(build_install_normalization='resolved_build_symlink_v1',
                      build_symlink_target=f'build/panda_manipulation_cpp/{name}',build_binary_sha256='b'*64)
    if case=='foreign_link':target['build_symlink_target']='foreign/'+name
    elif case=='mismatched_link_hash':target['build_binary_sha256']='a'*64
    elif case=='unknown':target['build_install_normalization']='raw_hash_only'
    elif case=='mixed':target['build_symlink_target']=f'build/panda_manipulation_cpp/{name}'
    assert module.native_install_binding_valid(target,name) is (case in ('copy','link'))


def test_native_checker_uses_hash_bound_raw_schema_not_current_python_task_checker(monkeypatch):
    from test_native_hand_cancel import native, observed, physical
    import panda_manipulation.native_hand_cancel as current
    module, manifest, blobs = native_archive()
    checker, extract = module.frozen_checker('native_unit_test', manifest,
                                             lambda commit, name: blobs[name], native=True)
    monkeypatch.setattr(current, 'capture_errors', lambda *args: ['changed current checker'])
    assert checker(native(), observed().finish(11.), physical()) == []
    assert extract is None
    assert not any(name.startswith('_panda_owned_cancel_frozen_native_unit_test') for name in sys.modules)


def test_native_frozen_checker_rejects_changed_source_and_preserves_legacy_replay():
    module, manifest, blobs = native_archive()
    manifest['files']['src/panda_manipulation/panda_manipulation/native_hand_cancel.py'] = '0' * 64
    with pytest.raises(ValueError, match='hash differs'):
        module.frozen_checker('native_unit_test', manifest, lambda commit, path: blobs[path], native=True)
    # The legacy Python schema remains independently frozen without needing native source.
    checker, extract = module.frozen_checker('legacy_unit_test', manifest, lambda commit, path: blobs[path])
    assert callable(checker) and callable(extract)
    assert not any(name.startswith('_panda_owned_cancel_frozen_native_unit_test') for name in sys.modules)
