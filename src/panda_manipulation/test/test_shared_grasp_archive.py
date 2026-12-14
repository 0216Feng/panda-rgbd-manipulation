"""Development evidence stays source-bound and cannot erase lifecycle failures."""

from copy import deepcopy
import hashlib
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from archive_shared_grasp_checks import bind_source, verify_graph
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3
from panda_manipulation.shared_grasp_candidates import shared_payload


def graph(initial=False):
    payload = shared_payload(
        PoseSpec('panda_link0', Vector3(.52, 0., .04), Quaternion(1., 0., 0., 0.)),
        PoseSpec('panda_link0', Vector3(.45, -.08, .041), Quaternion(0., 0., 0., 1.)))
    return dict(policy='shared_palm_v1', candidate_count=24,
                planning_verified=False, physical_execution_verified=False,
                expected_payload=payload, observed_payload=deepcopy(payload),
                observed_messages=3, observed_pose_arrays=2,
                final_state='FAILED' if initial else 'SUCCESS',
                errors=['installed node required forced termination',
                        'installed publications or clean node exit missing'] if initial else [],
                cleanup=dict(graceful_launch_exit=True, residual_owned_group=False,
                             launch_return_code=0, signals=['SIGINT']))


@pytest.mark.parametrize('initial', [False, True])
def test_retains_both_installed_graph_outcomes(initial):
    verify_graph(graph(initial), initial)


@pytest.mark.parametrize('key,value', [
    ('candidate_count', 23), ('candidate_count', True), ('policy', 'legacy'),
    ('planning_verified', True), ('physical_execution_verified', True),
    ('observed_messages', 1), ('observed_messages', True), ('observed_pose_arrays', 1),
    ('final_state', 'FAILED'), ('errors', ['ignored']),
])
def test_graph_missing_or_promoted_contract_fails(key, value):
    result = graph()
    result[key] = value
    with pytest.raises(ValueError):
        verify_graph(result, False)


@pytest.mark.parametrize('key,value', [
    ('graceful_launch_exit', False), ('residual_owned_group', True),
    ('launch_return_code', 1), ('signals', ['SIGINT', 'SIGKILL']),
])
def test_graph_forced_or_unclean_shutdown_fails(key, value):
    result = graph()
    result['cleanup'][key] = value
    with pytest.raises(ValueError, match='clean shutdown'):
        verify_graph(result, False)


@pytest.mark.parametrize('key,value', [('errors', []), ('final_state', 'SUCCESS')])
def test_original_graph_failure_cannot_be_reclassified(key, value):
    result = graph(True)
    result[key] = value
    with pytest.raises(ValueError, match='original lifecycle failure'):
        verify_graph(result, True)


def test_candidate_geometry_cannot_be_changed_in_the_archive():
    result = graph()
    result['observed_payload']['candidates'][0]['grasp_pose']['position']['z'] += .01
    with pytest.raises(ValueError):
        verify_graph(result, False)


def manifest():
    entry = hashlib.sha256(b'source').hexdigest()
    combined = hashlib.sha256(b'file.py\0' + entry.encode() + b'\n').hexdigest()
    return dict(schema_version=1, files={'file.py': entry}, sha256=combined, source_commit='commit')


def test_source_binding_uses_recorded_git_blob():
    calls = []
    def load(commit, path):
        calls.append((commit, path))
        return b'source'
    bindings = bind_source(manifest(), 'commit', load)
    assert calls == [('commit', 'file.py')]
    assert bindings == [dict(path='file.py', commit='commit', sha256=manifest()['files']['file.py'])]


@pytest.mark.parametrize('key,value', [('source_commit', 'other'), ('schema_version', 2),
                                     ('schema_version', True), ('sha256', 'wrong')])
def test_source_binding_tampering_fails(key, value):
    value_manifest = manifest()
    value_manifest[key] = value
    with pytest.raises(ValueError):
        bind_source(value_manifest, 'commit', lambda c, p: b'source')


def test_different_source_blob_fails():
    with pytest.raises(ValueError, match='source digest'):
        bind_source(manifest(), 'commit', lambda c, p: b'other')
