"""Native home archive policy does not upgrade mismatched or forced evidence."""
from copy import deepcopy
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import archive_shared_hand_checks as archive
from test_home_feedback import measured


def inputs(monkeypatch):
    source = 'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp'
    profile = dict(schema_version=1, build_type='Release', cache_sha256='a' * 64,
                   compile_commands_sha256='b' * 64, targets=dict(mtc_manipulation_smoke=dict(
                       source=source, arguments=['c++', '-O3', '-DNDEBUG', '-o', 'output', '-c', 'ROOT/' + source],
                       object_sha256='c' * 64, installed_sha256='d' * 64)))
    config = dict(observe_home_feedback=True, native_services=True, require_clean_shutdown=True,
                  grasp_candidate_policy='shared_palm_v1', gripper_command_policy='shared_hand_goals_v1',
                  source_sha256='sha', source_commit='commit', build_profile_before=profile)
    result = dict(native_result={}, build_profile_after=deepcopy(profile), build_profile_unchanged=True,
                  independent_home_feedback=measured().result(11.))
    cleanup = dict(launch_return_code=0, signals=['SIGINT'],
                   signal_targets=[dict(signal='SIGINT', target='launch_parent')],
                   gazebo_stop_service=dict(requested=True, acknowledged=True, clean_exit_observed=True,
                                            return_code=0, response='data: true'))
    captures = {'experiment_config.json': config, 'result.json': result, 'cleanup.json': cleanup,
                'source_manifest.json': dict(sha256='sha', files={source: 'digest'})}
    monkeypatch.setattr(archive, 'read', lambda path: captures[path.name])
    monkeypatch.setattr(archive, 'bind_source', lambda *args: [dict(path=source, sha256='digest')])
    monkeypatch.setattr(archive, 'verify_native', lambda *args: dict(final_state='SUCCESS'))
    monkeypatch.setattr(archive, 'native_readback_errors', lambda native: [])
    return captures


def test_native_home_capture_keeps_noncohort_scope(monkeypatch):
    inputs(monkeypatch)
    rows, bindings = archive.verify_native_home_capture(Path('/capture'))
    assert len(rows) == 1 and len(bindings) == 1
    assert rows[0]['home_window_verified'] is True
    assert rows[0]['captured_build_profile_unchanged'] is True
    assert rows[0]['attempt'] == 'native_post_terminal_home'
    assert 'paired_comparison_completed' not in rows[0]


@pytest.mark.parametrize('change', [
    'home_off', 'home_bool', 'native_off', 'shutdown_off', 'candidate', 'hand', 'source',
    'build_type', 'build_changed', 'optimization', 'binary_digest', 'command_source',
    'signal', 'signal_target', 'exit', 'exit_bool', 'stop_ack', 'stop_bool', 'stop_response',
])
def test_native_home_configuration_build_and_stop_tampering_is_rejected(monkeypatch, change):
    captured = inputs(monkeypatch)
    config, result, cleanup = (captured[n] for n in ('experiment_config.json', 'result.json', 'cleanup.json'))
    if change in ('home_off', 'home_bool', 'native_off', 'shutdown_off', 'candidate', 'hand', 'source'):
        key, value = {
            'home_off': ('observe_home_feedback', False), 'home_bool': ('observe_home_feedback', 1),
            'native_off': ('native_services', False), 'shutdown_off': ('require_clean_shutdown', False),
            'candidate': ('grasp_candidate_policy', 'legacy'), 'hand': ('gripper_command_policy', 'legacy'),
            'source': ('source_sha256', 'other'),
        }[change]
        config[key] = value
    elif change.startswith('build'):
        if change == 'build_type':
            config['build_profile_before']['build_type'] = 'Debug'
        else:
            result['build_profile_unchanged'] = False
    elif change in ('optimization', 'binary_digest', 'command_source'):
        target = config['build_profile_before']['targets']['mtc_manipulation_smoke']
        if change == 'optimization':
            target['arguments'][1] = '-O0'
        elif change == 'binary_digest':
            target['installed_sha256'] = 'missing'
        else:
            target['arguments'][-1] = 'ROOT/other.cpp'
    elif change.startswith('stop'):
        key, value = {'stop_ack': ('acknowledged', False), 'stop_bool': ('acknowledged', 1),
                      'stop_response': ('response', 'noise\ndata: true')}[change]
        cleanup['gazebo_stop_service'][key] = value
    elif change == 'signal':
        cleanup['signals'].append('SIGTERM')
    elif change == 'signal_target':
        cleanup['signal_targets'][0]['target'] = 'owned_process_group'
    else:
        cleanup['launch_return_code'] = 1 if change == 'exit' else False
    with pytest.raises(ValueError):
        archive.verify_native_home_capture(Path('/capture'))
