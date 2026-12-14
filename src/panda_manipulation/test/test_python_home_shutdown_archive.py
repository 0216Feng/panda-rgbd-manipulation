import json

import pytest

from test_home_feedback import measured
from test_shared_hand_archive import archive, fixture


def capture(directory, failed_shutdown=False):
    result = fixture(directory)
    result['pipeline_result'].update(execute_trajectories=True, visualize_only_execution=False)
    home = measured().result(11.)
    cleanup = dict(graceful_launch_exit=not failed_shutdown, residual_owned_group=False,
                   launch_return_code=1 if failed_shutdown else 0,
                   signals=['SIGINT'], log_drain_completed=True, log_drain_errors=[],
                   gazebo_stop_service=dict(requested=True, acknowledged=True, clean_exit_observed=True,
                                            return_code=0, response='data: true'))
    result['physical_row'].update(home_feedback=home, lifecycle=dict(cleanup=cleanup))
    result['strict_shutdown_verified'] = not failed_shutdown
    if failed_shutdown:
        result.update(final_state='FAILED', errors=['complete launch shutdown health was not verified'])
    config = archive.read(directory / 'experiment_config.json')
    config.update(observe_home_feedback=True, require_clean_shutdown=True,
                  gazebo_server_backend='native', move_group_lifecycle_fix=True)
    (directory / 'experiment_config.json').write_text(json.dumps(config))
    save(directory, result)
    return result


def save(directory, result, extra=''):
    log = directory / 'trial_001.log'
    existing = [line for line in log.read_text().splitlines()
                if 'Home feedback: ' not in line and not line.startswith('[INFO]') and 'process has died' not in line]
    existing[0] = '[gazebo_pick_pipeline] ' + json.dumps(result['pipeline_result'])
    output = '\n'.join(existing + [
        '[home_feedback_observer] Home feedback: ' + json.dumps(result['physical_row']['home_feedback']),
        '[INFO] [gzserver-1]: process started with pid [1]',
        '[INFO] [observer-2]: process started with pid [2]',
        '[INFO] [gzserver-1]: process has finished cleanly [pid 1]',
        '[INFO] [observer-2]: process has finished cleanly [pid 2]', extra])
    log.write_text(output)
    lifecycle = result['physical_row']['lifecycle']
    cleanup = lifecycle['cleanup']
    health = archive.shutdown_report(output, cleanup['graceful_launch_exit'])
    health['gazebo_stop_acknowledged'] = cleanup['gazebo_stop_service']['acknowledged']
    health['verified'] = bool(health['verified'] and cleanup['gazebo_stop_service']['acknowledged']
                              and cleanup['gazebo_stop_service']['clean_exit_observed']
                              and cleanup['residual_owned_group'] is False
                              and cleanup['log_drain_completed'] and not cleanup['log_drain_errors'])
    lifecycle.update(shutdown_health=health, strict_shutdown_verified=health['verified'])
    for name, value in [('result.json', result), ('cleanup.json', cleanup), ('shutdown_health.json', health)]:
        (directory / name).write_text(json.dumps(value))


@pytest.mark.parametrize('failed', [False, True])
def test_measured_home_and_shutdown_recomputed_without_promoting_physical_only_success(tmp_path, failed):
    result = capture(tmp_path, failed)
    row = archive.verify_python(tmp_path)
    assert row['independent_physical_state'] == 'SUCCESS'
    assert row['final_state'] == result['final_state']
    assert row['strict_shutdown_verified'] is (not failed)


@pytest.mark.parametrize('change', ['home_positions', 'home_age', 'home_stamp', 'home_tolerance',
                                  'home_scope', 'home_error', 'home_window', 'log', 'exit_code',
                                  'forced', 'stop_response', 'config', 'health_sidecar'])
def test_home_or_shutdown_evidence_cannot_be_detached_or_promoted(tmp_path, change):
    result = capture(tmp_path)
    home = result['physical_row']['home_feedback']
    cleanup = result['physical_row']['lifecycle']['cleanup']
    if change == 'home_positions':
        home['samples'][-1]['positions'][0] = .04
    elif change == 'home_age':
        home['latest_receipt_age_s'] = 1.
    elif change == 'home_stamp':
        home['samples'][-1]['stamp_ns'] = home['samples'][-2]['stamp_ns']
    elif change == 'home_tolerance':
        home['home_tolerance_rad'] = .2
    elif change == 'home_scope':
        home['initial_home_substituted'] = True
    elif change == 'home_error':
        home['errors'] = ['unretained home failure']
    elif change == 'home_window':
        home['observation_elapsed_s'] = .5
    elif change == 'exit_code':
        cleanup['launch_return_code'] = 1
    elif change == 'forced':
        cleanup['signals'].append('SIGKILL')
    elif change == 'stop_response':
        cleanup['gazebo_stop_service']['response'] = 'data: false'
    if change == 'config':
        config = archive.read(tmp_path / 'experiment_config.json')
        config['gazebo_server_backend'] = 'cli'
        (tmp_path / 'experiment_config.json').write_text(json.dumps(config))
    elif change == 'health_sidecar':
        (tmp_path / 'shutdown_health.json').write_text('{}')
    elif change == 'log':
        (tmp_path / 'trial_001.log').write_text((tmp_path / 'trial_001.log').read_text() + '\nprocess has died')
    else:
        save(tmp_path, result)
    with pytest.raises(ValueError):
        archive.verify_python(tmp_path)
