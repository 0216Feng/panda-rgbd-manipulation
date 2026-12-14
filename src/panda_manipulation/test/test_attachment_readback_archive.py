import json

import pytest

from test_attachment_readback import finish_phases, start
from test_shared_hand_archive import archive, fixture


def capture(directory, failed_audit=False):
    result = fixture(directory)
    audit = start()
    finish_phases(audit)
    if failed_audit:
        audit.errors.append('scene service unavailable')
    report = audit.result()
    result['physical_row']['attachment_readback'] = report
    if failed_audit:
        result['errors'] = ['independent attachment readback did not pass']
        result['final_state'] = 'FAILED'
    config = archive.read(directory / 'experiment_config.json')
    config['observe_attachment_readback'] = True
    (directory / 'experiment_config.json').write_text(json.dumps(config))
    save(directory, result)
    return result


def save(directory, result):
    report = result['physical_row']['attachment_readback']
    log = directory / 'trial_001.log'
    existing = [line for line in log.read_text().splitlines() if 'Attachment readback: ' not in line]
    log.write_text('\n'.join(existing + ['[attachment_readback_observer] Attachment readback: ' + json.dumps(report)]))
    (directory / 'result.json').write_text(json.dumps(result))


@pytest.mark.parametrize('failed_audit', [False, True])
def test_independent_readback_retains_separate_physical_and_combined_outcomes(tmp_path, failed_audit):
    result = capture(tmp_path, failed_audit)
    verified = archive.verify_python(tmp_path)
    assert verified['independent_physical_state'] == 'SUCCESS'
    assert verified['final_state'] == result['final_state']


@pytest.mark.parametrize('change', ['geometry', 'metrics', 'coverage', 'timeout', 'count', 'superseded',
                                  'error', 'execution', 'policy', 'path_proof', 'log', 'bound',
                                  'candidate', 'generation', 'hash'])
def test_readback_cannot_be_promoted_or_detached_from_actual_geometry(tmp_path, change):
    result = capture(tmp_path)
    report = result['physical_row']['attachment_readback']
    record = report['records'][0]
    if change == 'geometry':
        record['attachment']['object']['primitive_poses'][0]['position']['x'] += .01
    elif change == 'metrics':
        record['position_error_m'] = .01
    elif change == 'coverage':
        report['phases'] = ['descent']
    elif change == 'timeout':
        record['response_elapsed_s'] = 3.
    elif change == 'count':
        report['requests'] = 257
    elif change == 'superseded':
        record['superseded'] = True
    elif change == 'error':
        record.update(final_state='FAILED', reason='scene service unavailable')
    elif change == 'bound':
        report['position_tolerance_m'] = .02
    elif change == 'candidate':
        record['candidate_id'] = 'default_sensor_proposal'
    elif change == 'generation':
        record['candidate_generation'] = report['candidate_generations'] + 1
    elif change == 'hash':
        record['candidate_sha256'] = 'unbound'
    elif change == 'log':
        report['candidate_generations'] += 1
        (tmp_path / 'result.json').write_text(json.dumps(result))
    else:
        report[dict(execution='execution_modified', policy='collision_policy_modified',
                    path_proof='path_collision_proof')[change]] = True
    if change != 'log':
        save(tmp_path, result)
    with pytest.raises(ValueError):
        archive.verify_python(tmp_path)
