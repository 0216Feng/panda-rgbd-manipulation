"""Numerical-mode observations cannot be silently promoted to safety evidence."""

from copy import deepcopy
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import archive_conditioning_integration as archive


def observation(index=7):
    capture = ROOT / 'artifacts/baselines/m2_conditioning_integration_v1_20261003/capture'
    snapshot = json.loads((capture / 'study_manifest.json').read_text())
    row = json.loads((capture / 'measurements.json').read_text())[index - 1]
    directory = capture / row['capture_directory']
    result = json.loads((directory / 'result.json').read_text())
    manifest = json.loads((directory / 'manifest.json').read_text())
    trial = snapshot['matrix'][index - 1]
    log = 'Info: ' + json.dumps(result['task_result'], separators=(',', ':')) + '\n'
    for search in row['native_search']:
        log += f'Debug: Planner range detected to be {search["native_range"]}\n'
        log += ('Info: panda_arm/panda_arm[RRTstarkConfigDefault]: Created '
                f'{search["reported_new_states"]} new states. Checked '
                f'{search["reported_rewire_options"]} rewire options. '
                f'{search["reported_goal_states"]} goal states in tree. Final solution cost '
                f'{search["final_solution_cost_token"]}\n')
    return trial, row, result, log, manifest, deepcopy(snapshot['build_profile']), snapshot['protocol']


@pytest.mark.parametrize('index', [1, 2, 7, 8])
def test_free_successes_and_barrier_failures_remain_distinct(index):
    archive.verify_row(*observation(index))


@pytest.mark.parametrize('change', [
    'mode', 'schema', 'samples', 'error', 'reports', 'quality', 'metric',
    'build', 'worker', 'outcome', 'native_payload', 'missing_stats', 'reason', 'timeout',
])
def test_report_or_native_evidence_tampering_is_rejected(change):
    trial, row, result, log, manifest, build, protocol = observation()
    if change == 'mode':
        result['reports'][0]['adaptive_cost_integration'] = False
    elif change == 'schema':
        result['reports'][0]['integration_schema_version'] = 0
    elif change == 'samples':
        result['reports'][0]['integration_samples'] = 227 * result['reports'][0]['integration_edges'] + 1
    elif change == 'error':
        result['reports'][0]['integration_max_accepted_relative_error'] = .002
    elif change == 'reports':
        row['reports'] = []
    elif change == 'quality':
        row['quality_clearance_passed'] = True
    elif change == 'metric':
        row['trajectory_metrics']['conditioning_integrated_cost'] = 0
    elif change == 'build':
        row['build_profile_after']['build_type'] = 'Debug'
    elif change == 'worker':
        row['worker_exit'] = 0
    elif change == 'outcome':
        result['passed'] = True
    elif change == 'native_payload':
        log = log.replace('"reason":', '"edited_reason":')
    elif change == 'missing_stats':
        log = log.split('\n')[0] + '\n'
    elif change == 'reason':
        row['reason'] = 'SUCCESS'
    else:
        row['worker_timeout'] = True
    with pytest.raises(ValueError):
        archive.verify_row(trial, row, result, log, manifest, build, protocol)


def test_empty_world_has_no_infinite_or_zero_clearance_safety_claim():
    args = list(observation(1))
    args[2]['task_result']['minimum_clearance_m'] = 0
    args[1]['trajectory_metrics']['minimum_clearance_m'] = 0
    args[3] = args[3].replace('"minimum_clearance_m":null', '"minimum_clearance_m":0')
    with pytest.raises(ValueError, match='empty-world clearance'):
        archive.verify_row(*args)
