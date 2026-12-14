#!/usr/bin/env python3
"""Analyze one retained Native capture without launching or changing an experiment."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/panda_manipulation'))
from panda_manipulation import calibration_response_diagnostic as diagnostic
from panda_manipulation import calibration_refresh_stress as stress
from panda_manipulation import resumable_experiment as flow


def analyze(capture):
    capture = Path(capture)
    inputs = {}

    def read(name):
        raw = (capture / name).read_bytes()
        inputs[name] = sha256(raw).hexdigest()
        return raw

    task = json.loads(read('result.json'))['native_result']
    checks = [e for e in task['execution_events'] if e.get('event') in (
        'native_calibration_stability', 'native_calibration_stability_rejected')]
    rejected = [e for e in checks if e['event'] == 'native_calibration_stability_rejected']
    result = dict(policy=diagnostic.POLICY, checks=[], stress_response=None,
        original_final_state=task.get('final_state'), physical_refresh_verified=False,
        qualification_passed=False, execution_modified=False, historical_verdicts_modified=False)
    for event in checks:
        reference = event['reference']['pose']
        rotation = diagnostic.rotation_vector(reference, event['sample']['pose'])
        result['checks'].append(dict(event=event['event'], checkpoint=event['checkpoint'],
            reference_sequence=event['reference']['sequence'], sample_sequence=event['sample']['sequence'],
            rotation=rotation, angle_matches_retained=abs(rotation['angle_rad']-event['orientation_delta_rad']) < 5e-8))
        if not result['checks'][-1]['angle_matches_retained']:
            raise ValueError('diagnostic rotation disagrees with retained check')
    if not checks:
        raise ValueError('capture contains no calibration stability observations')
    if (capture / 'calibration_stress_report.json').exists():
        retained = json.loads(read('calibration_stress_report.json'))
        replay = stress.report(read('launch.log').decode('utf-8').splitlines(), task, retained['profile'])
        if replay != retained or not replay['command_lifecycle_verified']:
            raise ValueError('stress command lifecycle does not replay')
        first = [e for e in checks if e['checkpoint'] == 'after_suffix_plan']
        count = task.get('native_calibration_refresh_count')
        if len(first) != 1 or rejected or type(count) is not int or count != 0:
            raise ValueError('response reader currently requires one unrefreshed completed transaction')
        measurement = task['native_payload_calibration']
        if first[0]['reference'] != measurement['sample']:
            raise ValueError('response reference differs from the actual calibration measurement')
        events = replay['events']
        result['stress_response'] = diagnostic.response_report(
            json.loads(read('validator_physical_pose_trace.json')), measurement['sample']['pose'],
            begin=measurement['sampled_monotonic_s'], applied=events[1]['monotonic_s'],
            cleared=events[2]['monotonic_s'], end=first[0]['observed_monotonic_s'],
            torque_world_nm=stress.spec(retained['profile'])['torque_nm'])
        result['command_lifecycle_replayed'] = True
    if any(sha256((capture / name).read_bytes()).hexdigest() != digest for name, digest in inputs.items()):
        raise ValueError('capture changed during analysis')
    result['inputs_sha256'] = inputs
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    capture = args.capture.resolve()
    if output == capture or capture in output.parents:
        parser.error('output must be outside the immutable capture directory')
    result = analyze(capture)
    if any(sha256((capture / name).read_bytes()).hexdigest() != digest
           for name, digest in result['inputs_sha256'].items()):
        raise ValueError('capture changed during analysis')
    flow.atomic(output, result)
    print('Read-only diagnostic written:', output)


if __name__ == '__main__':
    main()
