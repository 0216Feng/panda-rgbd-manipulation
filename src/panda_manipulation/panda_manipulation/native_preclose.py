"""Replay the native unmasked path admission; not a substitute for physical scoring."""
from copy import deepcopy
from math import ceil, isclose, isfinite

import yaml

from .execution_scene_readback import snapshot_errors
from .shared_payload_contact import phase_errors, phase_acm

POLICY = 'planned_open_native_v1'
NAMES = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
SPEC = dict(policy='planned_open_preclose_v1', stage='approach object', private_phase='READY_WORLD',
            source_phase='APPROACH_WORLD', finger_position_m=.035, required_fraction=1.0,
            global_scene_modified=False, sample_step_rad=.01, max_samples=4096, executed=False)


def sample_grid(path):
    if not isinstance(path, list) or not 2 <= len(path) <= SPEC['max_samples']:
        raise ValueError('native preclose path is incomplete or oversized')
    for row in path:
        if (not isinstance(row, list) or len(row) != 9 or row[-2:] != [.035, .035]
                or any(type(v) not in (int, float) or not isfinite(v) for v in row)):
            raise ValueError('native preclose path does not bind nine finite planned-open joints')
    samples = [path[0][:]]
    for start, end in zip(path, path[1:]):
        delta = max(abs(end[i]-start[i]) for i in range(7))
        count = max(1, ceil(delta/SPEC['sample_step_rad']))
        if len(samples)+count > SPEC['max_samples']:
            raise ValueError('native preclose interpolation exceeds bound')
        for step in range(1, count+1):
            samples.append([start[i]+(end[i]-start[i])*(step/count) for i in range(7)] + [.035, .035])
    return samples


def readback_errors(result):
    try:
        if result['native_preclose_approach_policy'] != POLICY:
            raise ValueError('native planned-open admission policy missing or differs')
        checks = result['native_preclose_approach_checks']
        if not isinstance(checks, list) or len(checks) > 256:
            raise ValueError('native planned-open check records missing or oversized')
        passed = []
        for sequence, check in enumerate(checks, 1):
            if (type(check['sequence']) is not int or check['sequence'] != sequence
                    or any(type(check.get(k)) is not type(v) or check[k] != v for k, v in SPEC.items())
                    or check['joint_names'] != NAMES or check['source_unchanged'] is not True
                    or check['checkpoint'] not in ('planning_filter', 'planned_audit', 'before_command')):
                raise ValueError('native preclose contract, source or sequence differs')
            if check['valid'] is False:
                if not isinstance(check['reason'], str) or not check['reason']:
                    raise ValueError('native rejected path lost its reason')
                continue
            if check['valid'] is not True or check['collision_pairs']:
                raise ValueError('native collision rejection was promoted')
            expected = sample_grid(check['path'])
            samples = check['samples']
            if (type(check['expected_samples']) is not int or check['expected_samples'] != len(expected)
                    or not isinstance(samples, list) or len(samples) != len(expected)
                    or any(not isinstance(row, list) or len(row) != 9 for row in samples)
                    or any(type(actual) not in (int, float) or not isfinite(actual)
                           or not isclose(actual, target, rel_tol=0., abs_tol=1e-12)
                           for row, values in zip(samples, expected) for actual, target in zip(row, values))):
                raise ValueError('native full-path collision sample grid differs')
            scenes = []
            for key in ('source_yaml', 'predicted_yaml'):
                text = check[key]
                if not isinstance(text, str) or not 1 <= len(text) <= 500000:
                    raise ValueError('native preclose scene YAML missing or oversized')
                scenes.append(yaml.safe_load(text))
            source, predicted = scenes
            errors = phase_errors(source, 'APPROACH_WORLD') + phase_errors(predicted, 'READY_WORLD')
            expected_scene = deepcopy(source)
            expected_scene['allowed_collision_matrix'] = phase_acm(source['allowed_collision_matrix'], 'READY_WORLD')
            errors += snapshot_errors(expected_scene, predicted)
            if errors:
                raise ValueError('native preclose owner/private collision policy differs: '+ '; '.join(errors))
            wall = check['source_acquisition_wall_s']
            if check['checkpoint'] == 'before_command':
                if (check['source_acquisition'] != 'full_rpc_snapshot_v1' or check['source_components'] != 1023
                        or type(wall) not in (int, float) or not isfinite(wall) or not 0. <= wall <= 2.05):
                    raise ValueError('native preclose fresh full source RPC evidence differs')
            elif (check['source_acquisition'] != 'mtc_interface' or check['source_components'] != 0 or wall != -1.):
                raise ValueError('native planning source was mislabeled as fresh RPC')
            passed.append(check)
        if result['final_state'] == 'SUCCESS':
            if type(result['execute_task_requested']) is not bool:
                raise ValueError('native execution request is not explicit')
            planned = [c for c in passed if c['checkpoint'] == 'planned_audit']
            filtered = [c for c in passed if c['checkpoint'] == 'planning_filter']
            if len(planned) != 1 or not any(c['path'] == planned[0]['path']
                                          and c['sequence'] < planned[0]['sequence'] for c in filtered):
                raise ValueError('selected native path lacks its successful planning filter')
            executed = [c for c in passed if c['checkpoint'] == 'before_command']
            if result['execute_task_requested'] is True:
                commands = [e for e in result['execution_events'] if e.get('event') == 'controller_command'
                            and e.get('stage') == 'approach object']
                if (len(executed) != 1 or executed[0]['sequence'] <= planned[0]['sequence']
                        or len(commands) != 1 or commands[0]['joint_names'] != NAMES[:7]
                        or [p['positions'] for p in commands[0]['points']] != [row[:7] for row in executed[0]['path']]
                        or 'approach object' not in result['executed_stage_names']):
                    raise ValueError('native executed command differs from its checked retimed path')
                if snapshot_errors(yaml.safe_load(planned[0]['source_yaml']),
                                   yaml.safe_load(executed[0]['source_yaml'])):
                    raise ValueError('native fresh source differs from the selected path owner/ACM')
            elif executed:
                raise ValueError('plan-only source claims an executed preclose check')
        return []
    except (KeyError, TypeError, AttributeError, ValueError, IndexError, yaml.YAMLError, OverflowError) as error:
        return ['native planned-open evidence: '+str(error)]
