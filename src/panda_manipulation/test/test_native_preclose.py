"""Tamper tests for native path bindings; synthetic replay is not physics evidence."""
from copy import deepcopy

import pytest
import yaml

from panda_manipulation.native_preclose import NAMES, POLICY, SPEC, readback_errors, sample_grid
from test_shared_payload_contact import scene


def record(execute=True):
    path = [[0.1]*7 + [.035, .035], [.125]*7 + [.035, .035]]
    checks = []
    checkpoints = ['planning_filter', 'planned_audit'] + (['before_command'] if execute else [])
    for sequence, checkpoint in enumerate(checkpoints, 1):
        fresh = checkpoint == 'before_command'
        samples = sample_grid(path)
        checks.append(dict(SPEC, sequence=sequence, checkpoint=checkpoint, valid=True,
            source_unchanged=True, reason='complete unmasked planned-open path', joint_names=NAMES[:],
            path=deepcopy(path), samples=samples, expected_samples=len(samples), collision_pairs=[],
            source_yaml=yaml.safe_dump(scene('APPROACH_WORLD')), predicted_yaml=yaml.safe_dump(scene()),
            source_acquisition='full_rpc_snapshot_v1' if fresh else 'mtc_interface',
            source_components=1023 if fresh else 0, source_acquisition_wall_s=.01 if fresh else -1.))
    return dict(final_state='SUCCESS', native_preclose_approach_policy=POLICY,
        native_preclose_approach_checks=checks, execute_task_requested=execute,
        executed_stage_names=['approach object'] if execute else [],
        execution_events=[dict(event='controller_command', stage='approach object', joint_names=NAMES[:7],
            points=[dict(positions=row[:7]) for row in path])] if execute else [])


@pytest.mark.parametrize('execute', [False, True])
def test_complete_native_path_binds_planning_and_actual_command(execute):
    assert readback_errors(record(execute)) == []


@pytest.mark.parametrize('damage', ['policy', 'sequence', 'stage', 'fingers', 'fraction', 'global', 'step',
    'budget', 'names', 'source_changed', 'source_phase', 'private_phase', 'collision', 'partial_samples',
    'expected_samples', 'sample_value', 'nan_sample', 'yaml', 'acm', 'shape', 'source_label',
    'source_components', 'wall', 'nan_wall', 'missing_filter', 'missing_audit', 'missing_fresh',
    'command_names', 'command_path', 'not_executed', 'audit_order', 'command_order'])
def test_damaged_evidence_cannot_promote_native_success(damage):
    data = record()
    check = data['native_preclose_approach_checks'][-1]
    fields = dict(sequence=1, stage='other', finger_position_m=.04, required_fraction=.99,
        global_scene_modified=True, sample_step_rad=.02, max_samples=8192,
        source_unchanged=False, source_phase='READY_WORLD', private_phase='APPROACH_WORLD',
        source_acquisition='mtc_interface', source_components=7, source_acquisition_wall_s=2.051)
    rename = dict(fingers='finger_position_m', fraction='required_fraction', global_='global_scene_modified',
                  step='sample_step_rad', budget='max_samples', source_changed='source_unchanged',
                  source_label='source_acquisition', wall='source_acquisition_wall_s')
    key = rename.get('global_' if damage == 'global' else damage, damage)
    if key in fields:
        check[key] = fields[key]
    elif damage == 'policy': data['native_preclose_approach_policy'] = 'none'
    elif damage == 'names': check['joint_names'].reverse()
    elif damage == 'collision': check['collision_pairs'] = ['target_cube - panda_leftfinger']
    elif damage == 'partial_samples': check['samples'].pop()
    elif damage == 'expected_samples': check['expected_samples'] += 1
    elif damage == 'sample_value': check['samples'][1][0] += .001
    elif damage == 'nan_sample': check['samples'][1][0] = float('nan')
    elif damage == 'yaml': check['predicted_yaml'] = '{}'
    elif damage in ('acm', 'shape'):
        private = scene('APPROACH_WORLD') if damage == 'acm' else scene()
        if damage == 'shape': private['world']['collision_objects'][0]['pose']['position']['x'] += .01
        check['predicted_yaml'] = yaml.safe_dump(private)
    elif damage == 'nan_wall': check['source_acquisition_wall_s'] = float('nan')
    elif damage.startswith('missing_'):
        checkpoint = dict(missing_filter='planning_filter', missing_audit='planned_audit', missing_fresh='before_command')[damage]
        data['native_preclose_approach_checks'] = [c for c in data['native_preclose_approach_checks'] if c['checkpoint'] != checkpoint]
        for index, c in enumerate(data['native_preclose_approach_checks'], 1): c['sequence'] = index
    elif damage == 'command_names': data['execution_events'][0]['joint_names'].reverse()
    elif damage == 'command_path': data['execution_events'][0]['points'][1]['positions'][0] += 1e-8
    elif damage == 'not_executed': data['executed_stage_names'] = []
    elif damage in ('audit_order', 'command_order'):
        checks = data['native_preclose_approach_checks']
        i, j = (0, 1) if damage == 'audit_order' else (1, 2)
        checks[i], checks[j] = checks[j], checks[i]
        for index, c in enumerate(checks, 1): c['sequence'] = index
    else: pytest.fail('unhandled damage')
    assert readback_errors(data)


def test_rejected_path_is_retained_without_admitting_command():
    data = record()
    rejected = deepcopy(data['native_preclose_approach_checks'][0])
    rejected.update(valid=False, reason='unmasked planned-open approach collision', samples=[], collision_pairs=['target_cube - panda_leftfinger'])
    data['native_preclose_approach_checks'].insert(0, rejected)
    for index, check in enumerate(data['native_preclose_approach_checks'], 1): check['sequence'] = index
    assert readback_errors(data) == []
    rejected['reason'] = ''
    assert readback_errors(data)


@pytest.mark.parametrize('damage', ['empty', 'one', 'short', 'finger', 'nan', 'bool', 'budget'])
def test_sample_grid_rejects_incomplete_or_unbounded_paths(damage):
    path = record()['native_preclose_approach_checks'][0]['path']
    if damage == 'empty': path = []
    if damage == 'one': path.pop()
    if damage == 'short': path[0].pop()
    if damage == 'finger': path[0][-1] = .04
    if damage == 'nan': path[0][0] = float('nan')
    if damage == 'bool': path[0][0] = True
    if damage == 'budget': path[1][0] = 100.
    with pytest.raises(ValueError): sample_grid(path)


def test_plan_only_cannot_claim_before_command_admission():
    data = record()
    data['execute_task_requested'] = False
    assert readback_errors(data)


def test_another_valid_target_cannot_reuse_selected_approach_evidence():
    data = record()
    check = data['native_preclose_approach_checks'][-1]
    for key in ('source_yaml', 'predicted_yaml'):
        value = yaml.safe_load(check[key])
        value['world']['collision_objects'][0]['pose']['position']['x'] += .01
        check[key] = yaml.safe_dump(value)
    assert readback_errors(data)


@pytest.mark.parametrize('value', [None, 0, 'false'])
def test_success_requires_explicit_execution_request(value):
    data = record(False)
    data['execute_task_requested'] = value
    assert readback_errors(data)
