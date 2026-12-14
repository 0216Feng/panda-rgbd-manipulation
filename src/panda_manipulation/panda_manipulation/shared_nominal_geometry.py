"""Opt-in nominal waypoint geometry, not complete framework matching."""
from copy import deepcopy
from math import isfinite

POLICY = 'shared_nominal_geometry_v1'
SPEC = dict(schema_version=1, policy=POLICY, scope='nominal_waypoint_geometry_only',
            palm_offset_m=.115, approach_m=.08, probe_m=.03, lift_total_m=.12,
            lift_after_probe_m=.09, pre_place_height_m=.12, retreat_m=.12,
            approach_frame='panda_hand', lift_frame='panda_link0', retreat_frame='panda_link0',
            cartesian_step_m=.005, cartesian_min_fraction=1.)
VALUES = tuple(SPEC[key] for key in ('palm_offset_m', 'approach_m', 'probe_m', 'lift_total_m',
    'lift_after_probe_m', 'pre_place_height_m', 'retreat_m', 'cartesian_step_m', 'cartesian_min_fraction'))


def validate_policy(policy):
    if policy not in ('legacy', POLICY):
        raise ValueError('unknown nominal task geometry policy')


def native_parameters():
    return dict(task_geometry_policy=POLICY, shared_nominal_geometry_values=list(VALUES))


def contract(policy):
    validate_policy(policy)
    return None if policy == 'legacy' else deepcopy(SPEC)


def native_readback_errors(result,scope='full_task'):
    try:
        if scope not in ('full_task','first_arm_prefix'):raise ValueError('unknown native geometry scope')
        if scope=='first_arm_prefix' and (result.get('native_arm_cancel_probe') is not True
                or result.get('final_state')!='FAILED' or result.get('execution_stage')!='move to pick'
                or result.get('executed_stage_names')!=['open gripper'] or result.get('execution_validated_arm_stages')!=1):
            raise ValueError('planned-only geometry scope is restricted to failed first-arm cancellation')
        if result['task_geometry_policy'] != POLICY or result['shared_nominal_geometry_contract'] != SPEC:
            raise ValueError('native geometry policy/contract differs')
        expected = {'approach object': .08, 'cartesian_grasp_probe': .03, 'lift object': .09,
                    'lower object': .12, 'retreat': .12}
        records = result['nominal_geometry_audits']
        if not isinstance(records, list) or len(records) != (5 if scope=='first_arm_prefix' else 10):
            raise ValueError('complete planned and retimed geometric audit missing')
        for checkpoint in (('planned',) if scope=='first_arm_prefix' else ('planned','execution_retimed')):
            selected = [entry for entry in records if entry['checkpoint'] == checkpoint]
            if [entry['stage'] for entry in selected] != list(expected):
                raise ValueError('geometry audit stage order differs')
            for entry in selected:
                if (entry['requested_m'] != expected[entry['stage']] or type(entry['travel_m']) not in (float, int)
                        or not isfinite(entry['travel_m']) or abs(entry['travel_m']-entry['requested_m']) > .001):
                    raise ValueError('geometry audit travel differs from unchanged Cartesian tolerance')
                axis = entry['axis_world']
                if len(axis) != 3 or any(type(v) not in (float, int) or not isfinite(v) for v in axis):
                    raise ValueError('geometry audit axis malformed')
                if entry['stage'] not in ('approach object', 'lower object') and axis != [0., 0., 1.]:
                    raise ValueError('probe/lift/retreat does not use base vertical axis')
                if entry['stage'] == 'lower object' and axis != [0., 0., -1.]:
                    raise ValueError('descent axis differs')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['native nominal geometry: '+str(error)]


def python_readback_errors(result):
    try:
        if result['task_geometry_policy'] != POLICY or result['shared_nominal_geometry_contract'] != SPEC:
            raise ValueError('Python geometry policy/contract differs')
        shared = result['shared_grasp_contract']
        if shared['task_geometry_policy'] != POLICY or shared['shared_geometry_contract'] != SPEC:
            raise ValueError('Python candidate geometry input differs')
        expected = dict(grasp_probe_lift_m=.03, pre_place_height_offset=.12, release_clearance_height=.12,
                        cartesian_max_step=.005, cartesian_min_fraction=1.)
        if any(type(result[k]) not in (float, int) or result[k] != value for k, value in expected.items()):
            raise ValueError('Python active geometry limits differ')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['Python nominal geometry: '+str(error)]
