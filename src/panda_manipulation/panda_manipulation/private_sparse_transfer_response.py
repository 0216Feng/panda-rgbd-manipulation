"""Read-only evidence for the private sparse transfer diagnostic."""

import json
import re
from math import isfinite

from .loaded_transfer_orientation import POLICY
from .shared_arm_timing import OMPL_EDGE_FRACTION


MARKER = 'PANDA_PRIVATE_SPARSE_TRANSFER '
BASE = 'RRTConnectkConfigDefault'
SPARSE = 'RRTConnectPrivateSparseResponse'
SPARSE_CONTEXT = f"Planner configuration 'panda_arm[{SPARSE}]' will use planner 'geometric::RRTConnect'"
ACTOR = re.compile(r'^\[(payload_prediction_server-\d+)\]')
CORRIDOR_MARKER = 'PANDA_PRIVATE_CORRIDOR '
BOUNDED_JOINT_MARKER = 'PANDA_PRIVATE_BOUNDED_JOINT '
TIMING_RETRY_MARKER='PANDA_NOMINAL_TIMING_RETRY '
TIMING_RETRY_ENABLED='PANDA_NOMINAL_TIMING_RETRY_ENABLED stock_totg_delegate=true original_budget_retained=true'
TYPED_TIMING_CALL="Calling PlanningResponseAdapter 'TypedAddTimeOptimalParameterization'"
TYPED_TIMING_REFUSAL="PlanningResponseAdapter 'TypedAddTimeOptimalParameterization' failed with error code FAILURE"


def _uses_sparse_route(event):
    request = event.get('request', {})
    if (event.get('mode') != 2 or request.get('mode') != 2 or event.get('phase') != 'ATTACHED_TRANSFER'
            or request.get('phase') != 'ATTACHED_TRANSFER'):
        return False
    plan = request['motion_plan_request']
    path = plan['path_constraints']
    goals = plan['goal_constraints']
    orientation = path['orientation_constraints']
    if (plan['group_name'] != 'panda_arm' or plan['planner_id'] != BASE or len(goals) != 1
            or path['name'] != POLICY or len(orientation) != 1 or any(path[key] for key in (
                'position_constraints', 'joint_constraints', 'visibility_constraints'))):
        return False
    goal = goals[0]
    attitude = orientation[0]
    return ([j['joint_name'] for j in goal['joint_constraints']] == [f'panda_joint{i}' for i in range(1, 8)]
            and not any(goal[key] for key in ('position_constraints', 'orientation_constraints', 'visibility_constraints'))
            and attitude['header']['frame_id'] == 'panda_link0' and attitude['link_name'] == 'panda_hand'
            and attitude['parameterization'] == 1)


def readback(text, task, *, requested, timing_retry_requested=False):
    """Match the aggregate route evidence to one owned prediction process.

    The service does not echo a request identifier in these log messages.
    Counts and actor ownership are checked, not per-RPC correlation.
    """
    errors = []
    expected = []
    records = []
    contexts = 0
    owners = set()
    attempts=[]
    retries=[]
    enabled_owners=[]
    delegate_observed=False
    try:
        if type(requested) is not bool or type(timing_retry_requested) is not bool:
            raise ValueError('sparse opt-in flag must be boolean')
        if timing_retry_requested and not requested:raise ValueError('timing retry requires sparse response')
        if requested:
            expected = [e['sequence'] for e in task.get('private_prediction_events', []) if _uses_sparse_route(e)]
            if not expected or any(type(n) is not int or n <= 0 for n in expected) or expected != sorted(set(expected)):
                raise ValueError('no unique ordered constrained transfer requests reached the sparse diagnostic')
        for line in text.splitlines():
            timing_line=any(marker in line for marker in (TIMING_RETRY_ENABLED,TIMING_RETRY_MARKER,
                                                          TYPED_TIMING_CALL,TYPED_TIMING_REFUSAL))
            if MARKER not in line and SPARSE_CONTEXT not in line and BOUNDED_JOINT_MARKER not in line and not timing_line:
                continue
            owner = ACTOR.match(line)
            if owner is None:
                raise ValueError('sparse response evidence is not from the private prediction process')
            owners.add(owner.group(1))
            if timing_line:
                if not timing_retry_requested:raise ValueError('unrequested nominal timing retry evidence')
                if TIMING_RETRY_ENABLED in line:
                    enabled_owners.append(owner.group(1));continue
                if TYPED_TIMING_CALL in line:
                    delegate_observed=True;continue
                if TYPED_TIMING_REFUSAL in line:
                    if attempts and attempts[-1]['contexts']==1:attempts[-1]['typed_refusal']=True
                    continue
                record=json.loads(line.split(TIMING_RETRY_MARKER,1)[1])
                if (not attempts or attempts[-1]['contexts']!=2 or not attempts[-1]['typed_refusal']
                        or attempts[-1]['retry'] is not None
                        or set(record)!={'first_timing_refused','same_scene','attempts','retry_budget_s','retry_planned'}
                        or record['first_timing_refused'] is not True or record['same_scene'] is not True
                        or type(record['attempts']) is not int or record['attempts']!=2
                        or type(record['retry_budget_s']) not in (int,float) or not isfinite(record['retry_budget_s'])
                        or not .15<record['retry_budget_s']<=5. or type(record['retry_planned']) is not bool):
                    raise ValueError('bounded timing retry telemetry differs')
                attempts[-1]['retry']=record
                continue
            if SPARSE_CONTEXT in line or BOUNDED_JOINT_MARKER in line:
                contexts += 1
                if timing_retry_requested:
                    if not attempts or BOUNDED_JOINT_MARKER not in line:
                        raise ValueError('timing retry context must belong to a bounded sparse request')
                    attempts[-1]['contexts']+=1
                continue
            record = json.loads(line.split(MARKER, 1)[1])
            if (set(record) != {'requested_planner', 'effective_planner', 'interpolate', 'edge_fraction',
                                'strict_response_timing_retained'} or record['requested_planner'] != BASE
                    or record['effective_planner'] != SPARSE or record['interpolate'] is not False
                    or record['strict_response_timing_retained'] is not True
                    or type(record['edge_fraction']) not in (int, float) or not isfinite(record['edge_fraction'])
                    or not 0 < record['edge_fraction'] <= OMPL_EDGE_FRACTION):
                raise ValueError('sparse planner configuration evidence differs')
            records.append(record)
            if timing_retry_requested:attempts.append(dict(contexts=0,typed_refusal=False,retry=None))
        if timing_retry_requested:
            if len(enabled_owners)!=1 or set(enabled_owners)!=owners or len(attempts)!=len(expected):
                raise ValueError('timing retry startup or ordered sparse request coverage differs')
            indexed={event['sequence']:event for event in task['private_prediction_events']}
            for sequence,attempt in zip(expected,attempts):
                retry=attempt['retry']
                if attempt['contexts']!=(2 if retry else 1):
                    raise ValueError('extra bounded context lacks an owned timing retry receipt')
                if retry:
                    event=indexed[sequence]
                    budget=event['source_acquisition_report']['planning_budget_s']
                    if (event['source_phase']!='APPROACH_WORLD' or type(budget) not in (int,float) or not isfinite(budget)
                            or retry['retry_budget_s']>budget+1e-9):
                        raise ValueError('nominal timing retry exceeded request scope or original budget')
                    retries.append(dict(sequence=sequence,**retry))
        if len(owners) > 1 or len(records) != len(expected) or contexts != len(expected)+len(retries):
            raise ValueError('sparse configuration and effective planner counts differ from the requested scope')
    except (ValueError, TypeError, KeyError, AttributeError, IndexError) as error:
        errors.append(str(error))
    result=dict(requested=requested, verified=not errors, expected_sequences=expected, configuration_records=records,
                active_contexts=contexts, actors=sorted(owners), per_request_correlation=False,
                physical_success_awarded=False, errors=errors)
    if timing_retry_requested:
        result['nominal_timing_retry']=dict(startup_observed=len(enabled_owners)==1,
            typed_delegate_observed=delegate_observed,ordered_retry_receipts=retries)
    return result


def _private_search_readback(text, sparse_route, *, requested, marker, valid_record):
    errors = []
    records = []
    expected_count = 0
    try:
        if type(requested) is not bool:
            raise ValueError('private search opt-in flag must be boolean')
        if requested:
            if not sparse_route['requested'] or not sparse_route['verified']:
                raise ValueError('private search evidence requires the verified sparse route')
            expected_count = sparse_route['active_contexts']
        for line in text.splitlines():
            if marker not in line:
                continue
            owner = ACTOR.match(line)
            if owner is None or [owner.group(1)] != sparse_route['actors']:
                raise ValueError('private search evidence is not from the owned sparse planner')
            record = json.loads(line.split(marker, 1)[1])
            if not valid_record(record):
                raise ValueError('private search telemetry differs')
            records.append(record)
        if len(records) != expected_count or requested and not records:
            raise ValueError('private search evidence count differs from the requested scope')
    except (ValueError, TypeError, KeyError, AttributeError, IndexError) as error:
        errors.append(str(error))
    return dict(requested=requested, verified=not errors, expected_count=expected_count, records=records,
                per_request_correlation=False, physical_success_awarded=False, errors=errors)


def corridor_readback(text, sparse_route, *, requested):
    def valid(record):
        return (set(record) == {'policy', 'effective_planner', 'attempts', 'accepted', 'stock_fallback',
                                'original_validity_retained'} and record['policy'] == 'private_loaded_corridor_sampling_v1'
                and record['effective_planner'] == SPARSE and record['original_validity_retained'] is True
                and all(type(record[key]) is int and record[key] >= 0 for key in ('attempts', 'accepted', 'stock_fallback'))
                and 0 < record['attempts'] and record['accepted'] <= record['attempts'])

    return _private_search_readback(text,sparse_route,requested=requested,marker=CORRIDOR_MARKER,valid_record=valid)


def bounded_joint_readback(text, sparse_route, *, requested, clearance_screen=False):
    def valid(record):
        return (set(record) == {'policy', 'goal_samples', 'edge_fraction', 'original_validity_retained'}
                and record['policy'] == 'private_bounded_joint_transfer_v1' and record['original_validity_retained'] is True
                and type(record['goal_samples']) is int and (0 if clearance_screen else 1) <= record['goal_samples'] <= 5
                and type(record['edge_fraction']) in (int,float) and isfinite(record['edge_fraction'])
                and 0 < record['edge_fraction'] <= OMPL_EDGE_FRACTION)

    return _private_search_readback(text,sparse_route,requested=requested,marker=BOUNDED_JOINT_MARKER,valid_record=valid)


def bounded_clearance_readback(text,sparse_route,*,requested):
    from .loaded_transfer_duration import MINIMUM_CLEARANCE_M

    def valid(record):
        return (set(record)=={'policy','minimum_m','queries','rejected','cache_hits','query_limit','original_validity_retained'}
                and record['policy']=='private_bounded_world_clearance_v1' and record['original_validity_retained'] is True
                and type(record['minimum_m']) is float and record['minimum_m']==MINIMUM_CLEARANCE_M
                and record['query_limit']==16384
                and all(type(record[key]) is int and record[key]>=0 for key in ('queries','rejected','cache_hits','query_limit'))
                and record['rejected']<=record['queries']<=record['query_limit']
                and (record['queries']>0 or record['cache_hits']==0))

    return _private_search_readback(text,sparse_route,requested=requested,
                                    marker='PANDA_PRIVATE_BOUNDED_CLEARANCE ',valid_record=valid)


def bounded_portfolio_readback(text,sparse_route,*,requested):
    def valid(record):
        return (set(record)=={'policy','attempts','valid_routes','first_proxy_s','returned_proxy_s','maximum_attempts',
                              'original_budget_retained'} and record['policy']=='private_bounded_time_proxy_v1'
                and record['original_budget_retained'] is True and record['maximum_attempts']==3
                and all(type(record[key]) is int for key in ('attempts','valid_routes','maximum_attempts'))
                and 0<=record['valid_routes']<=record['attempts']<=record['maximum_attempts']
                and all(type(record[key]) in (int,float) and isfinite(record[key]) for key in ('first_proxy_s','returned_proxy_s'))
                and 0<=record['returned_proxy_s']<=record['first_proxy_s']
                and bool(record['valid_routes'])==(record['first_proxy_s']>0.))

    return _private_search_readback(text,sparse_route,requested=requested,
                                    marker='PANDA_PRIVATE_BOUNDED_PORTFOLIO ',valid_record=valid)
