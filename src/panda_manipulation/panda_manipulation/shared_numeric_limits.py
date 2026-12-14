"""Opt-in common numeric allowances, not identical framework search policies."""
from math import isfinite
POLICY='shared_planning_numeric_limits_v1'
SPEC=dict(policy=POLICY,planning_attempts=1,planner_call_limit_s=5.,planning_velocity_scaling=.15,
    planning_acceleration_scaling=.15,maximum_recovery_retries=1,outer_trial_timeout_s=240.,computation_limit_s=40.)
PREGRASP_PROBE_POLICY='shared_palm_pregrasp_1s_v1'
PREGRASP_PROBE_LIMIT_S=1.


def pregrasp_readback_errors(result, expected):
    """Match capped requests to the unchanged shared candidate inventory."""
    try:
        if result.get('pregrasp_probe_policy', 'none') != expected:
            raise ValueError('effective probe policy differs')
        probes=[call for call in result.get('numeric_planning_calls', []) if 'pregrasp_probe' in call]
        if expected == 'none':
            if probes:raise ValueError('unexpected capped pre-grasp requests')
            return []
        if expected != PREGRASP_PROBE_POLICY:
            raise ValueError('unknown probe policy')
        from .ordered_lazy_pregrasp import probe_inventory
        inventory=probe_inventory(result)
        if not inventory and probes:
            raise ValueError('pre-grasp probes lack an admitted candidate inventory')
        for index,call in enumerate(probes):
            round_index,slot=divmod(index,len(inventory))
            if (call['context']!='arm_move_group'
                    or call['pregrasp_probe']!=dict(round=round_index+1,candidate_id=inventory[slot])
                    or not 0<call['effective_timeout_s']<=PREGRASP_PROBE_LIMIT_S):
                raise ValueError('capped request order, identity or timeout differs')
        if result.get('enable_lazy_pregrasp') is True:
            from .ordered_lazy_pregrasp import readback_errors
            errors=readback_errors(result,True)
            if errors:
                raise ValueError('; '.join(errors))
        elif result.get('final_state')=='SUCCESS' and (not probes or len(probes)%len(inventory)):
            raise ValueError('successful task lacks complete capped candidate rounds')
        return []
    except (ValueError,KeyError,TypeError,AttributeError) as error:
        return ['pre-grasp probe: '+str(error)]


def validate_policy(policy):
    if policy not in ('none',POLICY):raise ValueError('unknown shared numeric limits policy')
    return policy


def recovery_limit(policy,legacy):return SPEC['maximum_recovery_retries'] if validate_policy(policy)!= 'none' else legacy


def balance_at(budget, stamp):
    """Replay the original wall ledger, including controller-excluded spans."""
    from .computation_budget import readback_errors as budget_errors
    if budget_errors(budget,success=False):raise ValueError('original computation ledger is invalid')
    events=budget['events']
    if not events[0]['monotonic_s']<=stamp<events[-1]['monotonic_s']:
        raise ValueError('planning call outside active budget lifetime')
    paused=False;previous=None
    for event in events:
        if event['monotonic_s']>stamp:break
        previous=event
        if event['kind']=='controller_wait_begin':paused=True
        elif event['kind']=='controller_wait_end':paused=False
        elif event['kind'] in ('exhausted','finish_success','finish_failed'):
            raise ValueError('planning call after terminal/refusal')
    if paused:raise ValueError('planning call during excluded controller wait')
    return 40.-previous['consumed_s']-(stamp-previous['monotonic_s'])


def record_python_call(node,request,budget,context='arm_move_group',source_sequence=0):
    if getattr(node,'numeric_limits_policy','none')=='none':return
    if (request.group_name!='panda_arm' or request.num_planning_attempts!=1
            or not 0<request.allowed_planning_time<=5. or request.max_velocity_scaling_factor!=.15
            or request.max_acceleration_scaling_factor!=.15):
        raise ValueError('actual arm planning request differs from shared numeric limits: '
            f'group={request.group_name!r}, attempts={request.num_planning_attempts!r}, '
            f'timeout={request.allowed_planning_time!r}, velocity={request.max_velocity_scaling_factor!r}, '
            f'acceleration={request.max_acceleration_scaling_factor!r}')
    if len(node.numeric_planning_calls)>=1024:raise ValueError('numeric planning evidence capacity exceeded')
    node.numeric_planning_calls.append(dict(sequence=len(node.numeric_planning_calls)+1,context=context,source_sequence=source_sequence,
        group=request.group_name,planner_id=request.planner_id,planning_attempts=request.num_planning_attempts,
        effective_timeout_s=request.allowed_planning_time,remaining_before_s=40.-budget.consumed,
        monotonic_s=budget.last,velocity_scaling=request.max_velocity_scaling_factor,
        acceleration_scaling=request.max_acceleration_scaling_factor))


def readback_errors(result,config,native=False):
    try:
        if (result['numeric_limits_policy']!=POLICY or result['numeric_limits_contract']!=SPEC
                or config['numeric_limits_policy']!=POLICY or config['timeout_s']!=240.
                or any(type(result['numeric_limits_contract'][k]) is not type(v) for k,v in SPEC.items())):
            raise ValueError('effective numeric contract/coordinator deadline differs')
        limit=result['native_recovery_maximum_attempts'] if native else result['grasp_probe_max_retries']
        count=result['native_recovery_attempt'] if native else len(result['payload_recovery_attempts'])
        if type(limit) is not int or limit!=1 or type(count) is not int or not 0<=count<=1:
            raise ValueError('effective recovery cap is not one retry')
        if result['computation_budget']['limit_s']!=40.:raise ValueError('shared cumulative allowance differs')
        calls=result['numeric_planning_calls']
        if not 1<=len(calls)<=1024:raise ValueError('actual planning invocation coverage missing')
        previous=-1.
        for i,call in enumerate(calls):
            if (call['sequence']!=i+1 or type(call['planning_attempts']) is not int or call['planning_attempts']!=1
                    or call['group']!='panda_arm' or call['velocity_scaling']!=.15 or call['acceleration_scaling']!=.15
                    or any(type(call[k]) not in (int,float) or not isfinite(call[k]) for k in
                        ('effective_timeout_s','remaining_before_s','monotonic_s'))
                    or not 0<call['effective_timeout_s']<=min(5.,call['remaining_before_s'])
                    or call['monotonic_s']<previous):raise ValueError('actual planner call numeric bounds/order differ')
            previous=call['monotonic_s']
            if abs(call['remaining_before_s']-balance_at(result['computation_budget'],call['monotonic_s']))>1e-8:
                raise ValueError('planner allowance does not bind original computation ledger')
            if call['planner_id']!=result['planner_id']:raise ValueError('planner identity differs')
            if native and call['context'] not in ('nominal','recovery_retry','calibrated_suffix'):
                raise ValueError('native planner invocation context differs')
        if not native:
            if result['planning_attempts']!=1 or result['allowed_planning_time']!=5.:
                raise ValueError('Python effective planner configuration differs')
            actual=sum(e['kind']=='admission' and e['label']==result['move_action_name'] for e in result['computation_budget']['events'])
            public=[call for call in calls if call['context']=='arm_move_group']
            private=[call for call in calls if call['context']=='private_prediction']
            if len(public)!=actual:raise ValueError('Python planning records do not bind budgeted MoveGroup sends')
            predictions=[e for e in result['private_prediction_events'] if e['mode']==2]
            if len(private)!=len(predictions) or len(public)+len(private)!=len(calls):
                raise ValueError('private arm planning invocation coverage differs')
            for call,event in zip(private,predictions):
                request=event['request']['motion_plan_request']
                if (call['source_sequence']!=event['sequence'] or request['num_planning_attempts']!=1
                        or request['allowed_planning_time']!=call['effective_timeout_s']):
                    raise ValueError('private numeric record differs from actual saved request')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['shared numeric limits: '+str(error)]
