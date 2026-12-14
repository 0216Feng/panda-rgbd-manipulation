"""Cross-bind actual recovery to one cumulative task-budget timeline."""
from .computation_budget import result_readback_errors


def continuity_errors(result,native=False):
    errors=result_readback_errors(result,native)
    try:
        if result.get('final_state')!='SUCCESS':raise ValueError('recovery continuation did not finish as an accepted task')
        budget=result['computation_budget'];events=budget['events']
        if len([e for e in events if e['kind']=='start'])!=1:raise ValueError('recovery granted a new budget start')
        if native:
            if result['native_recovery_attempt']!=1 or result['native_runtime_recovery_completed'] is not True:
                raise ValueError('actual native recovery did not complete')
            for key in ('native_recovery_original','native_recovery_retreat'):
                previous=result[key]['computation_budget']
                if (previous['terminal'] or previous['limit_s']!=budget['limit_s'] or not previous['events']
                        or previous['events']!=events[:len(previous['events'])]):
                    raise ValueError('original/retreat budget is not the same preserved prefix')
            labels=[e['label'] for e in events if e['kind']=='admission']
            for label in ('initial_task_search','recovery_retreat_search','recovery_retry_search','calibrated_suffix_search'):
                if labels.count(label)!=1:raise ValueError('actual native search/recovery admission coverage missing')
            suffix=next(e for e in events if e['kind']=='admission' and e['label']=='calibrated_suffix_search')
            if abs(result['native_suffix_planning_budget_s']-(40.-suffix['consumed_s']))>1e-8:
                raise ValueError('reported suffix allowance does not exactly match its recorded remaining grant')
        else:
            attempts=result['payload_recovery_attempts']
            if not attempts or attempts[-1]['state']!='RECOVERED':raise ValueError('actual Python recovery did not complete')
            evaluated=attempts[0]['failed_probe']['evaluated_monotonic_s']
            admissions=[e for e in events if e['kind']=='admission' and e['monotonic_s']>evaluated]
            if not admissions or admissions[0]['consumed_s']<=0:raise ValueError('post-failure work lacks original budget balance')
            if not any(e['kind']=='controller_wait_begin' and e['monotonic_s']>evaluated for e in events):
                raise ValueError('recovery has no actual budgeted controller call')
        return errors
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,StopIteration) as error:
        return errors+['measured recovery budget continuity: '+str(error)]
