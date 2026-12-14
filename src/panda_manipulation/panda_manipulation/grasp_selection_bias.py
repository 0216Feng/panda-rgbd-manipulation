"""Finite candidate-cost preference, separate from feasibility and physical success."""
from math import acos,degrees,isfinite,sqrt

POLICY='upright_cost_bias_v1'
FIRST_COMPLETE='first_complete_suffix_v1'
OUTSIDE_SCORE='outside_complete_geometry_score_v1'
NOT_EVALUATED='not_evaluated_after_complete_suffix'
TILTED_COST=1000.0
FIXED_YAWS={'diagnostic_fixed_upright_yaw0_v1':0.,'diagnostic_fixed_upright_yaw270_v1':270.}
PYTHON_POLICIES=('none',POLICY,FIRST_COMPLETE,OUTSIDE_SCORE,*FIXED_YAWS)


def complete_suffix(result, events):
    """Require successful, ordered private replies through planned home."""
    phases=[('lift','ATTACHED_LIFT',(1,)),('transfer','ATTACHED_TRANSFER',(1,2)),
            *((f'descent_{i}','ATTACHED_DESCENT',(1,)) for i in range(1,7)),
            ('release_state',None,()),('retreat','RELEASED_CLEARANCE',(2,)),('home','FINISHED_WORLD',(2,))]
    try:
        if any(result.get(key) is not True for key in (
                'feasible','preclose_approach_valid','place_endpoint_valid','loaded_path_valid')):
            return False
        from .preclose_approach import _record_event
        preclose=result['preclose_approach_check']
        _record_event(preclose,events,2)
        if preclose['success'] is not True:return False
        previous=preclose['private_prediction_sequence']
        checks=result['loaded_path_checks']
        if any('outside_parts' in row for row in checks):
            from .outside_route import verify_nominal
            verify_nominal(checks,events)
        if [row['stage'] for row in checks]!=[stage for stage,_,_ in phases]:return False
        for check,(_,phase,modes) in zip(checks,phases):
            if check['success'] is not True or check['executed'] is not False:return False
            if 'cartesian_transfer_refusal' in check:
                from .loaded_path_precheck import valid_nominal_transfer_fallback
                if not valid_nominal_transfer_fallback(check,events):return False
            from .neutral_pre_place import FIELD, verified
            if FIELD in check and not verified(check,events):return False
            from .low_attitude_transfer import FIELD as ATTITUDE, checked
            if ATTITUDE in check and not checked(check,events):return False
            if phase is None:continue
            seq=check['private_prediction_sequence']
            if type(seq) is not int or not previous<seq<=len(events):return False
            event=events[seq-1]
            if (event['sequence']!=seq or event['executed'] is not False or event['phase']!=phase
                    or event['mode'] not in modes or event['request']['phase']!=phase
                    or event['request']['mode']!=event['mode'] or event['fraction']!=1.
                    or event['source_acquisition_report']['valid'] is not True or event['errors']!=[]
                    or event['source_validation_errors']!=[] or event['diagnostic_validation_errors']!=[]
                    or event['goal_clearance_validation_errors']!=[]):
                return False
            previous=seq
        return True
    except (ValueError,KeyError,TypeError,IndexError,AttributeError):
        return False


def first_complete_audit(result):
    score=float(result['score'])
    if not isfinite(score):raise ValueError('candidate score nonfinite')
    return dict(policy=FIRST_COMPLETE,selected_candidate_id=result['candidate_id'],
                geometric_score=score,global_optimum_verified=False)


def first_complete_readback(result):
    lazy=result.get('enable_lazy_pregrasp',False)
    if lazy:
        from .ordered_lazy_pregrasp import readback_errors
        errors=readback_errors(result,True)
        if errors:
            raise ValueError('; '.join(errors))
    rows=result['grasp_candidate_prevalidation_results']
    audit=result['grasp_selection_audit']
    stop=result.get('first_complete_suffix_stop')
    selected=result.get('selected_grasp_candidate_id') or None
    skipped=[row for row in rows if row.get('evaluation')==NOT_EVALUATED]
    if audit is None and not skipped and stop is None and result['final_state']!='SUCCESS':
        if result.get('arm_action_deadline_events') or result.get('gripper_command_history'):
            raise ValueError('motion without first-complete selection')
        return []
    complete=[row for row in rows if complete_suffix(row,result['private_prediction_events'])]
    if len(complete)!=1 or selected!=complete[0]['candidate_id'] or audit!=first_complete_audit(complete[0]):
        raise ValueError('selected candidate does not own the complete checked suffix')
    if not isinstance(stop,dict) or stop.get('candidate_id')!=selected:
        raise ValueError('candidate stop record missing')
    from .shared_grasp_candidates import object_frame_candidates
    from .shared_numeric_limits import balance_at
    inventory=[row[0] for row in object_frame_candidates()]
    if not lazy:
        queue=stop['cartesian_queue']
        slot=stop['completed_index']
        if (type(slot) is not int or not 0<=slot<len(queue) or queue[slot]!=selected
                or queue!=[identifier for identifier in inventory if identifier in queue]
                or stop['not_evaluated']!=queue[slot+1:]
                or [row['candidate_id'] for row in skipped]!=stop['not_evaluated']
                or (skipped and rows[-len(skipped):]!=skipped)
                or any(row.get('feasible') is not False or 'preclose_approach_check' in row for row in skipped)
                or len(rows)!=len(inventory)):
            raise ValueError('candidate stop inventory or order differs')
    stamp=stop['monotonic_s']
    if abs(balance_at(result['computation_budget'],stamp)-stop['remaining_s'])>1e-8:
        raise ValueError('candidate stop does not bind original computation ledger')
    return []


def validate_policy(policy):
    if policy not in PYTHON_POLICIES:
        raise ValueError('unsupported grasp selection bias policy')
    return policy


def fixed_candidate_id(policy):
    yaw=FIXED_YAWS[policy]
    return f'shared_palm_v1_pitch+0_yaw{int(yaw/45):02d}'


def require_fixed_candidate(candidate,policy):
    from .attachment_calibration import rotation_distance
    from .shared_grasp_candidates import object_frame_candidates
    expected=object_frame_candidates()[int(FIXED_YAWS[policy]/45)][3]
    if (candidate['candidate_id']!=fixed_candidate_id(policy)
            or candidate['orientation_yaw_offset_deg']!=FIXED_YAWS[policy]
            or type(candidate['grasp_pitch_offset_deg']) not in (int,float)
            or candidate['grasp_pitch_offset_deg']!=0.
            or rotation_distance(candidate['grasp_pose'],expected.as_dict())>1e-7):
        raise ValueError('candidate differs from the declared fixed upright grasp')


def _fixed_audit(policy,rows):
    identifier=fixed_candidate_id(policy)
    if len({row['candidate_id'] for row in rows})!=len(rows):
        raise ValueError('duplicate eligible fixed-grasp candidate')
    selected=identifier if any(row['candidate_id']==identifier for row in rows) else None
    return dict(policy=policy,requested_candidate_id=identifier,requested_yaw_deg=FIXED_YAWS[policy],
                eligible_candidates=rows,selected_candidate_id=selected,fallback_allowed=False)


def pose_bias(orientation):
    q=[orientation[key] for key in ('x','y','z','w')]
    if any(type(v) not in (float,int) or not isfinite(v) for v in q):
        raise ValueError('candidate orientation is malformed')
    norm2=sum(v*v for v in q)
    if not isfinite(norm2) or abs(sqrt(norm2)-1.)>1e-4:
        raise ValueError('candidate orientation is not unit length')
    tilt=degrees(acos(max(-1.,min(1.,-(1.-2.*(q[0]*q[0]+q[1]*q[1])/norm2)))))
    if abs(tilt)<=1e-4:
        return dict(tilt_from_down_deg=tilt,cost=0.0,family='upright')
    if abs(tilt-20.)<=1e-4:
        return dict(tilt_from_down_deg=tilt,cost=TILTED_COST,family='tilted')
    raise ValueError('bias requires the frozen 0/20-degree shared candidate families')


def select_eligible_result(results,policy='none'):
    validate_policy(policy)
    if policy in FIXED_YAWS:
        rows=[]
        for result in results:
            candidate=result['candidate'];score=float(result['score'])
            if not isfinite(score):raise ValueError('candidate score nonfinite')
            rows.append(dict(candidate_id=candidate['candidate_id'],geometric_score=score))
        audit=_fixed_audit(policy,rows)
        selected=next((row for row in results if row['candidate']['candidate_id']==audit['selected_candidate_id']),None)
        if selected is not None:require_fixed_candidate(selected['candidate'],policy)
        return selected,audit
    if not results:
        raise ValueError('no already-eligible grasp results')
    if policy==OUTSIDE_SCORE:
        from .outside_grasp import POLICY as OUTSIDE,CENTERED,CLEAR_PALM,PITCHED
        rows=[]
        for result in results:
            candidate=result['candidate'];score=float(result['score'])
            if (candidate['shared_grasp_policy'] not in (OUTSIDE,CENTERED,CLEAR_PALM,PITCHED) or
                    candidate['grasp_pitch_offset_deg']!=(40. if candidate['shared_grasp_policy']==PITCHED else 45.) or
                    not isfinite(score) or not all(result.get(k) is True for k in
                        ('feasible','preclose_approach_valid','place_endpoint_valid','loaded_path_valid'))):
                raise ValueError('outside ranking requires complete eligible outside candidates')
            rows.append(dict(candidate_id=candidate['candidate_id'],geometric_score=score))
        if len({r['candidate_id'] for r in rows})!=len(rows):raise ValueError('duplicate outside branch')
        i=max(range(len(rows)),key=lambda j:rows[j]['geometric_score'])
        return results[i],dict(policy=OUTSIDE_SCORE,eligible_candidates=rows,selected_candidate_id=rows[i]['candidate_id'])
    if policy==FIRST_COMPLETE:
        selected,=results
        return selected,first_complete_audit(selected)
    if policy=='none':
        return max(results,key=lambda result:float(result['score'])),None
    audit=[]
    for result in results:
        candidate=result['candidate']
        score=float(result['score'])
        if not isfinite(score):raise ValueError('candidate score nonfinite')
        bias=pose_bias(candidate['grasp_pose']['orientation'])
        audit.append(dict(candidate_id=candidate['candidate_id'],geometric_score=score,
                          pose_orientation=dict(candidate['grasp_pose']['orientation']),
                          ranking_score=score-bias['cost'],**bias))
    index=max(range(len(results)),key=lambda i:audit[i]['ranking_score'])
    selected=audit[index]
    return results[index],dict(policy=POLICY,tilted_cost=TILTED_COST,eligible_candidates=audit,
        selected_candidate_id=selected['candidate_id'],selected_cost=selected['cost'],
        selected_family=selected['family'],feasibility_checks_modified=False,
        all_input_candidates_retained=True,global_optimum_verified=False,
        tilted_choice_reason='finite_cost_bias_under_fixed_search_budget' if selected['cost'] else None)


def python_readback_errors(result,policy):
    try:
        validate_policy(policy)
        if result['grasp_selection_policy']!=policy:raise ValueError('selection policy differs')
        if policy==OUTSIDE_SCORE:
            if result.get('outside_branch_proposals') is not True:raise ValueError('outside proposal policy not enabled')
            rows=[dict(candidate_id=r['candidate_id'],geometric_score=r['score'])
                  for r in result['grasp_candidate_prevalidation_results']
                  if complete_suffix(r,result['private_prediction_events'])]
            audit=result['grasp_selection_audit']
            if audit is None and not result.get('gripper_command_history') and result['final_state']!='SUCCESS':
                return []
            if not rows or len({r['candidate_id'] for r in rows})!=len(rows):raise ValueError('outside branch set differs')
            if any(r['candidate_id'] not in result['outside_branch_receipt']['candidate_ids'] or
                   not isfinite(r['geometric_score']) for r in rows):raise ValueError('unbound outside branch score')
            chosen=max(rows,key=lambda r:r['geometric_score'])['candidate_id']
            if (audit!=dict(policy=policy,eligible_candidates=rows,selected_candidate_id=chosen) or
                    result['selected_grasp_candidate_id']!=chosen):raise ValueError('outside selection readback differs')
            return []
        if policy==FIRST_COMPLETE:return first_complete_readback(result)
        if policy in FIXED_YAWS:
            audit=result['grasp_selection_audit']
            selected=result.get('selected_grasp_candidate_id') or None
            commands=result.get('gripper_command_history',[])
            if audit is None and not selected and not commands and result['final_state']!='SUCCESS':
                return []
            rows=audit['eligible_candidates']
            if audit!=_fixed_audit(policy,rows) or selected!=audit['selected_candidate_id']:
                raise ValueError('fixed grasp selection readback differs')
            observed={row['candidate_id']:row for row in result['grasp_candidate_prevalidation_results']
                      if 'candidate_id' in row}
            if any(observed[row['candidate_id']].get('feasible') is not True
                    or observed[row['candidate_id']]['score']!=row['geometric_score'] for row in rows):
                raise ValueError('fixed grasp selection lacks original feasibility evidence')
            if selected is None and (commands or result['final_state']=='SUCCESS'):
                raise ValueError('unavailable fixed grasp reached execution')
            closes={i for i,command in enumerate(commands) if command['stage'].startswith('gripper_closed')}
            checks=[check for check in result.get('upright_grasp_execution_checks',[])
                    if check['command_history_index'] in closes]
            if {check['command_history_index'] for check in checks}!=closes:
                raise ValueError('fixed grasp is missing commanded close evidence')
            for check in checks:
                require_fixed_candidate(check['candidate'],policy)
            return []
        if policy=='none':
            if result['grasp_selection_audit'] is not None:raise ValueError('legacy selection audit unexpectedly active')
            return []
        audit=result['grasp_selection_audit']
        if (audit['policy']!=POLICY or audit['tilted_cost']!=TILTED_COST
                or audit['feasibility_checks_modified'] is not False or audit['global_optimum_verified'] is not False):
            raise ValueError('selection bias provenance differs')
        rows=audit['eligible_candidates']
        observed={row['candidate_id']:row for row in result['grasp_candidate_prevalidation_results'] if 'candidate_id' in row}
        if not rows or len({row['candidate_id'] for row in rows})!=len(rows):raise ValueError('selection audit inventory differs')
        for row in rows:
            bias=pose_bias(row['pose_orientation'])
            if (row['cost']!=bias['cost'] or row['family']!=bias['family']
                    or row['ranking_score']!=row['geometric_score']-row['cost']
                    or observed[row['candidate_id']]['score']!=row['geometric_score']):
                raise ValueError('original geometric score or finite ranking cost differs')
        selected=max(rows,key=lambda row:row['ranking_score'])
        if selected['candidate_id']!=audit['selected_candidate_id'] or selected['candidate_id']!=result['selected_grasp_candidate_id']:
            raise ValueError('selected grasp does not match audited ranking')
        if selected['cost']!=audit['selected_cost']:raise ValueError('selected finite cost differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['Python selection bias: '+str(error)]


def native_readback_errors(result,policy):
    try:
        validate_policy(policy)
        if policy in (*FIXED_YAWS,FIRST_COMPLETE,OUTSIDE_SCORE):raise ValueError('requested grasp diagnostic is Python-only')
        if result['grasp_selection_policy']!=policy:raise ValueError('selection policy differs')
        if policy=='none':return []
        values=result['shared_grasp_pose_values'];ids=result['shared_grasp_ids']
        if len(ids)!=24 or len(values)!=168:raise ValueError('shared candidate inventory differs')
        costs=[]
        for i in range(24):
            costs.append(pose_bias(dict(zip(('x','y','z','w'),values[7*i+3:7*i+7])))['cost'])
        if costs!=result['grasp_selection_costs']:raise ValueError('generator finite costs differ')
        selected=ids.index(result['shared_grasp_selected_id'])
        if result['grasp_selection_selected_cost']!=costs[selected]:raise ValueError('selected generator cost differs')
        cost=result['grasp_selection_solution_cost']
        if (not isfinite(cost) or cost+1e-9<costs[selected]
                or result['grasp_selection_selected_cost_verified'] is not True
                or result['grasp_selection_global_optimum_verified'] is not False):
            raise ValueError('bounded task cost or verification claim differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['native selection bias: '+str(error)]
