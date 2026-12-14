"""Opt-in base-frame rotation-vector constraints for loaded transfer only."""
from copy import deepcopy
from math import isfinite,pi

POLICY='gravity_preserving_loaded_transfer_v1'
NOMINAL_PROFILE='nominal'
TIGHT_Y_PROFILE='base_y_0p03_v1'
TIGHT_Y_YAW_PROFILE='base_y_0p03_yaw_0p10_v1'
AXIS_LIMITS={
    NOMINAL_PROFILE:(.05,.05,pi),
    TIGHT_Y_PROFILE:(.05,.03,pi),
    TIGHT_Y_YAW_PROFILE:(.05,.03,.10),
}
PROFILES=tuple(AXIS_LIMITS)


def validate_profile(profile, *, enabled, watch_policy, selection_policy):
    if profile not in PROFILES or profile!=NOMINAL_PROFILE and not (
            enabled and watch_policy=='owned_loaded_transfer_watch_v1'
            and selection_policy=='diagnostic_fixed_upright_yaw0_v1'):
        raise ValueError('tight loaded attitude constraints require constrained watched yaw-zero diagnostics')
    return profile


def state_space_readback(text,task):
    """Actual private-manager configuration evidence, not direct factory observation."""
    import json
    import re
    records=[];errors=[]
    planners={'RRTConnectkConfigDefault','PRMkConfigDefault','RRTstarkConfigDefault'}
    allowed={'panda_arm',*('panda_arm['+name+']' for name in planners)}
    keys={'policy','configuration','manager_joint_value','joint_model_enforced','internal_factory_directly_observed'}
    for line in text.splitlines():
        match=re.match(r'^\[payload_prediction_server-\d+\].*PANDA_PRIVATE_STATE_SPACE (\{.*\})$',line)
        if not match:continue
        try:
            value=json.loads(match.group(1))
            if (set(value)!=keys or value['policy']!='private_orientation_joint_space_v1'
                    or value['configuration'] not in allowed or value['manager_joint_value']!='1'
                    or value['joint_model_enforced'] is not True or value['internal_factory_directly_observed'] is not False):
                raise ValueError('private manager record differs')
            records.append(value)
        except (ValueError,TypeError,KeyError) as error:errors.append(str(error))
    try:
        required=set()
        for event in task.get('private_prediction_events',[]):
            request=event['request']
            if event['mode']!=2 or not request['motion_plan_request']['path_constraints']['orientation_constraints']:continue
            planner=request['motion_plan_request']['planner_id']
            if planner not in planners:raise ValueError('orientation request planner unsupported')
            required.update(('panda_arm','panda_arm['+planner+']'))
        if not required:raise ValueError('no actual orientation planning query')
        if not required<={r['configuration'] for r in records}:raise ValueError('actual private manager configuration not verified')
    except (ValueError,KeyError,TypeError) as error:errors.append(str(error))
    return dict(policy='private_orientation_joint_space_v1',verified=not errors,records=records,errors=errors,
                internal_factory_directly_observed=False,physical_success_awarded=False)


def constraint(target,profile=NOMINAL_PROFILE):
    from moveit_msgs.msg import Constraints,OrientationConstraint
    values=[target['orientation'][k] for k in 'xyzw']
    if (target['frame_id']!='panda_link0' or any(type(v) not in (int,float) or not isfinite(v) for v in values)
            or abs(sum(v*v for v in values)-1.)>1e-6):raise ValueError('loaded orientation requires a unit base-frame quaternion')
    if profile not in PROFILES:raise ValueError('unknown loaded orientation profile')
    x_limit,y_limit,z_limit=AXIS_LIMITS[profile]
    result=Constraints(name=POLICY);item=OrientationConstraint(link_name='panda_hand',weight=1.,
        absolute_x_axis_tolerance=x_limit,absolute_y_axis_tolerance=y_limit,absolute_z_axis_tolerance=z_limit,
        parameterization=OrientationConstraint.ROTATION_VECTOR)
    item.header.frame_id='panda_link0'
    for key,value in zip('xyzw',values):setattr(item.orientation,key,float(value))
    result.orientation_constraints=[item]
    return result


def empty(value):
    return not any(getattr(value,name) for name in ('joint_constraints','position_constraints','orientation_constraints','visibility_constraints'))


def metadata(target,profile,request_constraint):
    from rosidl_runtime_py.convert import message_to_ordereddict
    result=dict(policy=POLICY,target=deepcopy(target),constraints=deepcopy(message_to_ordereddict(request_constraint)))
    if profile!=NOMINAL_PROFILE:result['tilt_profile']=profile
    return result


def apply(node,stage,request,target):
    if not getattr(node,'constrain_loaded_transfer_orientation',False) or stage!='transfer':return None
    if getattr(node,'loaded_reverse_branch_policy','none')!='private_loaded_reverse_seed_v1' or not empty(request.path_constraints):
        raise ValueError('loaded orientation needs private transfer without other path constraints')
    profile=getattr(node,'loaded_transfer_tilt_profile',NOMINAL_PROFILE)
    request.path_constraints=constraint(target,profile)
    return metadata(target,profile,request.path_constraints)


def retime_request(node,step,request):
    if not getattr(node,'constrain_loaded_transfer_orientation',False) or step!='ompl_to_pre_place':return None
    operation=node.private_loaded_execution
    if request.phase!='ATTACHED_TRANSFER' or operation is None or operation.audit['whole_suffix_passed'] is not True:
        raise ValueError('constrained command lacks measured complete suffix owner')
    return apply(node,'transfer',request,operation.anchor['pre_place'])


def readback_errors(task):
    try:
        enabled=task.get('constrain_loaded_transfer_orientation',False)
        if type(enabled) is not bool:raise ValueError('orientation flag is not boolean')
        profile=validate_profile(task.get('loaded_transfer_tilt_profile',NOMINAL_PROFILE),enabled=enabled,
            watch_policy=task.get('loaded_transfer_watch_policy','none'),selection_policy=task.get('grasp_selection_policy','none'))
        if not enabled:
            def unexpected(value):
                if isinstance(value,dict):
                    return value.get('loaded_transfer_orientation') is not None or any(unexpected(v) for v in value.values())
                return isinstance(value,list) and any(unexpected(v) for v in value)
            if unexpected(task):raise ValueError('unrequested loaded orientation metadata')
            from .low_attitude_transfer import SERVICE
            for event in task.get('private_prediction_events',[]):
                if event.get('request',{}).get('motion_plan_request',{}).get('path_constraints',{}).get('name')==POLICY:
                    if task.get('enable_low_attitude_transfer') is True and event.get('service')==SERVICE:
                        # This route is bound to its own timing and constraint audit.
                        continue
                    raise ValueError('unrequested loaded orientation request')
            return []
        if enabled and task.get('loaded_reverse_branch_policy')!='private_loaded_reverse_seed_v1':
            raise ValueError('orientation constraint lacks private loaded policy')
        events=task.get('private_prediction_events',[]);seen=set()
        def check(report,target):
            observed=report.get('loaded_transfer_orientation')
            if report.get('stage')!='transfer':return
            if not enabled:
                if observed is not None:raise ValueError('unrequested loaded orientation constraint')
                return
            expected=metadata(target,profile,constraint(target,profile))
            if observed!=expected:raise ValueError('loaded constraint goal or tolerances differ')
            sequence=report.get('private_prediction_sequence')
            if sequence is None:
                if report['success']:raise ValueError('constraint request binding missing')
                return
            if type(sequence) is not int or not 1<=sequence<=len(events):raise ValueError('constraint query sequence invalid')
            event=events[sequence-1]
            if (event['mode']!=2 or event['request']['mode']!=2 or event['phase']!='ATTACHED_TRANSFER'
                    or event['request']['motion_plan_request']['path_constraints']!=expected['constraints']):
                raise ValueError('actual private plan did not request the loaded constraint')
            seen.add(sequence)
        rows=list(task.get('grasp_candidate_prevalidation_results',[]))
        rows += [attempt['forward'] for audit in task.get('open_reverse_branch_audits',[]) for attempt in audit['attempts']
                 if attempt.get('forward') is not None]
        for row in rows:
            for aggregate in row.get('loaded_path_checks',[]):
                if aggregate['stage']!='private_reverse_place_branch':continue
                probe=task['loaded_reverse_probe_audits'][aggregate['probe_audit_index']]
                for attempt in aggregate.get('attempts',[]):
                    for report in attempt['checks']:check(report,probe['pre_place'])
        for execution in task.get('loaded_reverse_execution_audits',[]):
            for branch in execution['branches']:
                for report in branch['checks']:check(report,execution['anchor']['pre_place'])
        declared={event['sequence'] for event in events if event['mode']==2 and event['phase']=='ATTACHED_TRANSFER'}
        if seen!=declared:raise ValueError('loaded transfer constraint coverage differs from actual private queries')
        commands=[e for e in task.get('arm_timing_events',[]) if e['step']=='ompl_to_pre_place']
        for event in commands:
            observed=event.get('loaded_transfer_orientation')
            if not enabled:
                if observed is not None:raise ValueError('unrequested constrained command')
                continue
            executions=task['loaded_reverse_execution_audits']
            if len(executions)!=1:raise ValueError('constrained command owner missing')
            target=executions[0]['anchor']['pre_place']
            if (observed!=metadata(target,profile,constraint(target,profile))
                    or event.get('path_constraints_checked') is not True):
                raise ValueError('final retimed command lacks constraint validation')
        if enabled and task.get('final_state')=='SUCCESS' and (not seen or len(commands)!=1):
            raise ValueError('successful task lacks constrained transfer coverage')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['loaded transfer orientation evidence: '+str(error)]
