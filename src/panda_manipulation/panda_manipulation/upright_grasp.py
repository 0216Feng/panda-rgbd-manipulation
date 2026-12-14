"""Opt-in gravity/box-face grasp screening; no pose or controller writer."""
from copy import deepcopy
from math import isfinite

from .execution_scene_readback import _pose
from .geometry import Vector3, rotate_vector, pose_from_dict
from .computation_budget import BudgetExceeded

POLICY='gravity_box_face_grasp_v1'
SEED_FIRST_POLICY='gravity_box_face_seed_first_v2'
YAW90_POLICY='gravity_box_face_seed_first_yaw90_v3'
SPEC=dict(policy=POLICY,source_candidates=24,maximum_admissible_candidates=4,
    maximum_axis_dot_error=1e-8,reverse_activations=1,reverse_seeds=3,original_budget_s=40.,
    candidate_poses_changed=False,filtered_results_retained=True,controller_commanded=False,
    full_forward_and_loaded_revalidation_required=True)
SEED_FIRST_SPEC=dict(SPEC,policy=SEED_FIRST_POLICY,initialization_entry='screened_seed_first',prior_failure_required=False)
YAW90_SPEC=dict(SEED_FIRST_SPEC,policy=YAW90_POLICY,initial_inventory_index=2,initial_yaw_deg=90.)


def initial_index(policy):
    return {SEED_FIRST_POLICY:0,YAW90_POLICY:2}.get(policy)


def contract(policy):
    if policy==POLICY:return deepcopy(SPEC)
    if policy==SEED_FIRST_POLICY:return deepcopy(SEED_FIRST_SPEC)
    if policy==YAW90_POLICY:return deepcopy(YAW90_SPEC)
    raise ValueError('unknown upright grasp policy')


def spec_matches(value,policy=POLICY):
    expected=contract(policy)
    return (isinstance(value,dict) and value==expected
        and all(type(value.get(key)) is type(item) for key,item in expected.items()))


def classify(candidate):
    if not isinstance(candidate.get('candidate_id'),str) or not candidate['candidate_id']:
        raise ValueError('upright candidate identity missing')
    pitch=candidate['grasp_pitch_offset_deg']
    if type(pitch) not in (int,float) or not isfinite(pitch):raise ValueError('upright candidate pitch malformed')
    hand,object_pose=_pose(candidate['grasp_pose']),_pose(candidate['object_pose'])
    if candidate['grasp_pose'].get('frame_id')!='panda_link0' or candidate['object_pose'].get('frame_id')!='panda_link0':
        raise ValueError('upright policy requires the declared base/gravity frame')
    down=rotate_vector(Vector3(0.,0.,1.),hand.orientation)
    closing=rotate_vector(Vector3(0.,1.,0.),hand.orientation)
    up=rotate_vector(Vector3(0.,0.,1.),object_pose.orientation)
    faces=[rotate_vector(Vector3(1.,0.,0.),object_pose.orientation),
           rotate_vector(Vector3(0.,1.,0.),object_pose.orientation)]
    dot=lambda a,b:a.x*b.x+a.y*b.y+a.z*b.z
    down_error=abs(1.+down.z);up_error=abs(1.-up.z)
    face_error=max(0.,1.-max(abs(dot(closing,normal)) for normal in faces))
    allowed=(pitch==0. and max(down_error,up_error,face_error)<=SPEC['maximum_axis_dot_error'])
    return dict(candidate_id=candidate['candidate_id'],admitted=allowed,tool_down_dot_error=down_error,
        object_up_dot_error=up_error,closing_face_dot_error=face_error,
        reason='gravity and box-face aligned' if allowed else 'not gravity/box-face aligned; not planned')


def screened_candidate(node,candidate):
    inventory=getattr(node,'upright_grasp_inventory',None)
    events=getattr(node,'upright_grasp_screen_events',[])
    if inventory is None:return False
    matching=[(i,original) for i,(_,original) in enumerate(inventory) if original['candidate_id']==candidate['candidate_id']]
    if len(matching)!=1:return False
    index,original=matching[0]
    keys=('candidate_id','object_pose','object_in_hand_pose','pre_grasp_pose','grasp_pose','lift_pose',
          'grasp_pitch_offset_deg','orientation_yaw_offset_deg')
    return (index<len(events) and events[index]['index']==index and all(candidate.get(k)==original.get(k) for k in keys)
        and events[index]['decision']==classify(original) and events[index]['decision']['admitted'] is True
        and events[index].get('planning_admitted', True) is True)


def before_close(node,stage):
    """Measured recovery may translate a grasp, but cannot introduce corner grips."""
    if not node.active:return False
    check=dict(stage=stage,command_history_index=len(node.gripper_command_history),candidate=deepcopy(node.candidate),
        decision=None,errors=[])
    node.upright_grasp_execution_checks.append(check)
    try:
        if node.upright_grasp_inventory is None or len(node.upright_grasp_screen_events)!=24:
            raise ValueError('physical close requires the complete original inventory screening')
        remaining=node.computation_budget.admit('upright_grasp_close_geometry')
        check.update(remaining_original_budget_s=remaining,
            budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s'])
        check['decision']=classify(node.candidate)
        if not check['decision']['admitted']:raise ValueError('physical close candidate is not gravity/face aligned')
        from .grasp_selection_bias import FIXED_YAWS,require_fixed_candidate
        selection=getattr(node,'grasp_selection_policy','none')
        if selection in FIXED_YAWS:require_fixed_candidate(node.candidate,selection)
        return True
    except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
        check['errors'].append(str(error));node.finish_failed('upright physical grasp: '+str(error));return False


def screen_queue(node):
    """Iterative skipping retains the complete denominator and never edits poses."""
    if not node.active:return False
    try:
        from .shared_grasp_candidates import shared_payload
        queue=node.grasp_candidate_prevalidation_candidates
        if node.upright_grasp_inventory is None:
            contract=node.shared_grasp_contract
            expected=shared_payload(pose_from_dict(contract['target_center']),pose_from_dict(contract['place_center']),
                contract.get('task_geometry_policy','legacy'))['candidates']
            if (len(queue)!=24 or [candidate for _,candidate in queue]!=expected
                    or any(type(yaw) not in (int,float) or yaw!=candidate['orientation_yaw_offset_deg'] for yaw,candidate in queue)):
                raise ValueError('upright screening requires the unchanged 24-candidate inventory')
            node.upright_grasp_inventory=deepcopy(queue)
        if queue!=node.upright_grasp_inventory:raise ValueError('upright candidate queue changed')
        events=node.upright_grasp_screen_events
        fixed_id=getattr(node,'fixed_grasp_planning_candidate_id',None)
        index=node.grasp_candidate_prevalidation_index
        if type(index) is not int or not 0<=index<=len(queue) or index==len(queue) and len(events)!=len(queue):
            raise ValueError('upright screening cursor is invalid or skipped the inventory')
        while node.grasp_candidate_prevalidation_index<len(queue):
            index=node.grasp_candidate_prevalidation_index;yaw,candidate=queue[index]
            node.computation_budget.check()
            if len(events)==index+1 and events[-1]['index']==index and events[-1].get('planning_admitted',events[-1]['decision']['admitted']):
                return True
            if len(events)!=index:raise ValueError('upright screening index rewound or skipped')
            remaining=node.computation_budget.admit('upright_grasp_geometry_screen')
            decision=classify(candidate)
            event=dict(index=index,decision=decision,remaining_original_budget_s=remaining,
                budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s'])
            admitted=decision['admitted'] and (fixed_id is None or fixed_id==candidate['candidate_id'])
            if fixed_id is not None:
                event.update(fixed_planning_candidate_id=fixed_id,planning_admitted=admitted)
            events.append(event)
            if admitted:return True
            reason=decision['reason'] if not decision['admitted'] else 'outside fixed grasp planning scope; not planned'
            node.grasp_candidate_prevalidation_results.append(dict(candidate_id=candidate['candidate_id'],
                candidate=deepcopy(candidate),yaw_offset_deg=yaw,feasible=False,reason=reason,
                upright_geometry_screen=deepcopy(decision),upright_inventory_index=index))
            node.grasp_candidate_prevalidation_index+=1
        return False
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
        node.finish_failed('upright grasp screening: '+str(error));return False


def readback_errors(task):
    try:
        policy=task.get('upright_grasp_policy','none');inventory=task.get('upright_grasp_inventory')
        events=task.get('upright_grasp_screen_events',[])
        execution=task.get('upright_grasp_execution_checks',[])
        if policy=='none':
            if inventory is not None or events or execution:raise ValueError('unrequested upright screening activity')
            return []
        if policy not in (POLICY,SEED_FIRST_POLICY,YAW90_POLICY) or not spec_matches(task.get('upright_grasp_spec'),policy):
            raise ValueError('upright policy/contract differs')
        if task.get('post_lift_refresh_policy','none')!='none':raise ValueError('upright diagnostic cannot mix model refresh')
        required=dict(grasp_candidate_policy='shared_palm_v1',loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',
            open_reverse_branch_policy='planned_open_reverse_seed_v1',execute_trajectories=True,visualize_only_execution=False)
        if any(type(task.get(key)) is not type(value) or task.get(key)!=value for key,value in required.items()):
            raise ValueError('upright execution/conditioning route differs')
        if inventory is None:
            if events or execution or task.get('final_state')=='SUCCESS':raise ValueError('upright inventory missing')
            return []
        from .shared_grasp_candidates import shared_payload
        from .shared_numeric_limits import balance_at
        contract=task['shared_grasp_contract']
        expected=shared_payload(pose_from_dict(contract['target_center']),pose_from_dict(contract['place_center']),
            contract.get('task_geometry_policy','legacy'))['candidates']
        if (len(inventory)!=24 or [candidate for _,candidate in inventory]!=expected or len(events)>24
                or any(type(yaw) not in (int,float) or yaw!=candidate['orientation_yaw_offset_deg'] for yaw,candidate in inventory)):
            raise ValueError('upright inventory/denominator changed')
        rows=task['grasp_candidate_prevalidation_results']
        fixed_id=task.get('fixed_grasp_planning_candidate_id')
        if fixed_id is not None:
            from .grasp_selection_bias import fixed_candidate_id
            if (task.get('enable_geometric_hint_lift_screen') is not True
                    or fixed_id!=fixed_candidate_id(task['grasp_selection_policy'])):
                raise ValueError('fixed grasp planning scope differs')
        for index,event in enumerate(events):
            candidate=inventory[index][1];decision=classify(candidate)
            if (type(event['index']) is not int or event['index']!=index or event['decision']!=decision
                    or abs(balance_at(task['computation_budget'],event['budget_checked_monotonic_s'])
                        -event['remaining_original_budget_s'])>1e-8):
                raise ValueError('upright geometry or original budget replay differs')
            matching=[row for row in rows if row.get('candidate_id')==candidate['candidate_id']]
            admitted=decision['admitted'] and (fixed_id is None or fixed_id==candidate['candidate_id'])
            if fixed_id is not None:
                if event.get('fixed_planning_candidate_id')!=fixed_id or event.get('planning_admitted') is not admitted:
                    raise ValueError('fixed grasp planning admission differs')
            elif 'fixed_planning_candidate_id' in event or 'planning_admitted' in event:
                raise ValueError('unexpected fixed grasp planning marker')
            if not admitted:
                skipped=[row for row in matching if row.get('upright_inventory_index')==index]
                if (len(skipped)!=1 or skipped[0].get('feasible') is not False
                        or skipped[0].get('upright_geometry_screen')!=decision
                        or skipped[0].get('candidate',candidate)!=candidate
                        or (decision['admitted'] and skipped[0].get('reason')!='outside fixed grasp planning scope; not planned')
                        or any(row.get('feasible') is True for row in matching)):
                    raise ValueError('filtered candidate was hidden or promoted')
        from types import SimpleNamespace
        source=SimpleNamespace(upright_grasp_inventory=inventory,upright_grasp_screen_events=events)
        if any(not screened_candidate(source,audit['candidate']) for audit in task.get('open_reverse_branch_audits',[])):
            raise ValueError('conditioned candidate differs from its screened inventory geometry')
        commands=task.get('gripper_command_history',[])
        if policy==YAW90_POLICY and (len(events)==24 or commands or task.get('final_state')=='SUCCESS'):
            audits=task.get('open_reverse_branch_audits',[])
            if (task.get('open_reverse_branch_search_count')!=1 or len(audits)!=1
                    or audits[0].get('initial_inventory_index')!=2
                    or audits[0].get('entry')!='screened_seed_first'):
                raise ValueError('yaw-90 completed screening lost its sole designated initialization')
        covered=set();seen_indices=set()
        for check in execution:
            index=check['command_history_index'];decision=classify(check['candidate'])
            if (type(index) is not int or index<0 or index in seen_indices or check['decision']!=decision
                    or not check['stage'].startswith('gripper_closed')
                    or abs(balance_at(task['computation_budget'],check['budget_checked_monotonic_s'])
                        -check['remaining_original_budget_s'])>1e-8):
                raise ValueError('physical grasp geometry/budget binding differs')
            seen_indices.add(index)
            if index<len(commands):
                if commands[index]['stage']!=check['stage'] or not decision['admitted'] or check['errors']:
                    raise ValueError('misaligned or rejected physical grasp was commanded')
                covered.add(index)
        if task.get('final_state')=='SUCCESS' and (
                not covered or any(i not in covered for i,c in enumerate(commands) if c['stage'].startswith('gripper_closed'))):
            raise ValueError('successful upright task lacks every physical close geometry check')
        if task.get('final_state')=='SUCCESS':
            if len(events)!=24:raise ValueError('successful upright task lacks complete screening')
            selected=task['selected_grasp_candidate_id']
            if selected not in {e['decision']['candidate_id'] for e in events if e['decision']['admitted']}:
                raise ValueError('selected grasp is not gravity/face aligned')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['upright grasp evidence: '+str(error)]
