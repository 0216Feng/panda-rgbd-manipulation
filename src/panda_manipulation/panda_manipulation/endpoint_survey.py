"""Bounded, read-only loaded endpoint IK observations, never a grasping task."""
from copy import deepcopy
from math import isfinite

from .computation_budget import BudgetExceeded
from .placement_precheck import placement_precheck_request, target_box_dimensions
from .payload_prediction import prediction_request, call_prediction
from .upright_grasp import classify
from .wrist_seed import SURVEY_POLICY as WRIST_POLICY,POLICY as WRIST_SEED_POLICY
from .ik_consistency import SURVEY_POLICY as CONSISTENT_POLICY,POLICY as CONSISTENCY_POLICY,WINDOW

POLICY='original_face_endpoint_survey_v1'
CONTACT_POLICY='original_contact_face_endpoint_survey_v4'
STOP='placement_endpoint_survey completed; no manipulation commanded'
ARM=[f'panda_joint{i}' for i in range(1,8)]
FINGERS=['panda_finger_joint1','panda_finger_joint2']
HOME=[0.,-.785,0.,-2.356,0.,1.571,.785]
SPEC=dict(policy=POLICY,inventory_size=24,admitted_indices=[0,2,4,6],maximum_seeds_per_face=3,
    maximum_queries=12,original_budget_s=40.,dimensions_m=[.05,.05,.08],finger_position_m=.024,
    source_phase='READY_WORLD',prediction_phase='ATTACHED_DESCENT',query_mode=0,
    stop_after_first_valid_endpoint_per_face=True,manipulation_commanded=False,
    global_scene_written=False,path_feasibility_implied=False,qualification_input_allowed=False)
WRIST_SPEC=dict(deepcopy(SPEC),policy=WRIST_POLICY,seed_policy=WRIST_SEED_POLICY,original_seed0_preserved=True)
CONSISTENT_SPEC=dict(deepcopy(WRIST_SPEC),policy=CONSISTENT_POLICY,ik_consistency_policy=CONSISTENCY_POLICY,
    guided_joint7_consistency_rad=WINDOW,seed0_consistency_rad=0.)
CONTACT_SPEC=dict(deepcopy(SPEC),policy=CONTACT_POLICY,admitted_indices=list(range(0,24,2)),
    maximum_queries=36,screening='closing_axis_box_face_only',tool_down_required=False,
    original_seed0_preserved=True,conditioned_wrist_seed=False)


def contract(policy):
    if policy==POLICY:return deepcopy(SPEC)
    if policy==WRIST_POLICY:return deepcopy(WRIST_SPEC)
    if policy==CONSISTENT_POLICY:return deepcopy(CONSISTENT_SPEC)
    if policy==CONTACT_POLICY:return deepcopy(CONTACT_SPEC)
    raise ValueError('unknown endpoint survey policy')


def screen(candidate,policy):
    decision=classify(candidate)
    if policy==CONTACT_POLICY:
        allowed=max(decision['object_up_dot_error'],decision['closing_face_dot_error'])<=1e-8
        decision.update(admitted=allowed,reason='upright object and box-face closing axis' if allowed
            else 'closing axis is not box-face aligned; not planned')
    return decision
REQUIRED=dict(grasp_candidate_policy='shared_palm_v1',task_geometry_policy='shared_nominal_geometry_v1',
    payload_contact_policy='shared_payload_contacts_v1',owned_attachment_calibration_policy='python_owned_attachment_pose_calibration_v2',
    numeric_limits_policy='shared_planning_numeric_limits_v1',computation_budget_policy='shared_task_computation_budget_v1',
    upright_grasp_policy='none',post_lift_refresh_policy='none',reset_to_home_before_execute=False,
    payload_settling_policy='shared_payload_settling_reset_v2',
    open_reverse_branch_policy='planned_open_reverse_seed_v1',loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',
    validate_plan_only_gripper=False,enable_dynamic_replanning=False,enable_grasp_candidate_prevalidation=True,
    use_fixed_home_start=False,execute_trajectories=True,visualize_only_execution=False)


def admission_errors(config):
    return [f'endpoint survey admission differs: {key}' for key,value in REQUIRED.items()
            if type(config.get(key)) is not type(value) or config.get(key)!=value]


def seed_state(node,index):
    if type(index) is not int or not 0<=index<3:raise ValueError('endpoint survey seed outside original bound')
    state=deepcopy(node.grasp_candidate_prevalidation_start_state if index==0 else node.fixed_home_state())
    if index:
        if list(state.joint_state.name)!=ARM:raise ValueError('fixed-home seed arm ordering differs')
        sign=1. if index==1 else -1.
        state.joint_state.position[0]=.5*sign
        state.joint_state.position[2]=1.5*sign
        state.joint_state.position[4]=-sign
    return state


def joint_values(names,positions,expected):
    if (len(names)!=len(expected) or set(names)!=set(expected) or len(positions)!=len(names)
            or any(type(p) not in (int,float) or not isfinite(p) for p in positions)):
        raise ValueError('endpoint survey joints are incomplete/nonfinite')
    return dict(zip(names,positions))


class Survey:
    def __init__(self,node):
        self.node=node;self.face=0;self.seed=0;self.pending=None

    def start(self):
        n=self.node
        try:
            if n.endpoint_survey_session is not None or n.endpoint_survey_reports:
                raise ValueError('endpoint survey cannot be dispatched twice')
            errors=admission_errors({key:getattr(n,key,None) for key in REQUIRED})
            if errors:raise ValueError('; '.join(errors))
            if n.payload_contact_session.phase!='READY_WORLD' or n.payload_contact_session.busy:
                raise ValueError('endpoint survey lacks acknowledged ready owner')
            from .shared_grasp_candidates import shared_payload
            from .geometry import pose_from_dict
            shared_contract=n.shared_grasp_contract
            expected=shared_payload(pose_from_dict(shared_contract['target_center']),pose_from_dict(shared_contract['place_center']),
                shared_contract.get('task_geometry_policy','legacy'))['candidates']
            if n.grasp_candidate_prevalidation_candidates!=[(c['orientation_yaw_offset_deg'],c) for c in expected]:
                raise ValueError('endpoint survey requires the unchanged original inventory')
            joint_values(list(n.grasp_candidate_prevalidation_start_state.joint_state.name),
                list(n.grasp_candidate_prevalidation_start_state.joint_state.position),ARM+FINGERS)
            if n.gripper_closed_position!=SPEC['finger_position_m']:raise ValueError('endpoint survey finger goal differs')
            n.computation_budget.admit('endpoint_survey_start')
            n.endpoint_survey_session=self;n.endpoint_survey_inventory=deepcopy(expected)
            spec=contract(n.endpoint_survey_policy)
            n.endpoint_survey_screen=[screen(c,n.endpoint_survey_policy) for c in expected]
            if [i for i,e in enumerate(n.endpoint_survey_screen) if e['admitted']]!=spec['admitted_indices']:
                raise ValueError('endpoint survey admitted faces differ')
            from rosidl_runtime_py.convert import message_to_ordereddict
            n.endpoint_survey_initial_joint_state=message_to_ordereddict(n.grasp_candidate_prevalidation_start_state.joint_state)
            from moveit_msgs.srv import GetPlanningScene
            from moveit_msgs.msg import PlanningSceneComponents
            query=GetPlanningScene.Request();query.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            def received(response):
                if not n.active:return
                try:
                    dimensions=target_box_dimensions(response.scene)
                    if dimensions!=SPEC['dimensions_m']:raise ValueError('endpoint survey target dimensions differ')
                    n.endpoint_survey_dimensions=dimensions
                    if n.endpoint_survey_policy in (WRIST_POLICY,CONSISTENT_POLICY):
                        from .wrist_seed import capture_geometry
                        capture_geometry(n,response.scene)
                    self.next()
                except (ValueError,KeyError,TypeError) as error:n.finish_failed('endpoint survey geometry: '+str(error))
            n.call_place_precheck_service(n.precheck_scene_client,query,received,
                lambda reason:n.finish_failed('endpoint survey scene: '+str(reason)))
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            n.finish_failed('endpoint survey admission: '+str(error))

    def next(self):
        n=self.node
        if not n.active:return
        spec=contract(n.endpoint_survey_policy)
        if self.face==len(spec['admitted_indices']):
            n.endpoint_survey_completed=True;n.finish_failed(STOP);return
        try:
            if n.payload_contact_session.phase!='READY_WORLD' or n.payload_contact_session.busy:
                raise ValueError('endpoint survey ready ownership changed')
            if self.seed==0:
                index=spec['admitted_indices'][self.face]
                n.endpoint_survey_reports.append(dict(inventory_index=index,
                    candidate_id=n.endpoint_survey_inventory[index]['candidate_id'],attempts=[]))
            face=n.endpoint_survey_reports[-1];candidate=n.endpoint_survey_inventory[face['inventory_index']]
            remaining=n.computation_budget.admit('endpoint_survey_seed')
            admitted_at=n.computation_budget.events[-1]['monotonic_s']
            request=placement_precheck_request(candidate,seed_state(n,self.seed),n.endpoint_survey_dimensions,
                n.group_name,n.end_effector_link,n.gripper_closed_position,n.place_object_clearance_m,
                shared_contract=n.shared_grasp_contract,payload_contact_policy=n.payload_contact_policy,object_pose_goal=True)
            if n.endpoint_survey_policy in (WRIST_POLICY,CONSISTENT_POLICY):
                from .wrist_seed import condition
                request.ik_request.robot_state=condition(n,request.ik_request.robot_state,
                    request.ik_request.pose_stamped,self.seed,candidate['candidate_id'])
            query=prediction_request(n,request.ik_request.robot_state,
                request.ik_request.robot_state.attached_collision_objects[0].object,'ATTACHED_DESCENT',0)
            query.header=deepcopy(request.ik_request.pose_stamped.header)
            query.waypoints=[deepcopy(request.ik_request.pose_stamped.pose)]
            if n.endpoint_survey_policy==CONSISTENT_POLICY and self.seed:
                query.ik_joint7_consistency_rad=WINDOW
            report=dict(seed_index=self.seed,executed=False,endpoint_valid=None,reason=None,
                remaining_original_budget_s=remaining,budget_checked_monotonic_s=admitted_at)
            face['attempts'].append(report);self.pending=report
            def valid(response):
                if not self.consume(report):return
                from moveit_msgs.msg import PlanningScene
                from .payload_contact_session import scene_snapshot
                scene=PlanningScene();scene.robot_state=deepcopy(response.solution)
                report.update(endpoint_valid=True,reason='private endpoint only; no path or physical success',
                    solution_joint_names=list(response.solution.joint_state.name),
                    solution_joint_positions=list(response.solution.joint_state.position),
                    solution_attachments=scene_snapshot(scene)['robot_state']['attached_collision_objects'])
                self.face+=1;self.seed=0;self.next()
            def rejected(reason):
                if not self.consume(report):return
                from .open_reverse_branch import geometric_rejection
                report.update(endpoint_valid=False,reason=reason)
                if not geometric_rejection(n.private_prediction_events,report,0,'ATTACHED_DESCENT'):
                    n.finish_failed('endpoint survey rejected non-geometric evidence: '+str(reason));return
                self.seed+=1
                if self.seed==3:self.face+=1;self.seed=0
                self.next()
            call_prediction(n,query,report,valid,rejected)
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            n.finish_failed('endpoint survey request/budget: '+str(error))

    def consume(self,report):
        n=self.node
        if not n.active:return False
        if n.endpoint_survey_session is not self or self.pending is not report:
            n.finish_failed('endpoint survey duplicate or foreign callback');return False
        self.pending=None;return True


def readback_errors(task):
    try:
        if task.get('endpoint_survey_policy','none')=='none':
            if (task.get('endpoint_survey_reports') or task.get('endpoint_survey_completed')
                    or task.get('endpoint_survey_inventory') is not None or task.get('endpoint_survey_screen')
                    or task.get('endpoint_survey_dimensions') is not None or task.get('endpoint_survey_initial_joint_state') is not None
                    or task.get('endpoint_survey_action_block_events')):
                raise ValueError('unrequested endpoint survey observations')
            return []
        spec=contract(task['endpoint_survey_policy'])
        if task['endpoint_survey_spec']!=spec:
            raise ValueError('endpoint survey policy/spec differs')
        if any(type(task['endpoint_survey_spec'].get(k)) is not type(v) for k,v in spec.items()):
            raise ValueError('endpoint survey spec scalar types differ')
        if any(type(i) is not int for i in task['endpoint_survey_spec']['admitted_indices']):
            raise ValueError('endpoint survey admitted index types differ')
        errors=admission_errors(task)
        if errors:raise ValueError('; '.join(errors))
        if (task['arm_timing_events'] or task['gripper_command_history'] or task['endpoint_survey_action_block_events']
                or task.get('open_reverse_branch_search_count',0) or task.get('loaded_reverse_probe_audits')
                or task.get('owned_attachment_calibration_count',0) or task.get('loaded_reverse_execution_audits')
                or task.get('payload_settling_events') or task.get('post_lift_refresh_events') or task.get('numeric_planning_calls')):
            raise ValueError('endpoint survey issued or attempted manipulation/model work')
        if task['final_state']=='SUCCESS':raise ValueError('endpoint survey cannot report manipulation success')
        from .shared_grasp_candidates import shared_payload
        from .geometry import pose_from_dict
        from .pick_plan_pipeline import object_aligned_place_pose
        from .placement_precheck import placement_object_goal
        from .shared_numeric_limits import balance_at
        from .prediction_source_contract import readback_errors as source_errors
        from .prediction_ik_diagnostics import errors as ik_errors
        shared_contract=task['shared_grasp_contract']
        phases=task['payload_contact_events']
        if len(phases)!=1 or phases[0]['phase']!='READY_WORLD':
            raise ValueError('endpoint survey changed global contact phase after initial ready setup')
        expected=shared_payload(pose_from_dict(shared_contract['target_center']),pose_from_dict(shared_contract['place_center']),
            shared_contract.get('task_geometry_policy','legacy'))['candidates']
        if task['endpoint_survey_inventory']!=expected or task['endpoint_survey_screen']!=[screen(c,task['endpoint_survey_policy']) for c in expected]:
            raise ValueError('endpoint survey original geometry/screening differs')
        if task['endpoint_survey_dimensions']!=SPEC['dimensions_m']:raise ValueError('endpoint survey box dimensions differ')
        initial=task['endpoint_survey_initial_joint_state']
        initial_values=joint_values(initial['name'],initial['position'],ARM+FINGERS)
        reports=task['endpoint_survey_reports'];events=task['private_prediction_events'];seen=[]
        if not isinstance(reports,list) or not 1<=len(reports)<=len(spec['admitted_indices']):raise ValueError('endpoint survey face bound differs')
        for face_index,face in enumerate(reports):
            index=spec['admitted_indices'][face_index];candidate=expected[index];attempts=face['attempts']
            if (face['inventory_index']!=index or type(face['inventory_index']) is not int
                    or face['candidate_id']!=candidate['candidate_id'] or not 1<=len(attempts)<=3):
                raise ValueError('endpoint survey face or seed ordering differs')
            hand=object_aligned_place_pose(placement_object_goal(candidate,task['place_object_clearance_m'],shared_contract,
                object_pose_goal=True),candidate['object_in_hand_pose'])
            for seed,report in enumerate(attempts):
                sequence=report['private_prediction_sequence'];seen.append(sequence)
                if (type(sequence) is not int or not 1<=sequence<=len(events) or report['seed_index']!=seed
                        or type(report['seed_index']) is not int or report['executed'] is not False
                        or abs(balance_at(task['computation_budget'],report['budget_checked_monotonic_s'])
                            -report['remaining_original_budget_s'])>1e-8):
                    raise ValueError('endpoint survey seed/query/budget binding differs')
                event=events[sequence-1];query=event['request'];state=query['start_state'];payload=query['payload']
                expected_window=WINDOW if task['endpoint_survey_policy']==CONSISTENT_POLICY and seed else 0.
                if query.get('ik_joint7_consistency_rad',0.)!=expected_window:
                    raise ValueError('endpoint survey consistency differs from declared seed policy')
                if (event['mode']!=0 or type(query['mode']) is not int or query['mode']!=0 or event['source_phase']!='READY_WORLD'
                        or query['source_phase']!='READY_WORLD' or event['phase']!='ATTACHED_DESCENT'
                        or query['phase']!='ATTACHED_DESCENT' or event['executed'] is not False
                        or query['header']['frame_id']!=hand['frame_id']
                        or query['waypoints']!=[dict(position=hand['position'],orientation=hand['orientation'])]
                        or query['velocity_scaling']!=.1 or query['acceleration_scaling']!=.1
                        or query.get('measure_palm_goal_clearance',False) is not False):
                    raise ValueError('endpoint survey query mode, phase, hand goal or scaling differs')
                actual=joint_values(state['joint_state']['name'],state['joint_state']['position'],ARM+FINGERS)
                start=dict(initial_values) if seed==0 else dict(zip(ARM,HOME))
                if seed:
                    sign=1. if seed==1 else -1.
                    start.update(panda_joint1=.5*sign,panda_joint3=1.5*sign,panda_joint5=-sign)
                start.update(dict.fromkeys(FINGERS,.024))
                if task['endpoint_survey_policy'] in (WRIST_POLICY,CONSISTENT_POLICY) and seed:
                    from .wrist_seed import guidance
                    start['panda_joint7']=guidance(hand,task['wrist_seed_model'],task['wrist_seed_geometry'])['proposed_joint7']
                if (actual!=start or state['is_diff'] is not True or state['joint_state']['velocity']
                        or state['joint_state']['effort'] or state['multi_dof_joint_state']['joint_names']):
                    raise ValueError('endpoint survey original seed or closed fingers differ')
                if seed==0 and state['joint_state']['header']!=initial['header']:
                    raise ValueError('endpoint survey measured seed stamp differs')
                local=candidate['object_in_hand_pose'];attached=state['attached_collision_objects']
                if (payload['id']!='target_cube' or payload['header']['frame_id']!='panda_hand'
                        or type(payload['operation']) is not int or payload['operation']!=0
                        or len(payload['primitives'])!=1 or payload['primitives'][0]['type']!=1
                        or payload['primitives'][0]['dimensions']!=SPEC['dimensions_m']
                        or payload['primitive_poses']!=[dict(position=local['position'],orientation=local['orientation'])]
                        or payload['pose']!=dict(position=dict(x=0.,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.))
                        or payload['meshes'] or payload['planes'] or payload['subframe_names']
                        or len(attached)!=1 or attached[0]['link_name']!='panda_hand' or attached[0]['touch_links']
                        or attached[0]['object']!=payload):
                    raise ValueError('endpoint survey payload geometry/ownership differs')
                if ik_errors(event['ik_diagnostics'],0,event['source_acquisition_report']) or event['ik_diagnostic_validation_errors']:
                    raise ValueError('endpoint survey IK observation invalid')
                valid=report['endpoint_valid']
                if type(valid) is not bool or not isinstance(report['reason'],str) or not report['reason'].strip():
                    raise ValueError('endpoint survey outcome missing')
                if valid:
                    if (seed!=len(attempts)-1 or event['errors'] or event['fraction']!=1.
                            or event['source_acquisition_report']['valid'] is not True):
                        raise ValueError('endpoint survey rejected candidate promoted or valid face retried')
                    values=joint_values(report['solution_joint_names'],report['solution_joint_positions'],ARM+FINGERS)
                    if (any(values[f]!=.024 for f in FINGERS)
                            or report['solution_attachments']!=event['predicted']['robot_state']['attached_collision_objects']):
                        raise ValueError('endpoint survey solution payload/fingers differ')
                    if task['endpoint_survey_policy']==CONSISTENT_POLICY:
                        from .ik_consistency import errors as consistency_errors
                        if consistency_errors(event['ik_consistency'],query,event['source_acquisition_report'],
                                event['ik_diagnostics']['available'],values['panda_joint7'],model=task.get('wrist_seed_model')):
                            raise ValueError('returned endpoint differs from actual consistency observation')
                else:
                    from .open_reverse_branch import geometric_rejection
                    if not geometric_rejection(events,report,0,'ATTACHED_DESCENT'):
                        raise ValueError('endpoint survey failed query is not a typed geometric rejection')
            if face_index<len(reports)-1 and len(attempts)!=3 and attempts[-1]['endpoint_valid'] is not True:
                raise ValueError('endpoint survey skipped remaining original seeds')
        if seen!=list(range(1,len(events)+1)) or len(seen)>spec['maximum_queries']:
            raise ValueError('endpoint survey unowned, duplicate or excess prediction calls')
        if type(task['endpoint_survey_completed']) is not bool:raise ValueError('endpoint survey completion label differs')
        if task['endpoint_survey_completed']:
            last=reports[-1]['attempts']
            if (len(reports)!=len(spec['admitted_indices']) or (len(last)!=3 and last[-1]['endpoint_valid'] is not True)
                    or task['final_state']!='FAILED' or task['failure_reason']!=STOP):
                raise ValueError('endpoint survey incomplete coverage or false manipulation verdict')
        errors=source_errors(task)
        if errors:raise ValueError('; '.join(errors))
        if task['endpoint_survey_policy']==CONSISTENT_POLICY and any('ik_consistency' not in e for e in events):
            raise ValueError('consistency observation missing from the declared V3 capture')
        from .wrist_seed import readback_errors as wrist_errors
        errors=wrist_errors(task)
        if errors:raise ValueError('; '.join(errors))
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['read-only endpoint survey evidence: '+str(error)]
