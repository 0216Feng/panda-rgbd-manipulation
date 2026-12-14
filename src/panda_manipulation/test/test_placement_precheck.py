import ast
import math
from typing import Dict, Optional
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.placement_precheck import target_box_dimensions
from panda_manipulation import pick_plan_pipeline


def method(name, **symbols):
    tree = ast.parse(Path(pick_plan_pipeline.__file__).read_text())
    function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
    namespace = {"__name__": "panda_manipulation.pick_plan_pipeline", "__package__": "panda_manipulation",
                 "grasp_candidate_clearance_eligible":
                 pick_plan_pipeline.grasp_candidate_clearance_eligible, **symbols}
    exec(compile(ast.Module(body=[function], type_ignores=[]), "pipeline_method", "exec"), namespace)
    return namespace[name]


def test_failed_upright_approach_skips_useless_endpoint_queries_and_keeps_reason():
    completed=[]
    node=NS(get_parameter=lambda _:NS(value=True),complete_grasp_cartesian_candidate=completed.append)
    result=dict(feasible=False,reason='joint margin rejected',approach_rejection_reason='joint margin rejected')
    def forbidden(*args):pytest.fail('infeasible upright branch must not query endpoint')
    method('precheck_grasp_place_endpoint',isfinite=math.isfinite,deepcopy=forbidden)(
        node,dict(grasp_pitch_offset_deg=0.),result)
    assert completed==[result] and result['feasible'] is False
    assert result['reason']==result['approach_rejection_reason']=='joint margin rejected'
    assert result['place_endpoint_checks']==[] and result['place_endpoint_valid'] is None
    assert result['loaded_path_valid'] is False
    assert result['place_endpoint_check_skipped']=='infeasible_upright_approach_no_reverse_recovery'


@pytest.mark.parametrize('case',('feasible','tilted','nonfinite','missing_pitch','missing_reason','endpoint_only','inflight_seed','prior_checks','malformed_feasible'))
def test_skipping_never_removes_eligible_or_reverse_branch_endpoint_checks(case):
    class NormalPath(Exception):pass
    candidate=dict(grasp_pitch_offset_deg=0.)
    result=dict(feasible=False,approach_rejection_reason='original rejection',reason='original rejection')
    if case=='feasible':result['feasible']=True
    elif case=='tilted':candidate['grasp_pitch_offset_deg']=20.
    elif case=='nonfinite':candidate['grasp_pitch_offset_deg']=float('nan')
    elif case=='missing_pitch':candidate.pop('grasp_pitch_offset_deg')
    elif case=='missing_reason':result.pop('approach_rejection_reason')
    elif case=='prior_checks':result['place_endpoint_checks']=[{'seed_index':0,'endpoint_valid':False}]
    elif case=='malformed_feasible':result['feasible']=0
    node=NS(get_parameter=lambda _:NS(value=case!='endpoint_only'),grasp_candidate_prevalidation_start_state=object(),
            complete_grasp_cartesian_candidate=lambda _:pytest.fail('normal path prematurely completed'))
    def reached(value):raise NormalPath()
    with pytest.raises(NormalPath):
        method('precheck_grasp_place_endpoint',isfinite=math.isfinite,deepcopy=reached)(
            node,candidate,result,seed_index=1 if case=='inflight_seed' else 0)
    assert 'place_endpoint_check_skipped' not in result


def fraction_failure_node():
    calls=[];failures=[]
    stage='cartesian_pre_place_transfer_stage_4_of_4'
    node=NS(active=True,execute_trajectories=True,visualize_only_execution=False,
        cartesian_retry_used={},cartesian_retry_max_step=.005,candidate={'goal':{}},
        required_cartesian_fraction=lambda name:1.,record_step=lambda *args:None,
        get_logger=lambda:NS(warn=lambda *args:None),
        make_cartesian_request=lambda *args,**kwargs:NS(),
        dispatch_cartesian_request=lambda *args:calls.append(('retry',None)),
        try_execute_pre_grasp_alignment_prefix=lambda *args:False,
        try_execute_contact_prefix=lambda *args:False,
        should_try_pre_grasp_alignment_recovery=lambda *args:False,
        should_try_approach_recovery=lambda *args:False,
        should_try_equivalent_grasp_orientation=lambda *args:False,
        try_pre_place_transfer_ompl_fallback=lambda *args,**kwargs:(calls.append(('fallback',kwargs['planning_failure'])) or True),
        fail_cartesian_with_diagnostic=lambda *args:failures.append(args),
        finish_failed=lambda reason:failures.append(reason))
    return node,stage,calls,failures


def test_partial_transfer_retries_cartesian_before_one_measured_state_fallback():
    node,stage,calls,failures=fraction_failure_node()
    response=NS(fraction=5/6,error_code=NS(val=1))
    future=NS(result=lambda:response)
    callback=method('on_cartesian_result',isfinite=math.isfinite)
    next_step=lambda:pytest.fail('partial Cartesian trajectory must not advance the task')
    callback(node,future,stage,'goal',next_step)
    assert calls==[('retry',None)] and not failures
    callback(node,future,stage,'goal',next_step)
    assert [call[0] for call in calls]==['retry','fallback'] and not failures
    assert 'fraction=0.833' in calls[-1][1] and 'required=1.000' in calls[-1][1]


@pytest.mark.parametrize('case',['error','nan','negative','virtual','visualization','other_stage'])
def test_transfer_planning_fallback_rejects_bad_responses_and_virtual_execution(case):
    node,stage,calls,failures=fraction_failure_node()
    code=1;fraction=.5
    if case=='error':code=-10
    elif case=='nan':fraction=math.nan
    elif case=='negative':fraction=-.1
    elif case=='virtual':node.execute_trajectories=False
    elif case=='visualization':node.visualize_only_execution=True
    else:stage='cartesian_approach'
    node.cartesian_retry_used[stage]=True
    method('on_cartesian_result',isfinite=math.isfinite)(node,NS(result=lambda:NS(fraction=fraction,error_code=NS(val=code))),
        stage,'goal',lambda:pytest.fail('failed plan advanced'))
    assert not calls and failures


@pytest.mark.parametrize('fault',[None,'used','tactile','rigid'])
def test_measured_transfer_fallback_is_once_and_requires_a_held_payload(fault):
    plans=[];records=[]
    node=NS(active=True,pre_place_transfer_ompl_fallback_used=fault=='used',
        enable_tactile_grasp_supervision=True,tactile_contact_status=lambda:(fault!='tactile','contact check'),
        verify_payload_after_transfer=lambda *args,**kwargs:fault!='rigid',payload_transfer_tolerance_m=.03,
        record_step=lambda *args:records.append(args),current_start_state=object(),
        pre_place_candidate_attempt_count=2,payload_transfer_execution_replan_count=2,
        plan_pre_place_candidate=lambda:plans.append(True),
        schedule_payload_transfer_execution_replan=lambda callback:callback())
    callback=method('try_pre_place_transfer_ompl_fallback',Optional=Optional)
    used=callback(node,'cartesian_pre_place_transfer_stage_4_of_4','goal',planning_failure='fraction=0.833')
    assert used is (fault is None)
    if fault is None:
        assert plans==[True] and node.current_start_state is None
        assert node.pre_place_candidate_attempt_count==node.payload_transfer_execution_replan_count==0
        assert 'fraction=0.833' in records[-1][2]
        assert not callback(node,'cartesian_pre_place_transfer_stage_4_of_4','goal',planning_failure='fraction=0.833')
        assert plans==[True]
    else:
        assert plans==[]


@pytest.mark.parametrize('full_pose',[False,True])
def test_lift_continuation_uses_the_selected_calibration_orientation_convention(full_pose):
    from test_measured_fk_sampling import full_pose_evidence
    from panda_manipulation.attachment_calibration import proposal,FULL_POSE_POLICY
    from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion,compose_pose,pose_from_dict,rotate_vector
    from panda_manipulation.shared_grasp_candidates import shared_payload
    from panda_manipulation.placement_precheck import placement_object_goal
    value,observation=full_pose_evidence()
    original=proposal(value['nominal_object_pose'],value['nominal_object_in_hand_pose'],value['reference'],observation,value['probe'])
    payload=shared_payload(PoseSpec('panda_link0',Vector3(.52,0.,.04),Quaternion(0.,0.,0.,1.)),
                           PoseSpec('panda_link0',Vector3(.45,-.08,.041),Quaternion(0.,0.,0.,1.)))
    candidate=deepcopy(payload['candidates'][0])
    candidate['object_in_hand_pose']=deepcopy((value if full_pose else original)['measured_object_in_hand_pose'])
    continued=[];failures=[]
    node=NS(candidate=candidate,shared_grasp_contract=payload['shared_grasp_contract'],
        payload_place_compensation_applied=False,place_object_clearance_m=.001,
        owned_attachment_calibration_policy=FULL_POSE_POLICY if full_pose else original['policy'],
        use_ompl_for_place=True,use_cartesian_pre_place_transfer=True,pre_place_height_offset=.12,
        record_step=lambda *args:None,finish_failed=failures.append,
        begin_cartesian_pre_place_transfer=lambda:continued.append(True))
    method('after_lift_contact',deepcopy=deepcopy,placement_object_goal=placement_object_goal,
        object_aligned_place_pose=pick_plan_pipeline.object_aligned_place_pose,
        payload_compensated_place_pose=pick_plan_pipeline.payload_compensated_place_pose,
        translated_pose_dict=pick_plan_pipeline.translated_pose_dict,sqrt=math.sqrt)(node)
    assert continued==[True] and not failures
    actual_object=compose_pose(pose_from_dict(node.candidate['place_pose']),
        pose_from_dict(value['measured_object_in_hand_pose']),'panda_link0')
    assert actual_object.position.as_dict()==pytest.approx(dict(x=.45,y=-.08,z=.041),abs=1e-12)
    up=rotate_vector(Vector3(0.,0.,1.),actual_object.orientation)
    if full_pose:
        assert (up.x,up.y,up.z)==pytest.approx((0.,0.,1.),abs=1e-12)
    else:
        assert math.degrees(math.acos(up.z))>15.
    assert node.candidate['pre_place_pose']['position']['z']-node.candidate['place_pose']['position']['z']==pytest.approx(.12)


@pytest.mark.parametrize("fraction,points", [(float("nan"), [1]),
                                             (1.1, [1]), (-0.1, [1]), (1.0, [])])
def test_invalid_cartesian_response_cannot_remain_feasible(fraction, points):
    completed = []
    response = NS(fraction=fraction, error_code=NS(val=1),
                  solution=NS(joint_trajectory=NS(points=points)))
    node = NS(complete_grasp_cartesian_candidate=completed.append)
    provisional = {"feasible": True}
    method("on_grasp_prevalidation_cartesian_result", Dict=Dict,
           isfinite=math.isfinite)(node, NS(result=lambda: response),
                                 0.0, {"id": "candidate"}, provisional)
    assert completed == [provisional]
    assert provisional["feasible"] is False
    assert provisional["reason"].startswith("Cartesian result error:")


def test_approach_prevalidation_uses_bounded_service_and_fails_closed():
    completed = []
    candidate = {"grasp_pose": "grasp", "pre_grasp_pose": "pre"}
    provisional = {"feasible": True}
    request = NS()
    client = object()
    def bounded(actual_client, actual_request, success, failure):
        assert actual_client is client
        assert actual_request.waypoints == ["pre", "grasp"]
        assert actual_request.avoid_collisions is True
        failure("service response timed out")
    node = NS(grasp_candidate_cartesian_prevalidation_index=0,
              grasp_candidate_cartesian_prevalidation=[(0, candidate, provisional, "end")],
              cartesian_retry_max_step=0.005, cartesian_client=client,
              make_cartesian_request=lambda *args, **kwargs: request,
              to_pose=lambda value: value, call_place_precheck_service=bounded,
              complete_grasp_cartesian_candidate=completed.append)
    method("prevalidate_next_grasp_cartesian_candidate")(node)
    assert completed == [provisional]
    assert provisional["feasible"] is False
    assert "timed out" in provisional["reason"]


@pytest.mark.parametrize("valid", [None, False])
def test_endpoint_rejection_cannot_be_selected_by_approach_fallback(valid):
    failures = []
    candidate = {"score": 100, "candidate": {}, "feasible": True,
                 "place_endpoint_valid": valid, "joint_limit_margin": 0.4}
    node = NS(get_parameter=lambda _: NS(value=True),
              grasp_candidate_prevalidation_results=[candidate],
              grasp_candidate_prevalidation_min_joint_limit_margin=0.01,
              grasp_candidate_min_obstacle_clearance_m=0.0,
              finish_failed=failures.append)
    method("select_prevalidated_grasp_candidate")(node)
    assert len(failures) == 1
    assert "no eligible reachable candidate" in failures[0]


def test_timeout_discards_late_service_response():
    success, failures, destroyed = [], [], []
    timer = NS(cancel=lambda: None)
    future = NS(add_done_callback=lambda callback: setattr(timer, "receive", callback))
    client = NS(service_is_ready=lambda: True, call_async=lambda _: future)
    def create_timer(period, callback, **kwargs):
        assert period == 10.0
        timer.fire = callback
        return timer
    node = NS(create_timer=create_timer, destroy_timer=destroyed.append)
    invoke = method("call_place_precheck_service", Clock=lambda **_: None,
                    ClockType=NS(STEADY_TIME=1))
    invoke(node, client, object(), success.append, failures.append)
    timer.fire()
    timer.receive(NS(result=lambda: "late"))
    assert failures == ["service response timed out"]
    assert not success
    assert destroyed == [timer]


@pytest.mark.parametrize("dimensions", [[0.05, 0.05, 0.08], [0.0, 0.05, 0.08], [float("nan"), 1, 1], [1, 1]])
def test_scene_dimensions_are_read_and_validated(dimensions):
    shape = NS(type=1, BOX=1, dimensions=dimensions)
    obj = NS(id="target_cube", primitives=[shape], meshes=[], planes=[])
    scene = NS(world=NS(collision_objects=[obj]))
    if dimensions == [0.05, 0.05, 0.08]:
        assert target_box_dimensions(scene) == dimensions
    else:
        with pytest.raises(ValueError):
            target_box_dimensions(scene)


def test_request_carries_nominal_payload_without_mutating_live_state():
    messages = pytest.importorskip("moveit_msgs.msg")
    from panda_manipulation.placement_precheck import placement_precheck_request
    def pose(x, y, z, qx=0.0, qw=1.0, frame="panda_link0"):
        return {"frame_id": frame, "position": dict(x=x, y=y, z=z),
                "orientation": dict(x=qx, y=0.0, z=0.0, w=qw)}
    candidate = {"place_pose": pose(0.5, -0.3, 0.16, 1.0, 0.0),
                 "object_pose": pose(0.55, 0.0, 0.04),
                 "object_in_hand_pose": pose(0.01, 0.0, 0.10, 1.0, 0.0, "panda_hand")}
    seed = messages.RobotState()
    seed.joint_state.name = [f"panda_joint{i}" for i in range(1, 8)]
    seed.joint_state.position = [0.0] * 7
    original = deepcopy(candidate)
    request = placement_precheck_request(candidate, seed, [0.05, 0.05, 0.08],
                                        "panda_arm", "panda_hand", 0.024, 0.008)
    ik = request.ik_request
    assert ik.avoid_collisions and ik.robot_state.is_diff
    assert ik.pose_stamped.pose.position.x == pytest.approx(0.49)
    assert ik.pose_stamped.pose.position.z == pytest.approx(0.148)
    assert list(ik.robot_state.joint_state.position[-2:]) == [0.024, 0.024]
    attached, = ik.robot_state.attached_collision_objects
    assert attached.object.id == "target_cube"
    assert list(attached.object.primitives[0].dimensions) == [0.05, 0.05, 0.08]
    assert attached.object.primitive_poses[0].position.x == 0.01
    assert attached.link_name == "panda_hand"
    assert not seed.attached_collision_objects and len(seed.joint_state.name) == 7
    assert candidate == original
@pytest.mark.parametrize('damage',[None,'different_target','different_start','different_payload',
                                   'no_typed_refusal','sent','different_scope','looser_orientation','wrong_policy'])
@pytest.mark.parametrize('tight',[False,True])
def test_nominal_ompl_transfer_preserves_the_original_unsent_cartesian_request(damage,tight):
    from copy import deepcopy
    from panda_manipulation.loaded_path_precheck import (
        TIGHT_TRANSFER_GOAL,TRANSFER_GOAL_ORIENTATION_RAD,TRANSFER_GOAL_POSITION_M,valid_nominal_transfer_fallback,
    )
    target=dict(position=dict(x=.5,y=-.3,z=.16),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    header=dict(frame_id='panda_link0')
    shared=dict(source_phase='APPROACH_WORLD',phase='ATTACHED_TRANSFER',
        start_state={'joint_state':{'position':[.1]*7}},payload={'id':'target_cube'})
    goal=dict(position_constraints=[dict(header=header,link_name='panda_hand',
        constraint_region=dict(primitive_poses=[deepcopy(target)]))],
        orientation_constraints=[dict(header=header,link_name='panda_hand',
            orientation=deepcopy(target['orientation']),**{f'absolute_{axis}_axis_tolerance':.04 for axis in 'xyz'})])
    old=dict(sequence=1,mode=1,phase='ATTACHED_TRANSFER',source_phase='APPROACH_WORLD',
        executed=False,source_expected={'owner':'same'},
        source_validation_errors=[],diagnostic_validation_errors=[],goal_clearance_validation_errors=[],
        source_acquisition_report=dict(valid=False,failure_stage='cartesian'),wall_time_s=.1,
        errors=['private Cartesian path incomplete'],request=dict(deepcopy(shared),mode=1,header=header,waypoints=[target]))
    new=dict(sequence=2,mode=2,phase='ATTACHED_TRANSFER',source_phase='APPROACH_WORLD',
        executed=False,source_expected={'owner':'same'},
        request=dict(deepcopy(shared),mode=2,motion_plan_request=dict(goal_constraints=[goal])))
    prior=dict(stage='transfer',private_prediction_sequence=1,success=False,executed=False,nominal_payload_attached=True)
    report=dict(stage='transfer',private_prediction_sequence=2,executed=False,nominal_payload_attached=True,
                cartesian_transfer_refusal=prior)
    if tight:
        report['nominal_transfer_goal_policy']=TIGHT_TRANSFER_GOAL
        goal['position_constraints'][0]['constraint_region']['primitives']=[
            dict(type=2,dimensions=[TRANSFER_GOAL_POSITION_M])]
        goal['orientation_constraints'][0].update(
            {f'absolute_{axis}_axis_tolerance':TRANSFER_GOAL_ORIENTATION_RAD for axis in 'xyz'})
    if damage=='different_target':goal['position_constraints'][0]['constraint_region']['primitive_poses'][0]['position']['x']+=.02
    elif damage=='different_start':new['request']['start_state']['joint_state']['position'][0]=.4
    elif damage=='different_payload':new['request']['payload']['id']='other'
    elif damage=='no_typed_refusal':old['errors']=['RPC timeout']
    elif damage=='sent':new['executed']=True
    elif damage=='different_scope':new['source_expected']['owner']='changed'
    elif damage=='looser_orientation':goal['orientation_constraints'][0]['absolute_x_axis_tolerance']=.08
    elif damage=='wrong_policy':report['nominal_transfer_goal_policy']='unknown'
    assert valid_nominal_transfer_fallback(report,[old,new]) is (damage is None)
