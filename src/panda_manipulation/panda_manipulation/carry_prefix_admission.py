"""Live, read-only admission for a frozen same-path carry comparison."""
from copy import deepcopy
from hashlib import sha256
import json
from math import dist,isfinite,radians
from pathlib import Path
import re

from .attachment_calibration import rotation_distance
from .execution_scene_readback import _acm_equal,_snapshot,snapshot_errors
from .loaded_transfer_orientation import TIGHT_Y_YAW_PROFILE
from .carry_time_law import ARM,build_pair,geometry_digest

POLICY='carry_prefix_live_admission_v1'
LIMITS=dict(arm_rad=.001,fingers_m=.0001,payload_translation_m=.002,payload_rotation_rad=radians(1.),
            feedback_age_s=.15,arm_velocity_rad_s=.02,finger_velocity_m_s=.002)
IDENTITY_KEYS=('world_sha256','robot_description_sha256','robot_description_semantic_sha256')
JOINTS=ARM+['panda_finger_joint1','panda_finger_joint2']


def digest(value):
    return sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def scene_geometry(scene):
    """Hash static collision geometry and robot collision modifiers, not display colors."""
    if scene['is_diff'] is not False or scene['robot_state']['is_diff'] is not False:
        raise ValueError('prefix admission requires a complete planning scene')
    def without_stamps(value):
        if isinstance(value,list):return [without_stamps(item) for item in value]
        if isinstance(value,dict):
            return {key:without_stamps(item) for key,item in value.items() if key!='stamp'}
        return value
    objects=[without_stamps(obj) for obj in scene['world']['collision_objects'] if obj['id']!='target_cube']
    if len({obj['id'] for obj in objects})!=len(objects):raise ValueError('static collision ids are duplicated')
    for obj in objects:
        if isinstance(obj['operation'],str) and len(obj['operation'])==1:obj['operation']=ord(obj['operation'])
    return digest(dict(robot_model_name=scene['robot_model_name'],
        world=sorted(objects,key=lambda obj:obj['id']),octomap=without_stamps(scene['world']['octomap']),
        transforms=sorted(without_stamps(scene['fixed_frame_transforms']),key=lambda row:(row['header']['frame_id'],row['child_frame_id'])),
        padding=sorted(scene['link_padding'],key=lambda row:row['link_name']),
        scale=sorted(scene['link_scale'],key=lambda row:row['link_name'])))


def require_hash(value):
    if not isinstance(value,str) or re.fullmatch('[0-9a-f]{64}',value) is None:
        raise ValueError('missing SHA-256 fixture binding')


def load_fixture(path,expected_sha):
    require_hash(expected_sha)
    with Path(path).open('rb') as stream:raw=stream.read(2_000_001)
    if len(raw)>2_000_000 or sha256(raw).hexdigest()!=expected_sha:
        raise ValueError('carry prefix fixture bytes differ or exceed capacity')
    value=json.loads(raw)
    if value['policy']!=POLICY or value['limits']!=LIMITS or value['controller_requested'] is not False:
        raise ValueError('unexpected carry prefix fixture contract')
    for key in (*IDENTITY_KEYS,'scene_geometry_sha256','geometry_sha256','retimed_trajectory_sha256',
                'reference_time_law_sha256','slower_time_law_sha256'):
        require_hash(value[key])
    if not isinstance(value['source_commit'],str) or re.fullmatch('[0-9a-f]{40}',value['source_commit']) is None:
        raise ValueError('invalid source commit binding')
    names=value['joint_names'];positions=value['joint_positions']
    if names!=JOINTS or len(positions)!=9 or any(type(p) not in (int,float) or not isfinite(p) for p in positions):
        raise ValueError('invalid frozen start joints')
    if not _snapshot(value['source_scope'])[0]:
        raise ValueError('frozen fixture lacks owned attached payload')
    from rosidl_runtime_py.convert import message_to_ordereddict
    from .loaded_transfer_orientation import constraint
    if value['path_constraints']!=message_to_ordereddict(constraint(value['pre_place'],TIGHT_Y_YAW_PROFILE)):
        raise ValueError('frozen prefix attitude constraints differ from the original strict profile')
    return value


def match(fixture,anchor,identity,candidate_id):
    feedback=anchor['feedback'];positions=feedback['positions'];velocities=feedback['velocities']
    if (feedback['joint_names']!=JOINTS or len(positions)!=9 or len(velocities)!=9
            or any(type(p) not in (int,float) or not isfinite(p) for p in positions+velocities)):
        raise ValueError('live arm or held hand feedback is invalid')
    start=fixture['joint_positions']
    if any(type(feedback[key]) not in (float,int) or not isfinite(feedback[key]) for key in ('header_age_s','receipt_age_s')):
        raise ValueError('live feedback clock is nonfinite')
    age=max(feedback['header_age_s'],feedback['receipt_age_s'])
    arm=max(abs(a-b) for a,b in zip(positions[:7],start[:7]))
    hand=max(abs(a-b) for a,b in zip(positions[7:],start[7:]))
    actual=_snapshot(anchor['source_expected']);expected=_snapshot(fixture['source_scope'])
    translation=dist(tuple(actual[3].position.as_dict().values()),tuple(expected[3].position.as_dict().values()))
    rotation=rotation_distance(actual[3].as_dict(),expected[3].as_dict())
    errors=[]
    if any(identity.get(key)!=fixture[key] for key in IDENTITY_KEYS):errors.append('world or robot model differs')
    if candidate_id!=fixture['candidate_id']:errors.append('grasp candidate differs')
    if (not all(0<=feedback[key]<=LIMITS['feedback_age_s'] for key in ('header_age_s','receipt_age_s'))
            or max(map(abs,velocities[:7]))>LIMITS['arm_velocity_rad_s']
            or max(map(abs,velocities[7:]))>LIMITS['finger_velocity_m_s']):
        errors.append('live feedback is stale or moving')
    if arm>LIMITS['arm_rad']:errors.append('measured arm differs from frozen start')
    if hand>LIMITS['fingers_m']:errors.append('measured fingers differ from frozen hold')
    if actual[:3]!=expected[:3] or not actual[0] or not _acm_equal(actual[4],expected[4]):
        errors.append('loaded owner, touch links or ACM differs')
    if translation>LIMITS['payload_translation_m'] or rotation>LIMITS['payload_rotation_rad']:
        errors.append('calibrated attachment differs from frozen start')
    return dict(arm_delta_rad=arm,finger_delta_m=hand,payload_translation_m=translation,
                payload_rotation_rad=rotation,maximum_feedback_age_s=age,errors=errors,passed=not errors)


def live_response_errors(fixture,request,response,source):
    from .command_clearance import metric_errors,response_report
    from .shared_arm_timing import response_timing_errors,trajectory_digest
    from .payload_contact_session import scene_snapshot
    errors=response_timing_errors(request,response)
    if errors:return errors
    if response.path_constraints_checked is not True:
        errors.append('frozen carry prefix attitude was not checked')
    errors+=snapshot_errors(source,scene_snapshot(response.source_scope))
    errors+=metric_errors(response_report(response),response.validated_samples)
    if trajectory_digest(response.trajectory)!=fixture['retimed_trajectory_sha256']:
        errors.append('live retimed prefix differs from frozen prefix')
    if geometry_digest(response.trajectory)!=fixture['geometry_sha256']:
        errors.append('live prefix geometry differs from frozen geometry')
    if errors:return errors
    ref,slow,_=build_pair(response.trajectory)
    if trajectory_digest(ref)!=fixture['reference_time_law_sha256'] or trajectory_digest(slow)!=fixture['slower_time_law_sha256']:
        errors.append('live timing pair differs from frozen time laws')
    return errors


def observe(operation,fixture):
    """Admit the frozen prefix; only an explicit role can request execution."""
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.set_message import set_message_fields
    from .command_clearance import response_report
    from .computation_budget import BudgetExceeded
    from .payload_contact_session import scene_snapshot
    from .private_loaded_reverse import verify_anchor
    from .shared_arm_timing import trajectory_digest

    node=operation.node
    record=dict(policy=POLICY,fixture_sha256=node.carry_prefix_fixture_sha256,source_commit=fixture['source_commit'],
                admitted=False,controller_requested=False,checks=[],reason=None)
    operation.audit['carry_prefix_admission']=record

    def finish(reason,admitted=False):
        if not node.active:return
        record.update(reason=reason,admitted=admitted)
        node.finish_failed('carry prefix admission only: '+reason)

    def state_check(rows=None):
        node.computation_budget.check()
        if node.private_loaded_execution is not operation:raise ValueError('prefix owner changed')
        current=verify_anchor(node,operation.anchor)
        identity={key:node.start_scene_admission[key] for key in IDENTITY_KEYS}
        candidate=node.candidate['candidate_id']
        check=match(fixture,current,identity,candidate)
        (record['checks'] if rows is None else rows).append(
            dict(anchor=deepcopy(current),identity=identity,candidate_id=candidate,metrics=check))
        if not check['passed']:raise ValueError('; '.join(check['errors']))
        return current

    try:
        if (operation.audit['stationary_hold']['outcome']!='SUCCESS' or node.loaded_transfer_tilt_profile!=TIGHT_Y_YAW_PROFILE
                or node.gripper_execution_policy!=fixture['gripper_execution_policy']):
            raise ValueError('stationary hold or original controller profile is missing')
        state_check()
        full=GetPlanningScene.Request(components=PlanningSceneComponents(components=1023))
        request=RetimeArmTrajectory.Request(arm_timing_policy='shared_arm_timing_v1',phase='ATTACHED_TRANSFER',
                                          command_clearance_policy='phase_world_clearance_v1')
        set_message_fields(request.trajectory,deepcopy(fixture['input_trajectory']))
        set_message_fields(request.path_constraints,deepcopy(fixture['path_constraints']))
        if not request.path_constraints.orientation_constraints:
            raise ValueError('frozen prefix attitude constraints are missing')
        record['input_trajectory_sha256']=trajectory_digest(request.trajectory)
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
        finish(str(error));return

    def check_scene(response):
        current=state_check()
        raw=message_to_ordereddict(response.scene)
        if scene_geometry(raw)!=fixture['scene_geometry_sha256']:
            raise ValueError('live full-scene static geometry differs')
        if snapshot_errors(current['source_expected'],scene_snapshot(response.scene)):
            raise ValueError('live full-scene owner differs')
        return current

    def after_response(response):
        if not node.active:return
        try:
            current=state_check()
            errors=live_response_errors(fixture,request,response,current['source_expected'])
            record['retime']=dict(valid=response.valid,samples=response.validated_samples,
                attitude_checked=response.path_constraints_checked,errors=errors,
                clearance=response_report(response),geometry_sha256=geometry_digest(response.trajectory) if response.valid else None,
                retimed_trajectory_sha256=trajectory_digest(response.trajectory) if response.valid else None)
            if errors:raise ValueError('; '.join(errors))
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            finish(str(error));return
        def final_scene(scene_response):
            if not node.active:return
            try:check_scene(scene_response)
            except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
                finish(str(error));return
            record['geometry_rechecked_after_retime']=True
            if getattr(node,'carry_prefix_execution_role','none')=='none':
                finish('admitted without dispatch',True)
            else:
                from .carry_prefix_execution import dispatch
                record.update(admitted=True,reason='admitted for guarded frozen carry')
                dispatch(operation,fixture,record,response.trajectory,state_check)
        node.call_place_precheck_service(node.precheck_scene_client,full,final_scene,finish,timeout_s=2.)

    def first_scene(response):
        if not node.active:return
        try:check_scene(response)
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            finish(str(error));return
        record['geometry_checked_before_retime']=True
        node.call_place_precheck_service(node.arm_retime_client,request,after_response,finish,timeout_s=7.)
    node.call_place_precheck_service(node.precheck_scene_client,full,first_scene,finish,timeout_s=2.)


def readback_errors(task,fixture,expected_sha):
    try:
        if task.get('carry_prefix_fixture_sha256')!=expected_sha:
            raise ValueError('live carry prefix fixture identity differs')
        audits=task.get('loaded_reverse_execution_audits',[])
        records=[audit['carry_prefix_admission'] for audit in audits if 'carry_prefix_admission' in audit]
        if len(records)>1 or task.get('final_state')=='SUCCESS':
            raise ValueError('prefix admission is not a repeat or physical task')
        if not records:return []
        record,=records
        from .carry_prefix_execution import ROLES
        can_request=task.get('carry_prefix_execution_role','none') in ROLES and record['admitted'] is True
        if (record['policy']!=POLICY or record['fixture_sha256']!=expected_sha
                or record['source_commit']!=fixture['source_commit'] or type(record['controller_requested']) is not bool
                or record['controller_requested'] and not can_request
                or not record['reason'] or type(record['admitted']) is not bool):
            raise ValueError('carry prefix admission scope differs')
        if any(row['step']=='ompl_to_pre_place' and row['controller_commanded'] for row in task.get('arm_timing_events',[])):
            raise ValueError('prefix admission dispatched transfer')
        for row in record['checks']:
            if row['metrics']!=match(fixture,row['anchor'],row['identity'],row['candidate_id']):
                raise ValueError('live carry prefix metrics do not replay')
        if record['admitted']:
            from .command_clearance import metric_errors
            proof=record['retime']
            if (len(record['checks'])!=4 or not all(row['metrics']['passed'] for row in record['checks'])
                    or not record['geometry_checked_before_retime'] or not record['geometry_rechecked_after_retime']
                    or proof['valid'] is not True or proof['attitude_checked'] is not True or proof['errors']
                    or proof['geometry_sha256']!=fixture['geometry_sha256']
                    or proof['retimed_trajectory_sha256']!=fixture['retimed_trajectory_sha256']
                    or metric_errors(proof['clearance'],proof['samples'])):
                raise ValueError('admitted prefix lacks live scene and trajectory checks')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['carry prefix admission evidence: '+str(error)]
