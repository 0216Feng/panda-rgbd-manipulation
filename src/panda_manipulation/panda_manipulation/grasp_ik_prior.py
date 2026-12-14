"""A historical kinematic initial guess, never feedback or an executable state."""
from copy import deepcopy
from hashlib import sha256
import json
from math import dist,isfinite
import re

from .attachment_calibration import rotation_distance
from .execution_scene_readback import _pose
from .upright_grasp import classify

POLICY='bounded_upright_ik_prior_v1'
ARM=[f'panda_joint{i}' for i in range(1,8)]
SPEC=dict(policy=POLICY,seed_slot=1,maximum_seeds=3,maximum_pose_translation_m=.01,
    maximum_pose_rotation_rad=.01,historical_feedback=False,prior_state_executed=False,
    fresh_ik_required=True,whole_forward_loaded_checks_required=True)
REQUIRED=dict(open_reverse_branch_policy='planned_open_reverse_seed_v1',loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',
    owned_attachment_calibration_policy='python_owned_attachment_pose_calibration_v2',numeric_limits_policy='shared_planning_numeric_limits_v1',
    computation_budget_policy='shared_task_computation_budget_v1',arm_action_deadline_policy='owned_arm_action_deadlines_v1',
    payload_contact_policy='shared_payload_contacts_v1',task_geometry_policy='shared_nominal_geometry_v1',
    start_scene_admission_policy='shared_start_scene_admission_v1',endpoint_survey_policy='none',post_lift_refresh_policy='none')


def admission_errors(config):
    errors=[f'IK prior guarded configuration differs: {name}' for name,value in REQUIRED.items() if config.get(name)!=value]
    if config.get('upright_grasp_policy') not in ('gravity_box_face_seed_first_v2','gravity_box_face_seed_first_yaw90_v3'):
        errors.append('IK prior requires screened seed-first upright execution')
    return errors


def canonical(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)


def envelope(body):
    return dict(prior_id=sha256(canonical(body).encode()).hexdigest(),body=deepcopy(body))


def validate(value,*,model_sha256=None):
    from .pick_plan_pipeline import PANDA_JOINT_LIMITS
    if (not isinstance(value,dict) or set(value)!={'prior_id','body'} or not isinstance(value['body'],dict)
            or value!=envelope(value['body'])):raise ValueError('IK prior envelope differs')
    body=value['body']
    if (set(body)!={'policy','spec','model_sha256','joint_names','positions','candidate','origin'}
            or body['policy']!=POLICY or body['spec']!=SPEC or body['joint_names']!=ARM
            or not isinstance(body['model_sha256'],str) or not re.fullmatch('[0-9a-f]{64}',body['model_sha256'])
            or model_sha256 is not None and body['model_sha256']!=model_sha256):
        raise ValueError('IK prior model/contract differs')
    positions=body['positions']
    if (not isinstance(positions,list) or len(positions)!=7
            or any(type(p) not in (int,float) or not isfinite(p) or not PANDA_JOINT_LIMITS[name][0]<=p<=PANDA_JOINT_LIMITS[name][1]
                for name,p in zip(ARM,positions))):raise ValueError('IK prior requires seven finite bounded arm joints')
    candidate=body['candidate'];_pose(candidate['grasp_pose']);_pose(candidate['object_pose'])
    if not classify(candidate)['admitted']:raise ValueError('IK prior requires an upright box-face candidate')
    origin=body['origin']
    if (set(origin)!={'source_commit','task_sha256','ik_sequence','reverse_sequence','original_task_state'}
            or not isinstance(origin['source_commit'],str) or not re.fullmatch('[0-9a-f]{40}',origin['source_commit'])
            or not isinstance(origin['task_sha256'],str) or not re.fullmatch('[0-9a-f]{64}',origin['task_sha256'])
            or type(origin['ik_sequence']) is not int or type(origin['reverse_sequence']) is not int
            or not 0<origin['ik_sequence']<origin['reverse_sequence']
            or origin['original_task_state'] not in ('SUCCESS','FAILED')):
        raise ValueError('IK prior origin reference malformed')
    return deepcopy(value)


def choose(value,candidate):
    body=validate(value)['body'];old=body['candidate']
    if (not classify(candidate)['admitted'] or candidate['candidate_id']!=old['candidate_id']
            or dist([candidate['grasp_pose']['position'][k] for k in 'xyz'],
                    [old['grasp_pose']['position'][k] for k in 'xyz'])>SPEC['maximum_pose_translation_m']
            or rotation_distance(candidate['grasp_pose'],old['grasp_pose'])>SPEC['maximum_pose_rotation_rad']):return None
    return body['positions'][:]


def from_task(task,*,model_sha256,source_commit,task_sha256,audit_index=0,attempt_index=1):
    audit=task['open_reverse_branch_audits'][audit_index];attempt=audit['attempts'][attempt_index]
    candidate=deepcopy(audit['candidate']);ik=attempt['ik']['private_prediction_sequence'];reverse=attempt['reverse']['private_prediction_sequence']
    if not classify(candidate)['admitted'] or attempt['reverse'].get('success') is not True:
        raise ValueError('IK prior origin lacks an accepted upright reverse path')
    for sequence,mode in ((ik,0),(reverse,1)):
        event=task['private_prediction_events'][sequence-1]
        target=candidate['grasp_pose' if mode==0 else 'pre_grasp_pose']
        if (event['sequence']!=sequence or event['mode']!=mode or event['request']['mode']!=mode
                or event['phase']!='READY_WORLD' or event['request']['phase']!='READY_WORLD'
                or event['executed'] is not False or event['errors'] or event['source_validation_errors']
                or event['diagnostic_validation_errors'] or event['goal_clearance_validation_errors']
                or event['source_acquisition_report']['valid'] is not True
                or event['request']['header']['frame_id']!=target['frame_id']
                or event['request']['waypoints']!=[dict(position=target['position'],orientation=target['orientation'])]):
            raise ValueError('IK prior origin private IK/reverse evidence failed')
    state=task['private_prediction_events'][reverse-1]['request']['start_state']
    names=state['joint_state']['name'];positions=state['joint_state']['position']
    if (len(names)!=len(positions) or len(set(names))!=len(names) or set(names)!=set(ARM+['panda_finger_joint1','panda_finger_joint2'])
            or state['attached_collision_objects']):raise ValueError('IK prior origin is not a complete empty-hand state')
    values=dict(zip(names,positions))
    if any(values[name]!=.035 for name in ('panda_finger_joint1','panda_finger_joint2')):
        raise ValueError('IK prior origin fingers are not planned open')
    path=attempt['reverse']
    if (path['fraction']!=1. or path['joint_names']!=ARM or not path['joint_positions']
            or path['joint_positions'][0]!=[values[name] for name in ARM]):
        raise ValueError('IK prior origin state is not the accepted reverse-path start')
    result=envelope(dict(policy=POLICY,spec=deepcopy(SPEC),model_sha256=model_sha256,joint_names=ARM[:],
        positions=[values[name] for name in ARM],candidate=candidate,origin=dict(source_commit=source_commit,
            task_sha256=task_sha256,ik_sequence=ik,reverse_sequence=reverse,original_task_state=task['final_state'])))
    return validate(result,model_sha256=model_sha256)


def readback_errors(task):
    try:
        value=task.get('upright_ik_prior');audits=task.get('open_reverse_branch_audits',[])
        if value is None:
            if any(audit.get('ik_prior_id') is not None or any(attempt.get('ik_seed_origin')==POLICY
                    or attempt.get('ik_seed_prior_id') is not None for attempt in audit.get('attempts',[])) for audit in audits):
                raise ValueError('unrequested IK prior use')
            return []
        validate(value);used=0
        if admission_errors(task):raise ValueError('; '.join(admission_errors(task)))
        for audit in audits:
            if audit.get('ik_prior_id')!=value['prior_id'] or audit.get('entry')!='screened_seed_first':
                raise ValueError('IK prior audit identity/entry differs')
            for attempt in audit['attempts']:
                expected=choose(value,audit['candidate'])
                use_expected=attempt['seed_index']==SPEC['seed_slot'] and expected is not None
                if not use_expected:
                    if attempt.get('ik_seed_origin') is not None or attempt.get('ik_seed_prior_id') is not None:
                        raise ValueError('IK prior used outside its slot/pose domain')
                    continue
                if attempt.get('ik_seed_origin')!=POLICY:raise ValueError('requested IK prior use is missing or mislabelled')
                sequence=attempt['ik']['private_prediction_sequence']
                if type(sequence) is not int or not 1<=sequence<=len(task['private_prediction_events']):
                    raise ValueError('IK prior query sequence differs')
                event=task['private_prediction_events'][sequence-1]
                state=event['request']['start_state'];joints=state['joint_state'];positions=dict(zip(joints['name'],joints['position']))
                if (event['sequence']!=sequence or event['mode']!=0 or event['request']['mode']!=0
                        or event['phase']!=event['request']['phase'] or event['phase']!='READY_WORLD'
                        or event['source_phase']!=event['request']['source_phase']
                        or event['source_phase'] not in ('READY_WORLD','APPROACH_WORLD')
                        or event['source_phase']=='APPROACH_WORLD' and audit.get('prefix_queued') is not True
                        or event['source_validation_errors']
                        or event['executed'] is not False or len(joints['name'])!=9 or len(joints['position'])!=9
                        or len(positions)!=9 or set(positions)!=set(ARM+['panda_finger_joint1','panda_finger_joint2'])
                        or state['attached_collision_objects'] or [positions[name] for name in ARM]!=expected
                        or any(positions[name]!=.035 for name in ('panda_finger_joint1','panda_finger_joint2'))
                        or attempt.get('ik_seed_prior_id')!=value['prior_id']):raise ValueError('IK prior actual query differs')
                used+=1
        if used>1:raise ValueError('IK prior applied more than once')
        return []
    except (ValueError,TypeError,KeyError,IndexError,AttributeError,OverflowError) as error:
        return ['bounded IK prior evidence: '+str(error)]
