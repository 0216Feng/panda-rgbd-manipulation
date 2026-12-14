"""One historical IK initial guess for a controlled grip comparison."""
from copy import deepcopy
from hashlib import sha256
from math import dist, isfinite
from pathlib import Path
import re

from .attachment_calibration import rotation_distance
from .execution_scene_readback import _pose
from .grasp_ik_prior import envelope
from .preclose_approach import ARM, FINGERS

POLICY = 'bounded_grip_comparison_seed_v1'
MAX_TRANSLATION_M = .002
MAX_ROTATION_RAD = .01
FIELD = 'grip_compare_prior_id'


def model_identity(package_root):
    base = Path(package_root) / 'urdf'
    return sha256((base/'panda_balanced.urdf.xacro').read_bytes()
                  + b'\0' + (base/'panda_gz.urdf.xacro').read_bytes()).hexdigest()


def _hash(value, digits=64):
    return isinstance(value,str) and re.fullmatch(f'[0-9a-f]{{{digits}}}',value) is not None


def validate(value, *, model=None, world=None):
    from .pick_plan_pipeline import PANDA_JOINT_LIMITS
    from .shared_grasp_candidates import object_frame_candidates
    if (not isinstance(value,dict) or set(value)!={'prior_id','body'}
            or not isinstance(value['body'],dict) or value!=envelope(value['body'])):
        raise ValueError('grip comparison seed envelope differs')
    body=value['body']
    if (set(body)!={'policy','model_sha256','world_sha256','candidate_id','grasp_pose','arm','origin'}
            or body['policy']!=POLICY or not _hash(body['model_sha256']) or not _hash(body['world_sha256'])
            or model is not None and body['model_sha256']!=model
            or world is not None and body['world_sha256']!=world
            or body['candidate_id'] not in {row[0] for row in object_frame_candidates() if abs(row[2])==20.}):
        raise ValueError('grip comparison seed model, world or candidate differs')
    _pose(body['grasp_pose'])
    positions=body['arm']
    if (body['grasp_pose']['frame_id']!='panda_link0' or not isinstance(positions,list) or len(positions)!=7
            or any(type(q) not in (int,float) or not isfinite(q) or not PANDA_JOINT_LIMITS[n][0]<=q<=PANDA_JOINT_LIMITS[n][1]
                   for n,q in zip(ARM,positions))):
        raise ValueError('grip comparison seed has invalid base pose or bounded arm joints')
    origin=body['origin']
    if (set(origin)!={'source_commit','result_sha256','reverse_sequence','transfer_sequence'}
            or not _hash(origin['source_commit'],40) or not _hash(origin['result_sha256'])
            or type(origin['reverse_sequence']) is not int or type(origin['transfer_sequence']) is not int
            or not 0<origin['reverse_sequence']<origin['transfer_sequence']):
        raise ValueError('grip comparison seed origin is not traceable')
    return deepcopy(value)


def choose(prior, candidate):
    body=validate(prior)['body']
    a,b=body['grasp_pose'],candidate['grasp_pose']
    _pose(b)
    if (body['candidate_id']!=candidate['candidate_id'] or a['frame_id']!=b['frame_id']
            or dist([a['position'][k] for k in 'xyz'],[b['position'][k] for k in 'xyz'])>MAX_TRANSLATION_M
            or rotation_distance(a,b)>MAX_ROTATION_RAD):
        raise ValueError('grip comparison seed is outside its candidate pose envelope')
    return body['arm'][:]


def from_task(task, *, model, world, source_commit, result_sha256):
    from .calibrated_suffix import verified
    from .grasp_selection_bias import complete_suffix
    from .low_attitude_transfer import checked
    events=task['private_prediction_events']
    selected=task['selected_grasp_candidate_id']
    audit,=[a for a in task['open_reverse_branch_audits'] if a['candidate_id']==selected and a['success'] is True]
    nominal,=[r for r in task['grasp_candidate_prevalidation_results'] if r['candidate_id']==selected]
    held=task['calibrated_suffix_audit']
    if (task['finger_contact_profile']!='flat_pad_v1' or task['enable_low_attitude_transfer'] is not True
            or not complete_suffix(nominal,events) or not verified(held,events)
            or not checked(held['checks'][0],events)
            or not any(e['phase']=='ATTACHED_TRANSFER' and e['controller_commanded'] and e['executed']
                       for e in task['arm_timing_events'])):
        raise ValueError('prior source did not complete a guarded physical transfer')
    attempt=audit['attempts'][audit['selected_seed_index']]
    reverse=attempt['reverse']
    event=events[reverse['private_prediction_sequence']-1]
    start=event['request']['start_state']
    joint=start['joint_state']
    q=dict(zip(joint['name'],joint['position']))
    arm=[q[n] for n in ARM]
    if (reverse['success'] is not True or reverse['joint_names']!=list(ARM) or reverse['joint_positions'][0]!=arm
            or event['phase']!='READY_WORLD' or event['mode']!=1 or event['executed'] is not False
            or event['errors'] or start['attached_collision_objects'] or any(q[n]!=.035 for n in FINGERS)):
        raise ValueError('prior source lacks a checked planned-open reverse start')
    return validate(envelope(dict(policy=POLICY,model_sha256=model,world_sha256=world,candidate_id=selected,
        grasp_pose=audit['candidate']['grasp_pose'],arm=arm,origin=dict(source_commit=source_commit,
            result_sha256=result_sha256,reverse_sequence=event['sequence'],
            transfer_sequence=held['checks'][0]['private_prediction_sequence']))))


def readback_errors(task):
    try:
        prior=task.get('grip_compare_ik_prior')
        audits=task.get('open_reverse_branch_audits',[])
        uses=[(a,s) for a in audits for s in a['attempts'] if FIELD in s]
        if prior is None:
            if uses:raise ValueError('unrequested grip comparison seed')
            return []
        validate(prior)
        if task.get('enable_low_attitude_transfer') is not True or task.get('finger_contact_profile')!='flat_pad_v1':
            raise ValueError('grip comparison seed requires the low-attitude flat-pad route')
        if len(uses)>1:
            raise ValueError('grip comparison seed was applied more than once')
        for audit,attempt in uses:
            expected=choose(prior,audit['candidate'])
            seq=attempt['ik']['private_prediction_sequence']
            events=task['private_prediction_events']
            if type(seq) is not int or not 1<=seq<=len(events):
                raise ValueError('grip comparison seed query is missing')
            event=events[seq-1]
            start=event['request']['start_state']
            joint=start['joint_state']
            q=dict(zip(joint['name'],joint['position']))
            if (attempt[FIELD]!=prior['prior_id'] or attempt['seed_index']!=0 or event['sequence']!=seq
                    or event['mode']!=0 or event['phase']!='READY_WORLD' or event['executed'] is not False
                    or event['source_phase']!='APPROACH_WORLD' or start['attached_collision_objects']
                    or set(q)!=set(ARM+FINGERS) or [q[n] for n in ARM]!=expected
                    or any(q[n]!=.035 for n in FINGERS)):
                raise ValueError('grip comparison seed was not a request-local planned-open initial guess')
        moving=task.get('gripper_command_history') or any(
            e.get('controller_commanded') for e in task.get('arm_timing_events',[]))
        if moving and (len(uses)!=1 or uses[0][0]['success'] is not True
                       or uses[0][0]['selected_seed_index']!=0
                       or task['selected_grasp_candidate_id']!=prior['body']['candidate_id']):
            raise ValueError('motion did not follow the live-checked seeded candidate')
        audit=task.get('calibrated_suffix_audit') or {}
        from .calibrated_suffix import STEP
        transfers=[e for e in task.get('arm_timing_events',[])
                   if e['phase']=='ATTACHED_TRANSFER' and e['step']==STEP and e.get('controller_commanded')]
        if transfers:
            from .grasp_ik_prior import canonical
            transfer,=transfers
            command=audit['grip_compare_prepared_command']
            points=command['joint_trajectory']['points']
            if (not 2<=len(points)<=4096 or command['joint_trajectory']['joint_names']!=list(ARM)
                    or sha256(canonical(command).encode()).hexdigest()!=transfer['execution_trajectory_sha256']):
                raise ValueError('captured comparison path differs from the admitted transfer command')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['grip comparison seed: '+str(error)]
