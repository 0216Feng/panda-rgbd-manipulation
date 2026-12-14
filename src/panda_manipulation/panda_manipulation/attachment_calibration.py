"""Owned attachment calibration with explicit simulator measurement provenance."""
from copy import deepcopy
from math import acos, dist, isfinite, radians
import time

from .execution_scene_readback import _pose, snapshot_errors
from .shared_hand_execution import ARM_JOINTS, JOINTS, measured_feedback
from .shared_payload_contact import phase_errors
from .geometry import pose_from_dict,PoseSpec,Vector3,Quaternion,relative_pose,quaternion_multiply

POLICY='python_owned_attachment_calibration_v1'
FULL_POSE_POLICY='python_owned_attachment_pose_calibration_v2'
MAXIMUM_ROTATION_DELTA_RAD=radians(30.)
MAXIMUM_OBSERVATION_ROTATION_RAD=radians(1.)


def rotation_distance(first,second):
    a=_pose(first).orientation.normalized();b=_pose(second).orientation.normalized()
    dot=abs(sum(getattr(a,key)*getattr(b,key) for key in ('x','y','z','w')))
    return 2.*acos(min(1.,max(0.,dot)))


def measured_object_pose(nominal_object,initial_world,current_world,world_from_base):
    """Project a measured simulator pose change onto the initial base-frame prior."""
    for value in (nominal_object,initial_world,current_world,world_from_base):_pose(value)
    if nominal_object.get('frame_id')!='panda_link0' or any(
            value.get('frame_id')!='world' for value in (initial_world,current_world,world_from_base)):
        raise ValueError('measured object pose requires world inputs and panda_link0 prior')
    nominal=pose_from_dict(nominal_object);base=pose_from_dict(world_from_base)
    initial=relative_pose(base,pose_from_dict(initial_world),nominal.frame_id)
    current=relative_pose(base,pose_from_dict(current_world),nominal.frame_id)
    previous=initial.orientation.normalized()
    delta_rotation=quaternion_multiply(current.orientation,Quaternion(-previous.x,-previous.y,-previous.z,previous.w))
    position=Vector3(*(p+actual-old for p,actual,old in zip(xyz(nominal_object),xyz(current.as_dict()),xyz(initial.as_dict()))))
    orientation=quaternion_multiply(delta_rotation,nominal.orientation).normalized()
    return PoseSpec(nominal.frame_id,position,orientation).as_dict()


def number(value):
    if type(value) not in (int,float) or not isfinite(value):
        raise ValueError('calibration numeric evidence is nonfinite')
    return value


def xyz(value):
    _pose(value)
    return tuple(value['position'][axis] for axis in ('x','y','z'))


class CalibrationReferenceStale(ValueError):
    def __init__(self, age_s):
        self.age_s = age_s
        super().__init__('calibration reference is missing, stale or not world-frame')


def reference(sample, captured_at):
    captured_at=number(captured_at)
    age=captured_at-number(sample['received_monotonic_s'])
    if (type(sample['sequence']) is not int or sample['sequence']<1 or sample['pose']['frame_id']!='world'
            or not 0<=age):
        raise ValueError('calibration reference is missing, stale or not world-frame')
    xyz(sample['pose'])
    if age>.15:
        raise CalibrationReferenceStale(age)
    return dict(sample=deepcopy(sample),captured_monotonic_s=captured_at)


def observation_errors(value):
    try:
        now=number(value['observed_monotonic_s']);sample=value['sample'];feedback=value['feedback']
        reference(sample,now)
        if (feedback['joint_names']!=ARM_JOINTS+JOINTS or len(feedback['positions'])!=9 or len(feedback['velocities'])!=9
                or any(abs(number(v))>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
                or any(not 0<=number(feedback[k])<=.15 for k in ('header_age_s','receipt_age_s'))
                or any(abs(number(v)-.024)>.004 for v in feedback['positions'][7:])):
            raise ValueError('calibration needs complete fresh stationary held-state feedback')
        for value_ in feedback['positions']:number(value_)
        if (type(feedback['stamp_ns']) is not int or feedback['stamp_ns']<=0
                or abs((value['ros_now_ns']-feedback['stamp_ns'])*1e-9-feedback['header_age_s'])>1e-9
                or abs(now-number(value['joint_received_monotonic_s'])-feedback['receipt_age_s'])>1e-9):
            raise ValueError('calibration joint ages do not bind original header/receipt stamps')
        if value.get('sampling_policy') in ('shared_measured_fk_sampling_v1','shared_measured_fk_sampling_v2'):
            checker=globals().get('_fk_sampling_checker')
            if checker is None:
                from .measured_fk_sampling import proof_errors as checker
            errors=checker(value['fk_sampling'],feedback,value['hand_pose'])
            if (errors or value['observed_monotonic_s']!=value['fk_sampling']['completed_monotonic_s']
                    or value['ros_now_ns']!=value['fk_sampling']['ros_now_ns']
                    or value['hand_frame']!='panda_hand'):
                raise ValueError('shared FK observation/source clocks differ: '+str(errors))
        elif value.get('sampling_policy','legacy_tf')!='legacy_tf':
            raise ValueError('unknown calibration sampling policy')
        elif (type(value['ros_now_ns']) is not int or type(value['tf_stamp_ns']) is not int
                or value['tf_stamp_ns']<=0 or not 0<=value['ros_now_ns']-value['tf_stamp_ns']<=150000000
                or value['tf_request']!='latest_stationary' or value['hand_frame']!='panda_hand'
                or value['hand_pose']['frame_id'] not in ('world','panda_link0')):
            raise ValueError('calibration TF stamp/frame/freshness differs')
        xyz(value['hand_pose'])
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['attachment observation: '+str(error)]


def proposal(nominal_object, nominal_local, frozen_reference, observed, probe, *, policy=POLICY):
    errors=observation_errors(observed)
    if errors:raise ValueError('; '.join(errors))
    if policy not in (POLICY,FULL_POSE_POLICY):raise ValueError('unknown attachment calibration policy')
    if policy==FULL_POSE_POLICY and (observed.get('sampling_policy')!='shared_measured_fk_sampling_v2'
            or nominal_object['frame_id']!='panda_link0'):
        raise ValueError('full pose calibration requires shared measured FK in panda_link0')
    reference(frozen_reference['sample'],frozen_reference['captured_monotonic_s'])
    sample=observed['sample'];initial=frozen_reference['sample']
    if (sample['sequence']<=initial['sequence'] or sample['received_monotonic_s']<=initial['received_monotonic_s']
            or nominal_object['frame_id']!=observed['hand_pose']['frame_id'] or nominal_local['frame_id']!='panda_hand'):
        raise ValueError('calibration reference order or object/hand frame differs')
    if (number(probe['minimum_lift_m'])<.015 or number(probe['current_z'])-number(probe['initial_z'])<probe['minimum_lift_m']
            or abs(number(probe['delta_m'])-(probe['current_z']-probe['initial_z']))>1e-9
            or abs(probe['current_z']-sample['pose']['position']['z'])>.002):
        raise ValueError('calibration lacks an actual successful lift probe')
    nominal=pose_from_dict(nominal_object)
    initial_position,current_position=xyz(initial['pose']),xyz(sample['pose'])
    if observed.get('sampling_policy')=='shared_measured_fk_sampling_v2':
        project=globals().get('_fk_base_projector')
        if project is None:
            from .measured_fk_sampling import base_positions as project
        initial_position,current_position=project(observed['fk_sampling'],initial['pose'],sample['pose'])
    measured_position=tuple(p+actual-old for p,actual,old in zip(
        xyz(nominal_object),current_position,initial_position))
    if policy==FULL_POSE_POLICY:
        measured_object=pose_from_dict(measured_object_pose(nominal_object,initial['pose'],sample['pose'],
            observed['fk_sampling']['response_poses'][1]))
    else:
        measured_object=PoseSpec(nominal.frame_id,Vector3(*measured_position),nominal.orientation)
    measured=relative_pose(pose_from_dict(observed['hand_pose']),measured_object,'panda_hand').as_dict()
    delta=dist(xyz(nominal_local),xyz(measured))
    if delta>.02:raise ValueError('calibration correction exceeds 20 mm admission envelope')
    result=dict(policy=policy,source='simulator_translation_plus_nominal_orientation_prior',visual_6d_pose=False,
        nominal_object_pose=deepcopy(nominal_object),nominal_object_in_hand_pose=deepcopy(nominal_local),
        measured_object_in_hand_pose=measured,reference=deepcopy(frozen_reference),
        observation=deepcopy(observed),probe=deepcopy(probe),translation_delta_m=delta,
        maximum_translation_delta_m=.02)
    if policy==FULL_POSE_POLICY:
        angle=rotation_distance(nominal_object,measured_object.as_dict())
        if angle>MAXIMUM_ROTATION_DELTA_RAD:
            raise ValueError('calibration rotation exceeds 30 degree admission envelope')
        result.update(source='simulator_pose_delta_plus_initial_orientation_prior',
            orientation_delta_rad=angle,maximum_orientation_delta_rad=MAXIMUM_ROTATION_DELTA_RAD,
            maximum_observation_rotation_rad=MAXIMUM_OBSERVATION_ROTATION_RAD)
    return result


def proposal_errors(value):
    try:
        expected=proposal(value['nominal_object_pose'],value['nominal_object_in_hand_pose'],
            value['reference'],value['observation'],value['probe'],policy=value['policy'])
        if (value['policy'] not in (POLICY,FULL_POSE_POLICY) or value['source']!=expected['source'] or value['visual_6d_pose'] is not False
                or value['maximum_translation_delta_m']!=.02
                or abs(number(value['translation_delta_m'])-expected['translation_delta_m'])>1e-9
                or dist(xyz(value['measured_object_in_hand_pose']),xyz(expected['measured_object_in_hand_pose']))>1e-9):
            raise ValueError('calibration proposal/source/translation does not replay')
        a=value['measured_object_in_hand_pose']['orientation'];b=expected['measured_object_in_hand_pose']['orientation']
        if min(sum((number(a[k])-sign*number(b[k]))**2 for k in ('x','y','z','w')) for sign in (-1,1))>1e-16:
            raise ValueError('calibration orientation prior does not replay')
        if value['policy']==FULL_POSE_POLICY and any(abs(number(value[key])-expected[key])>1e-9 for key in (
                'orientation_delta_rad','maximum_orientation_delta_rad','maximum_observation_rotation_rad')):
            raise ValueError('full pose calibration rotation evidence differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['attachment proposal: '+str(error)]


def unchanged_errors(value, observed):
    errors=observation_errors(observed)
    if errors:return errors
    try:
        original=value['observation']
        if observed['observed_monotonic_s']<original['observed_monotonic_s']:
            raise ValueError('calibration observation time moved backwards')
        if (observed['sample']['sequence']<original['sample']['sequence'] or
                observed['sample']['received_monotonic_s']<original['sample']['received_monotonic_s']):
            raise ValueError('calibration pose receipt sequence moved backwards')
        if any(abs(number(a)-number(b))>(.001 if i<7 else .0001) for i,(a,b) in
               enumerate(zip(original['feedback']['positions'],observed['feedback']['positions']))):
            raise ValueError('robot changed during calibration transaction')
        if dist(xyz(original['sample']['pose']),xyz(observed['sample']['pose']))>.002:
            raise ValueError('payload drifted during calibration transaction')
        if value['policy']==FULL_POSE_POLICY and rotation_distance(
                original['sample']['pose'],observed['sample']['pose'])>MAXIMUM_OBSERVATION_ROTATION_RAD:
            raise ValueError('payload rotated during calibration transaction')
        if (observed['hand_pose']['frame_id']!=original['hand_pose']['frame_id']
                or dist(xyz(original['hand_pose']),xyz(observed['hand_pose']))>.002):
            raise ValueError('hand TF changed during calibration transaction')
        a=_pose(original['hand_pose']).orientation.normalized()
        b=_pose(observed['hand_pose']).orientation.normalized()
        if min(sum((getattr(a,k)-sign*getattr(b,k))**2 for k in ('x','y','z','w')) for sign in (-1,1))>0.000025:
            raise ValueError('hand TF orientation changed during calibration transaction')
        return []
    except (ValueError,KeyError,TypeError,IndexError,OverflowError) as error:
        return ['attachment observation stability: '+str(error)]


def scene_with_pose(before, pose):
    if pose['frame_id']!='panda_hand':raise ValueError('calibrated attachment must be in panda_hand')
    xyz(pose)
    result=deepcopy(before)
    obj=result['robot_state']['attached_collision_objects'][0]['object']
    obj['pose']=dict(position=deepcopy(pose['position']),orientation=deepcopy(pose['orientation']))
    obj['primitive_poses']=[dict(position=dict(x=0.,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.))]
    return result


def calibrated_scene(before, value):
    errors=proposal_errors(value)+phase_errors(before,'ATTACHED_LIFT')
    if errors:raise ValueError('; '.join(errors))
    if snapshot_errors(scene_with_pose(before,value['nominal_object_in_hand_pose']),before):
        raise ValueError('calibration nominal pose differs from the phase-owned attachment')
    result=scene_with_pose(before,value['measured_object_in_hand_pose'])
    if phase_errors(result,'ATTACHED_LIFT'):raise ValueError('calibration changed contact policy')
    return result


def event_errors(event, previous=None):
    try:
        value=event['calibration']
        expected=calibrated_scene(event['before'],value)
        errors=snapshot_errors(expected,event['expected'])+snapshot_errors(expected,event['observed'])
        errors+=unchanged_errors(value,event['calibration_before'])+unchanged_errors(value,event['calibration_after'])
        if previous is not None:errors+=snapshot_errors(previous,event['before'])
        if (event['phase']!='ATTACHED_LIFT' or event['apply_acknowledged'] is not True or event['errors']
                or not 0<=number(event['elapsed_s'])<=6.15):
            errors.append('calibration transaction acknowledgement/budget/phase differs')
        started=number(event['started_monotonic_s']);finished=number(event['completed_monotonic_s'])
        before=number(event['calibration_before']['observed_monotonic_s'])
        after=number(event['calibration_after']['observed_monotonic_s'])
        if (not started<=before<=after<=finished or finished-after>.15
                or abs(finished-started-event['elapsed_s'])>1e-9):
            errors.append('calibration observation window/wall-clock budget does not replay')
        return errors
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['attachment transaction: '+str(error)]


def observe(node, frame, complete, failed):
    """Freshness alignment waits on a timer, never blocking the clock callbacks."""
    if getattr(node,'calibration_sampling_policy','none')=='shared_measured_fk_sampling_v2':
        from .measured_fk_sampling import observe_fk
        return observe_fk(node,frame,complete,failed)
    from rclpy.time import Time
    from rclpy.clock import Clock,ClockType
    from tf2_ros import TransformException
    began=time.monotonic();timer=[None];done=[False]
    def stop():
        done[0]=True
        if timer[0] is not None:
            timer[0].cancel()
            destroy=getattr(node,'destroy_timer',None)
            if callable(destroy):destroy(timer[0])
            timer[0]=None
    def attempt():
        if done[0]:return
        if not node.active:stop();return
        try:
            samples=node.payload_recovery_measurements.samples
            if not samples:raise ValueError('physical position sample missing')
            transform=node.tf_buffer.lookup_transform(frame,'panda_hand',Time())
            now_ns=node.get_clock().now().nanoseconds;steady=time.monotonic()
            feedback=measured_feedback(node.latest_joint_state,now_ns*1e-9,
                steady-node.latest_joint_state_received_monotonic_s)
            value=dict(observed_monotonic_s=steady,sample=deepcopy(samples[-1]),feedback=feedback,
                joint_received_monotonic_s=node.latest_joint_state_received_monotonic_s,
                ros_now_ns=now_ns,tf_stamp_ns=transform.header.stamp.sec*1000000000+transform.header.stamp.nanosec,
                tf_request='latest_stationary',hand_frame='panda_hand',
                hand_pose=dict(frame_id=frame,position={k:float(getattr(transform.transform.translation,k)) for k in ('x','y','z')},
                    orientation={k:float(getattr(transform.transform.rotation,k)) for k in ('x','y','z','w')}))
            errors=observation_errors(value)
            if errors:raise ValueError('; '.join(errors))
            if steady-began>.15:raise ValueError('calibration snapshot admission exceeded 150 ms')
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,TransformException) as error:
            if time.monotonic()-began>=.15:stop();failed(str(error))
            elif timer[0] is None:
                timer[0]=node.create_timer(.005,attempt,clock=Clock(clock_type=ClockType.STEADY_TIME))
            return
        stop();complete(value)
    attempt()
