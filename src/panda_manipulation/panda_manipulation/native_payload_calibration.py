"""Replay actual native attachment calibration and its audited replacement suffix."""
from math import dist, isfinite, radians
from copy import deepcopy
import yaml

from .execution_scene_readback import _snapshot, _acm_equal, _pose, snapshot_errors
from .shared_payload_contact import phase_errors
from .pick_plan_pipeline import calibrated_object_in_hand_pose

POLICY = 'native_measured_attachment_suffix_v1'
FULL_POSE_POLICY = 'native_measured_attachment_pose_suffix_v2'
MOTIONS = ['lift object', 'move to place', 'lower object', 'release gripper', 'retreat', 'return home']


def _xyz(pose):
    return tuple(pose['position'][axis] for axis in ('x', 'y', 'z'))


def _held_feedback(feedback):
    names = [f'panda_joint{i}' for i in range(1,8)]+['panda_finger_joint1','panda_finger_joint2']
    if (feedback['joint_names'] != names or len(feedback['positions']) != 9 or len(feedback['velocities']) != 9
            or any(type(v) not in (int,float) or not isfinite(v) for v in feedback['positions']+feedback['velocities'])
            or any(abs(v) > (.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
            or any(abs(value-.024)>.004 for value in feedback['positions'][7:])
            or any(type(feedback[k]) not in (int,float) or not isfinite(feedback[k]) or not 0<=feedback[k]<=.15
                   for k in ('header_age_s','receipt_age_s'))):
        raise ValueError('stationary held feedback differs')


def measurement_errors(event):
    try:
        full_pose = event['policy'] == FULL_POSE_POLICY
        source = ('simulator_pose_delta_plus_initial_orientation_prior' if full_pose else
                  'simulator_translation_plus_nominal_orientation_prior')
        if (event['policy'] not in (POLICY,FULL_POSE_POLICY) or event['source'] != source
                or event['visual_6d_pose'] is not False or event['maximum_translation_delta_m'] != .02):
            raise ValueError('measurement policy/source differs')
        reference, sample = event['reference'], event['sample']
        for record, at in ((reference, event['reference_captured_monotonic_s']), (sample, event['sampled_monotonic_s'])):
            if (type(record['sequence']) is not int or record['sequence'] <= 0 or record['pose']['frame_id'] != 'world'
                    or any(type(v) not in (int, float) or not isfinite(v) for v in (at, record['received_monotonic_s']))
                    or not 0 <= at-record['received_monotonic_s'] <= .15):
                raise ValueError('measurement identity/freshness differs')
        if sample['sequence'] <= reference['sequence'] or sample['received_monotonic_s'] <= reference['received_monotonic_s']:
            raise ValueError('measurement is not a distinct later observation')
        sampling=event.get('sampling_policy','none')
        if sampling not in ('none','shared_measured_fk_sampling_v1','shared_measured_fk_sampling_v2'):
            raise ValueError('native calibration sampling policy unknown')
        if full_pose and sampling != 'shared_measured_fk_sampling_v2':
            raise ValueError('native pose calibration requires dual-link shared measured FK')
        model_frame='panda_link0' if sampling!='none' else 'world'
        for key, frame in (('hand_world',model_frame), ('nominal_object_world',model_frame),
                           ('nominal_object_in_hand','panda_hand'), ('measured_object_in_hand','panda_hand')):
            if event[key]['frame_id'] != frame:
                raise ValueError('measurement frame differs')
            _pose(event[key])
        _pose(reference['pose']); _pose(sample['pose'])
        first,last=_xyz(reference['pose']),_xyz(sample['pose'])
        if sampling=='shared_measured_fk_sampling_v2':
            from .measured_fk_sampling import base_positions
            first,last=base_positions(event['fk_sampling'],reference['pose'],sample['pose'])
        if full_pose:
            from .attachment_calibration import measured_object_pose, rotation_distance
            from .geometry import relative_pose
            measured = measured_object_pose(event['nominal_object_world'],reference['pose'],sample['pose'],
                                            event['fk_sampling']['response_poses'][1])
            expected = relative_pose(_pose(event['hand_world']),_pose(measured),'panda_hand').as_dict()
            angle = rotation_distance(measured,event['nominal_object_world'])
            if (type(event['orientation_delta_rad']) not in (int,float) or not isfinite(event['orientation_delta_rad'])
                    or abs(event['orientation_delta_rad']-angle)>1e-9 or angle>radians(30.)
                    or event['maximum_orientation_delta_rad']!=radians(30.)
                    or event['maximum_observation_rotation_rad']!=radians(1.)):
                raise ValueError('calibration rotation envelope differs')
        else:
            expected = calibrated_object_in_hand_pose(event['hand_world'], event['nominal_object_world'],last,first)
        observed = event['measured_object_in_hand']
        if dist(_xyz(expected), _xyz(observed)) > 1e-9:
            raise ValueError('measured attachment translation does not replay')
        a, b = expected['orientation'], observed['orientation']
        if min(sum((a[k]-sign*b[k])**2 for k in a) for sign in (-1,1)) > 1e-16:
            raise ValueError('attachment orientation does not replay')
        delta = dist(_xyz(event['nominal_object_in_hand']), _xyz(observed))
        if (type(event['translation_delta_m']) not in (int,float) or not isfinite(event['translation_delta_m'])
                or abs(delta-event['translation_delta_m']) > 1e-9 or delta > .02):
            raise ValueError('calibration translation envelope differs')
        feedback = event['feedback']
        if sampling!='none':
            from .measured_fk_sampling import proof_errors
            errors=proof_errors(event['fk_sampling'],feedback,event['hand_world'])
            if (errors or event['sampled_monotonic_s']!=event['fk_sampling']['completed_monotonic_s']
                    or 'local_fk_matrix_error' not in event['fk_sampling']):
                raise ValueError('native shared FK binding differs: '+str(errors))
        _held_feedback(feedback)
        if (type(event['source_wall_s']) not in (int,float) or not isfinite(event['source_wall_s'])
                or not 0<=event['source_wall_s']<=2.05):
            raise ValueError('stationary source feedback/budget differs')
        if any(not isinstance(event[key],str) or not 1<=len(event[key])<=500000
               for key in ('source_yaml','calibrated_yaml')):
            raise ValueError('source scene YAML missing/oversized')
        before, after = (yaml.safe_load(event[key]) for key in ('source_yaml','calibrated_yaml'))
        if (any(scene['is_diff'] is not False or scene['robot_state']['is_diff'] is not False
                for scene in (before,after)) or not isinstance(before['robot_model_name'],str)
                or not before['robot_model_name'] or before['robot_model_name'] != after['robot_model_name']):
            raise ValueError('calibration source is not a full matching scene')
        if phase_errors(before,'ATTACHED_LIFT') or phase_errors(after,'ATTACHED_LIFT'):
            raise ValueError('calibration changed payload contact phase')
        left, right = _snapshot(before), _snapshot(after)
        if left[:3] != right[:3] or not _acm_equal(left[4],right[4]):
            raise ValueError('calibration changed ownership/ACM')
        if dist(_xyz(right[3].as_dict()),_xyz(observed)) > 1e-9:
            raise ValueError('calibrated scene does not contain measured attachment')
        # Orientation and complete box representation are checked through the existing scene comparator.
        for scene, pose in ((before,event['nominal_object_in_hand']), (after,observed)):
            check = deepcopy(scene)
            body = check['robot_state']['attached_collision_objects'][0]['object']
            body['pose'] = dict(position=pose['position'],orientation=pose['orientation'])
            body['primitive_poses'][0] = dict(position=dict(x=0.,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.))
            if snapshot_errors(check,scene):
                raise ValueError('nominal or calibrated scene pose/shape differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError,yaml.YAMLError) as error:
        return ['native calibration measurement: '+str(error)]


def _pose_stability(events, measurement, applied_at):
    from .attachment_calibration import rotation_distance
    if any(e.get('event')=='native_calibration_stability_rejected' for e in events):
        raise ValueError('native calibration transaction contains a rejected observation')
    checks=[(i,e) for i,e in enumerate(events) if e.get('event')=='native_calibration_stability']
    if ([e['checkpoint'] for _,e in checks]!=['after_suffix_plan','after_apply']
            or not checks[0][0]<applied_at<checks[1][0]):
        raise ValueError('native pose stability checkpoints missing or reordered')
    first_command=next((i for i,e in enumerate(events[applied_at+1:],applied_at+1)
                        if e.get('event')=='controller_command'),len(events))
    if checks[1][0]>=first_command:
        raise ValueError('native suffix commanded before pose stability confirmation')
    original=measurement['sample']; previous_at=measurement['sampled_monotonic_s']
    previous_sample=original
    for _,event in checks:
        sample=event['sample']; at=event['observed_monotonic_s']
        if (event['stage']!='calibrated attachment' or event['verified'] is not True
                or type(event['reference_sequence']) is not int or event['reference_sequence']!=original['sequence']
                or type(sample['sequence']) is not int or sample['sequence']<previous_sample['sequence']
                or sample['pose']['frame_id']!='world'
                or any(type(v) not in (int,float) or not isfinite(v) for v in (at,sample['received_monotonic_s']))
                or at<previous_at or sample['received_monotonic_s']<previous_sample['received_monotonic_s']
                or not 0<=at-sample['received_monotonic_s']<=.15
                or event['maximum_translation_delta_m']!=.002
                or event['maximum_orientation_delta_rad']!=radians(1.)):
            raise ValueError('native pose stability identity/freshness/bounds differ')
        _pose(sample['pose']); _held_feedback(event['feedback'])
        if 'diagnostic_policy' in event:
            if (event['diagnostic_policy']!='native_calibration_stability_observation_v1'
                    or event['reference']!=original or event['reference_feedback']!=measurement['feedback']
                    or event['reason']!=''):
                raise ValueError('native calibration diagnostic reference/policy differs')
            for key,expected in (('translation_delta_m',dist(_xyz(original['pose']),_xyz(sample['pose']))),
                                 ('orientation_delta_rad',rotation_distance(original['pose'],sample['pose']))):
                value=event[key]
                if type(value) not in (int,float) or not isfinite(value) or abs(value-expected)>1e-9:
                    raise ValueError('native calibration diagnostic delta does not replay')
        if (dist(_xyz(original['pose']),_xyz(sample['pose']))>.002
                or rotation_distance(original['pose'],sample['pose'])>radians(1.)
                or any(abs(a-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(
                    measurement['feedback']['positions'],event['feedback']['positions'])))):
            raise ValueError('native payload or robot changed during calibration transaction')
        previous_at=at;previous_sample=sample


def readback_errors(result, *, requested_policy=None, allow_refresh=False):
    try:
        if result.get('native_calibration_refresh_policy','none')!='none':
            if not allow_refresh:raise ValueError('refresh requires explicit separate reader admission')
            from .native_calibration_refresh import project
            result,_=project(result)
        policy=result['native_payload_calibration_policy']
        if requested_policy is not None and policy!=requested_policy:
            raise ValueError('native calibration request differs from actual policy')
        if policy not in (POLICY,FULL_POSE_POLICY) or result['native_payload_calibration']['policy']!=policy:
            raise ValueError('native calibration policy missing')
        sampling=result.get('calibration_sampling_policy','none')
        if sampling not in ('none','shared_measured_fk_sampling_v1','shared_measured_fk_sampling_v2') or (sampling!='none' and
                result['native_payload_calibration'].get('sampling_policy')!=sampling):
            raise ValueError('native actual shared FK sampling policy missing')
        errors=measurement_errors(result['native_payload_calibration'])
        if errors:
            return errors
        if (result['native_payload_calibration_applied'] is not True or result['nominal_suffix_superseded'] is not True
                or result['native_suffix_audit_passed'] is not True or result['native_suffix_motion_names'] != MOTIONS
                or type(result['native_suffix_validated_samples']) is not int or result['native_suffix_validated_samples'] <= 0
                or any(type(result[k]) not in (int,float) or not isfinite(result[k])
                       for k in ('native_suffix_planning_s','native_suffix_planning_budget_s'))
                or not 0 < result['native_suffix_planning_s'] <= result['native_suffix_planning_budget_s'] <= 120):
            raise ValueError('replacement suffix audit/planning budget missing')
        metrics=result['native_suffix_metrics']
        if (metrics['completed'] is not True or any(type(metrics[k]) not in (int,float) or not isfinite(metrics[k])
                for k in ('planned_lift_m','place_error_m','tilt_rad','home_error_rad'))
                or metrics['planned_lift_m']<.079 or not 0<=metrics['place_error_m']<=.005
                or not 0<=metrics['tilt_rad']<=.001 or not 0<=metrics['home_error_rad']<=.001
                or type(metrics['direct_transfer_sample_count']) is not int or metrics['direct_transfer_sample_count']<=0):
            raise ValueError('replacement suffix quality/coverage differs')
        geometry = result['native_suffix_geometry']
        if [row['stage'] for row in geometry] != ['lift object','lower object','retreat']:
            raise ValueError('replacement Cartesian audit incomplete')
        for row, expected in zip(geometry,(.09,.12,.12)):
            if (row['checkpoint'] != 'planned' or row['requested_m'] != expected
                    or not isfinite(row['travel_m']) or abs(row['travel_m']-expected)>.001):
                raise ValueError('replacement geometry differs')
        events=result['execution_events']
        checkpoints=[i for i,e in enumerate(events) if e.get('event')=='execution_scene_readback'
            and e.get('checkpoint')=='after_apply' and e.get('stage')=='calibrated attachment']
        if len(checkpoints)!=1:
            raise ValueError('calibration update/readback not unique')
        at=checkpoints[0]
        desired=yaml.safe_load(result['native_payload_calibration']['calibrated_yaml'])
        if snapshot_errors(desired,yaml.safe_load(events[at]['observed_yaml'])):
            raise ValueError('active scene did not adopt calibrated attachment')
        if [e['stage'] for e in events[at+1:] if e.get('event')=='controller_command']!=MOTIONS:
            raise ValueError('replacement suffix was not the actual executed motion chain')
        if policy==FULL_POSE_POLICY:
            _pose_stability(events,result['native_payload_calibration'],at)
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError,yaml.YAMLError) as error:
        return ['native calibration execution: '+str(error)]
