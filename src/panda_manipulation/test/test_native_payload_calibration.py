from copy import deepcopy
from pathlib import Path
import math

import pytest
import yaml

from panda_manipulation.native_payload_calibration import POLICY, FULL_POSE_POLICY, measurement_errors, readback_errors
from panda_manipulation.pick_plan_pipeline import calibrated_object_in_hand_pose
from test_shared_payload_contact import scene

ROOT=Path(__file__).resolve().parents[3]


def pose(z, frame='world', *, down=False):
    return dict(frame_id=frame,position=dict(x=.52 if frame=='world' else 0.,y=0.,z=z),
        orientation=dict(x=1. if down else 0.,y=0.,z=0.,w=0. if down else 1.))


def measurement():
    reference=dict(sequence=1,received_monotonic_s=.95,pose=pose(.76))
    sample=dict(sequence=2,received_monotonic_s=2.,pose=pose(.79))
    hand=pose(.905,down=True);nominal=pose(.76)
    observed=calibrated_object_in_hand_pose(hand,nominal,(.52,0.,.79),(.52,0.,.76))
    before=scene('ATTACHED_LIFT')
    before.update(is_diff=False,robot_model_name='panda')
    before['robot_state']['is_diff']=False
    before['robot_state']['attached_collision_objects'][0]['object']['pose']=dict(
        position=dict(x=0.,y=0.,z=.115),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    after=deepcopy(before)
    after['robot_state']['attached_collision_objects'][0]['object']['pose']=dict(
        position=observed['position'],orientation=observed['orientation'])
    return dict(policy=POLICY,source='simulator_translation_plus_nominal_orientation_prior',visual_6d_pose=False,
        maximum_translation_delta_m=.02,reference=reference,sample=sample,reference_captured_monotonic_s=1.,
        sampled_monotonic_s=2.05,hand_world=hand,nominal_object_world=nominal,
        nominal_object_in_hand=pose(.115,'panda_hand',down=True),measured_object_in_hand=observed,
        translation_delta_m=0.,source_wall_s=.01,
        feedback=dict(joint_names=[f'panda_joint{i}' for i in range(1,8)]+['panda_finger_joint1','panda_finger_joint2'],
            positions=[0.]*7+[.024,.024],velocities=[0.]*9,header_age_s=.01,receipt_age_s=.01),
        source_yaml=yaml.safe_dump(before),calibrated_yaml=yaml.safe_dump(after))


def test_replays_measured_translation_and_orientation_prior():
    assert measurement_errors(measurement())==[]


@pytest.mark.parametrize('damage', ['stale','repeat','frame','reported_pose','prior','delta','large',
    'nan','moving','feedback_open','feedback_names','feedback_age','source_budget','phase','acm','source_pose','diff','missing'])
def test_rejects_incomplete_or_unbound_measurement(damage):
    record=measurement()
    if damage=='stale':record['sampled_monotonic_s']=2.2
    elif damage=='repeat':record['sample']['sequence']=1
    elif damage=='frame':record['hand_world']['frame_id']='camera'
    elif damage=='reported_pose':record['measured_object_in_hand']['position']['x']+=.001
    elif damage=='prior':record['measured_object_in_hand']['orientation']=dict(x=0.,y=0.,z=0.,w=1.)
    elif damage=='delta':record['translation_delta_m']=.001
    elif damage=='large':record['maximum_translation_delta_m']=.1
    elif damage=='nan':record['measured_object_in_hand']['position']['x']=math.nan
    elif damage=='moving':record['feedback']['velocities'][0]=.021
    elif damage=='feedback_open':record['feedback']['positions'][7:]=[.035,.035]
    elif damage=='feedback_names':record['feedback']['joint_names'].pop()
    elif damage=='feedback_age':record['feedback']['header_age_s']=.16
    elif damage=='source_budget':record['source_wall_s']=2.06
    elif damage=='phase':
        value=yaml.safe_load(record['calibrated_yaml'])
        value['robot_state']['attached_collision_objects'].clear()
        record['calibrated_yaml']=yaml.safe_dump(value)
    elif damage=='acm':
        value=yaml.safe_load(record['calibrated_yaml'])
        value['allowed_collision_matrix']['default_entry_names']=['target_cube']
        value['allowed_collision_matrix']['default_entry_values']=[True]
        record['calibrated_yaml']=yaml.safe_dump(value)
    elif damage=='source_pose':
        value=yaml.safe_load(record['source_yaml'])
        value['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['z']+=.001
        record['source_yaml']=yaml.safe_dump(value)
    elif damage=='diff':
        value=yaml.safe_load(record['source_yaml']);value['is_diff']=True
        record['source_yaml']=yaml.safe_dump(value)
    else:record.pop('reference')
    assert measurement_errors(record)


def test_measurement_alone_cannot_claim_executed_calibrated_suffix():
    assert readback_errors(dict(native_payload_calibration_policy=POLICY,native_payload_calibration=measurement()))


def executed_result():
    event=measurement()
    names=['lift object','move to place','lower object','release gripper','retreat','return home']
    return dict(native_payload_calibration_policy=POLICY,native_payload_calibration=event,
        native_payload_calibration_applied=True,nominal_suffix_superseded=True,native_suffix_audit_passed=True,
        native_suffix_motion_names=names,native_suffix_validated_samples=100,native_suffix_planning_s=1.,
        native_suffix_planning_budget_s=119.,native_suffix_metrics=dict(completed=True,planned_lift_m=.12,
            place_error_m=0.,tilt_rad=0.,home_error_rad=0.,direct_transfer_sample_count=100),
        native_suffix_geometry=[dict(stage=name,checkpoint='planned',requested_m=value,travel_m=value)
            for name,value in zip(('lift object','lower object','retreat'),(.09,.12,.12))],
        execution_events=[dict(event='execution_scene_readback',checkpoint='after_apply',stage='calibrated attachment',
                              observed_yaml=event['calibrated_yaml'])]
            +[dict(event='controller_command',stage=name) for name in names])


def test_replays_replacement_suffix_proof_without_regrading_it_as_physics():
    assert readback_errors(executed_result())==[]


@pytest.mark.parametrize('damage',['not_applied','old_suffix','not_audited','no_samples','fresh_budget','nan_budget',
    'missing_command','duplicate_update','active_pose','cartesian','quality','coverage','partial'])
def test_rejects_unexecuted_or_unbound_suffix(damage):
    result=executed_result()
    if damage=='not_applied':result['native_payload_calibration_applied']=False
    elif damage=='old_suffix':result['nominal_suffix_superseded']=False
    elif damage=='not_audited':result['native_suffix_audit_passed']=False
    elif damage=='no_samples':result['native_suffix_validated_samples']=0
    elif damage=='fresh_budget':result['native_suffix_planning_budget_s']=121.
    elif damage=='nan_budget':result['native_suffix_planning_s']=math.nan
    elif damage=='missing_command':result['execution_events'].pop()
    elif damage=='duplicate_update':result['execution_events'].insert(0,deepcopy(result['execution_events'][0]))
    elif damage=='active_pose':
        scene=yaml.safe_load(result['execution_events'][0]['observed_yaml'])
        scene['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['x']+=.001
        result['execution_events'][0]['observed_yaml']=yaml.safe_dump(scene)
    elif damage=='cartesian':result['native_suffix_geometry'][0]['travel_m']=.085
    elif damage=='quality':result['native_suffix_metrics']['place_error_m']=.006
    elif damage=='coverage':result['native_suffix_metrics']['direct_transfer_sample_count']=0
    else:result['native_suffix_metrics']['completed']=False
    assert readback_errors(result)


def test_native_replaces_old_suffix_only_after_probe_and_checks_remaining_budget():
    source=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert source.count('configure_place_tail(')==3
    assert 'task_timeout_s").as_double() - planning_elapsed_s_' in source
    assert 'audit(*tail->solutions().front(), calibrated->getCurrentState(), true)' in source
    execution=source.split('  void execute_solution(',1)[1].split('  void reset_recovery_attempt',1)[0]
    assert execution.index('if (delta < .015)') < execution.index('plan_calibrated_suffix(')
    assert execution.index('plan_calibrated_suffix(') < execution.index('apply_controller_scene(*calibrated)')
    assert execution.index('apply_controller_scene(*calibrated)') < execution.index('segments.clear()')
    assert 'collect_segments(*calibrated_task->solutions().front(), segments)' in execution
    assert 'std::unique_ptr<mtc::Task> calibrated_task' in execution
    assert 'declare_parameter("native_payload_calibration_policy", "none")' in source
    admission=source.split('  std::unique_ptr<mtc::Task> plan_calibrated_suffix(',1)[1].split('  void execute_solution(',1)[0]
    assert admission.count('calibration_hand_feedback(')==3
    assert admission.count('calibration_hand_feedback(feedback)')==2
    assert admission.index('measured_fk_response(')<admission.rindex('calibration_hand_feedback(feedback)')
    assert 'recovery_hand_feedback(' not in admission


def full_measurement(angle=19.,base_yaw=90.):
    from test_measured_fk_sampling import full_pose_evidence
    full,observed=full_pose_evidence(angle,base_yaw)
    value=measurement()
    value.update(policy=FULL_POSE_POLICY,source=full['source'],
        sampling_policy=observed['sampling_policy'],fk_sampling=deepcopy(observed['fk_sampling']),
        reference=deepcopy(full['reference']['sample']),sample=deepcopy(observed['sample']),
        reference_captured_monotonic_s=full['reference']['captured_monotonic_s'],
        sampled_monotonic_s=observed['observed_monotonic_s'],feedback=deepcopy(observed['feedback']),
        hand_world=deepcopy(observed['hand_pose']),nominal_object_world=deepcopy(full['nominal_object_pose']),
        nominal_object_in_hand=deepcopy(full['nominal_object_in_hand_pose']),
        measured_object_in_hand=deepcopy(full['measured_object_in_hand_pose']),
        translation_delta_m=full['translation_delta_m'],orientation_delta_rad=full['orientation_delta_rad'],
        maximum_orientation_delta_rad=full['maximum_orientation_delta_rad'],
        maximum_observation_rotation_rad=full['maximum_observation_rotation_rad'])
    value['fk_sampling']['local_fk_matrix_error']=0.
    for key,pose_key in (('source_yaml','nominal_object_in_hand'),('calibrated_yaml','measured_object_in_hand')):
        document=yaml.safe_load(value[key]);p=value[pose_key]
        document['robot_state']['attached_collision_objects'][0]['object']['pose']=dict(
            position=p['position'],orientation=p['orientation'])
        value[key]=yaml.safe_dump(document)
    return value


def full_executed_result():
    result=executed_result();measurement=full_measurement()
    result.update(native_payload_calibration_policy=FULL_POSE_POLICY,native_payload_calibration=measurement,
                  calibration_sampling_policy=measurement['sampling_policy'])
    def stability(checkpoint,at):
        sample=deepcopy(measurement['sample']);sample['received_monotonic_s']=at-.01
        return dict(event='native_calibration_stability',stage='calibrated attachment',checkpoint=checkpoint,
            reference_sequence=sample['sequence'],sample=sample,observed_monotonic_s=at,
            feedback=deepcopy(measurement['feedback']),verified=True,maximum_translation_delta_m=.002,
            maximum_orientation_delta_rad=math.radians(1.))
    result['execution_events'][0]['observed_yaml']=measurement['calibrated_yaml']
    result['execution_events'].insert(0,stability('after_suffix_plan',2.1))
    result['execution_events'].insert(2,stability('after_apply',2.2))
    return result


@pytest.mark.parametrize('angle',[-19.,19.])
@pytest.mark.parametrize('base_yaw',[0.,90.])
def test_native_full_pose_independently_replays_noncommuting_frame_rotation(angle,base_yaw):
    assert measurement_errors(full_measurement(angle,base_yaw))==[]


@pytest.mark.parametrize('damage',['source','sampling','prior','rotation','envelope','stability_bound','missing_fk'])
def test_native_full_pose_rejects_tampered_rotation_proof(damage):
    value=full_measurement()
    if damage=='source':value['source']='simulator_translation_plus_nominal_orientation_prior'
    elif damage=='sampling':value['sampling_policy']='none'
    elif damage=='prior':value['measured_object_in_hand']['orientation']=value['nominal_object_in_hand']['orientation']
    elif damage=='rotation':value['orientation_delta_rad']+=.01
    elif damage=='envelope':value['maximum_orientation_delta_rad']=math.pi
    elif damage=='stability_bound':value['maximum_observation_rotation_rad']=.1
    else:value['fk_sampling'].pop('local_fk_matrix_error')
    assert measurement_errors(value)


def test_native_full_pose_requires_actual_suffix_and_ordered_stability_readbacks():
    assert readback_errors(full_executed_result())==[]
    assert readback_errors(full_executed_result(),requested_policy=FULL_POSE_POLICY)==[]
    assert readback_errors(executed_result(),requested_policy=FULL_POSE_POLICY)
    assert readback_errors(full_executed_result(),requested_policy=POLICY)
    assert readback_errors(dict(native_payload_calibration_policy=FULL_POSE_POLICY,
                               native_payload_calibration=full_measurement()))


def test_native_full_pose_checkpoints_guard_actual_suffix_and_all_launch_entrypoints():
    source=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    planning=source.split('  std::unique_ptr<mtc::Task> plan_calibrated_suffix(',1)[1].split('  void execute_solution(',1)[0]
    assert planning.index('audit(*tail->solutions().front()')<planning.index('record_native_pose_stability("after_suffix_plan"')
    execution=source.split('  void execute_solution(',1)[1].split('  void reset_recovery_attempt',1)[0]
    assert execution.index('apply_controller_scene(*calibrated)')<execution.index('record_native_pose_stability("after_apply"')
    assert execution.index('record_native_pose_stability("after_apply"')<execution.index('segments.clear()')
    for path in ('scripts/run_mtc_gazebo_smoke.py','src/panda_manipulation/launch/mtc_plan_smoke.launch.py',
                 'src/panda_manipulation/launch/mtc_gazebo_execution.launch.py'):
        assert FULL_POSE_POLICY in (ROOT/path).read_text()


def diagnostic_result():
    result=full_executed_result();measurement=result['native_payload_calibration']
    for event in result['execution_events']:
        if event.get('event')=='native_calibration_stability':
            event.update(diagnostic_policy='native_calibration_stability_observation_v1',
                reference=deepcopy(measurement['sample']),reference_feedback=deepcopy(measurement['feedback']),
                translation_delta_m=0.,orientation_delta_rad=0.,reason='')
    return result


def test_native_stability_diagnostic_replays_and_legacy_success_remains_readable():
    assert readback_errors(diagnostic_result())==[]
    assert readback_errors(full_executed_result())==[]


@pytest.mark.parametrize('angle',[-.01,.01])
@pytest.mark.parametrize('sign',[-1.,1.])
def test_native_diagnostic_independently_recomputes_nonzero_pose_drift(angle,sign):
    from panda_manipulation.attachment_calibration import rotation_distance
    from panda_manipulation.geometry import pose_from_dict,quaternion_from_euler,quaternion_multiply
    result=diagnostic_result()
    for event in result['execution_events']:
        if event.get('event')!='native_calibration_stability':continue
        pose=event['sample']['pose'];pose['position']['x']+=.0015
        q=pose_from_dict(pose).orientation
        rotated=quaternion_multiply(quaternion_from_euler(angle,0.,0.),q)
        pose['orientation']={key:sign*getattr(rotated,key) for key in ('x','y','z','w')}
        event['translation_delta_m']=.0015
        event['orientation_delta_rad']=rotation_distance(event['reference']['pose'],pose)
    assert readback_errors(result)==[]


@pytest.mark.parametrize('damage',['reference','feedback','translation','angle','nan','bool','missing_delta',
    'policy','reason','rejection','additional_rejection'])
def test_native_diagnostic_cannot_hide_rejection_or_forge_delta(damage):
    result=diagnostic_result();event=result['execution_events'][0]
    if damage=='reference':event['reference']['received_monotonic_s']-=.001
    elif damage=='feedback':event['reference_feedback']['positions'][0]+=.0001
    elif damage=='translation':event['translation_delta_m']=.001
    elif damage=='angle':event['orientation_delta_rad']=.01
    elif damage=='nan':event['orientation_delta_rad']=math.nan
    elif damage=='bool':event['translation_delta_m']=False
    elif damage=='missing_delta':event.pop('orientation_delta_rad')
    elif damage=='policy':event['diagnostic_policy']='unknown'
    elif damage=='reason':event['reason']='calibration payload moved or rotated during the transaction'
    elif damage=='rejection':event['event']='native_calibration_stability_rejected';event['verified']=False
    else:result['execution_events'].append(dict(event='native_calibration_stability_rejected',verified=False))
    assert readback_errors(result)


def test_native_stability_failure_records_original_sample_before_rethrow_not_a_success():
    source=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    body=source.split('  void record_native_pose_stability(',1)[1].split('  void wait_payload_settling()',1)[0]
    failure=body.split('catch (const std::exception & error)',1)[1]
    assert failure.index('record(false, error.what())')<failure.index('throw;')<failure.index('record(true, "")')
    assert 'native_calibration_stability_rejected' in body
    assert 'recovery_sample_json(original)' in body and 'recovery_sample_json(sample)' in body
    assert 'calibration_measurement_feedback_' in body and 'recovery_feedback_json(feedback)' in body
    assert 'delta.translation_m' in body and 'delta.orientation_rad' in body


@pytest.mark.parametrize('damage',['policy','missing','duplicate','order','early_command','stale','future','sequence',
    'clock','reference','frame','rotation','translation','moving','joint_delta','finger_delta','bound','verified','nan'])
def test_native_full_pose_rejects_unstable_or_unbound_commit(damage):
    from panda_manipulation.geometry import pose_from_dict,quaternion_from_euler,quaternion_multiply
    result=full_executed_result();events=result['execution_events'];event=events[2]
    if damage=='policy':result['native_payload_calibration_policy']=POLICY
    elif damage=='missing':events.pop(2)
    elif damage=='duplicate':events.insert(2,deepcopy(event))
    elif damage=='order':events[0],events[2]=events[2],events[0]
    elif damage=='early_command':events[2],events[3]=events[3],events[2]
    elif damage=='stale':event['sample']['received_monotonic_s']=2.0
    elif damage=='future':event['sample']['received_monotonic_s']=2.21
    elif damage=='sequence':event['sample']['sequence']-=1
    elif damage=='clock':event['observed_monotonic_s']=2.0
    elif damage=='reference':event['reference_sequence']+=1
    elif damage=='frame':event['sample']['pose']['frame_id']='panda_link0'
    elif damage=='rotation':
        q=pose_from_dict(event['sample']['pose']).orientation
        event['sample']['pose']['orientation']=quaternion_multiply(quaternion_from_euler(math.radians(1.1),0.,0.),q).as_dict()
    elif damage=='translation':event['sample']['pose']['position']['x']+=.0021
    elif damage=='moving':event['feedback']['velocities'][0]=.021
    elif damage=='joint_delta':event['feedback']['positions'][0]+=.0011
    elif damage=='finger_delta':event['feedback']['positions'][7]+=.00011
    elif damage=='bound':event['maximum_orientation_delta_rad']=.1
    elif damage=='verified':event['verified']=False
    else:event['sample']['pose']['orientation']['w']=math.nan
    assert readback_errors(result)
