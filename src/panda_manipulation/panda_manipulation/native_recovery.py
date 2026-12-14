"""Source-bound verification of one native failed-lift recovery continuation."""
import yaml

from .native_lift_probe import readback_errors as probe_errors, stationarity_errors, number
from .shared_hand_execution import readback_errors as hand_errors
from .native_preclose import readback_errors as preclose_errors
from .execution_scene_readback import guard_errors as scene_errors
from .shared_payload_contact import phase_errors
from .payload_recovery import admission_errors, admitted_scene_pose, unchanged_release_errors
from .native_lift_probe import projected_world_pose
from .execution_scene_readback import snapshot_errors

POLICY = 'native_failed_lift_recovery_v1'
PENDING = 'native measured lift below 0.015 m; rollback verified; recovery pending'
RETREAT = 'native recovery retreat'


def commands(result):
    return [e for e in result['execution_events'] if e.get('event') == 'controller_command']


def readback_errors(result, checkpoint=None, stationary=None, disturbed=False):
    try:
        if (result['native_recovery_policy'] != POLICY
                or type(result['native_recovery_attempt']) is not int
                or result['native_recovery_maximum_attempts'] != 1
                or type(result['native_recovery_maximum_attempts']) is not int):
            raise ValueError('native recovery policy or bounded attempt identity differs')
        if not disturbed:
            if (result['native_recovery_attempt'] != 0 or result['native_recovery_original'] is not None
                    or result['native_recovery_retreat'] is not None
                    or result['native_runtime_recovery_completed'] is not False or checkpoint is not None):
                raise ValueError('normal trial unexpectedly recovered or fabricated a checkpoint')
            return probe_errors(result)
        original, retreat = result['native_recovery_original'], result['native_recovery_retreat']
        if (result['final_state'] != 'SUCCESS' or result['native_recovery_attempt'] != 1
                or result['native_runtime_recovery_completed'] is not True
                or original != checkpoint or original['failure_reason'] != PENDING
                or result['target_effective_source'] != 'supported_world_recovery_admission'
                or result['detected_center_verified'] is not False):
            raise ValueError('recovery continuation lacks received failed-attempt identity or honest target provenance')
        for part in (original, retreat):
            if part['native_recovery_original'] is not None or part['native_recovery_retreat'] is not None:
                raise ValueError('attempt evidence is recursive or silently merged')
        errors = (probe_errors(original, failed=True, pending=True) + hand_errors(original, native=True)
                  + preclose_errors(original) + scene_errors(original)
                  + stationarity_errors(stationary, original) + probe_errors(result)
                  + hand_errors(result, native=True) + preclose_errors(result) + scene_errors(result))
        if errors:
            return errors
        retreat_valid=retreat.get('trajectory_validation_passed') is True
        if 'trajectory_validation_scope' in retreat:
            retreat_valid=(retreat['trajectory_validation_scope']=='released_world_retreat'
                and retreat.get('current_task_audit_passed') is True)
        if (retreat['native_recovery_attempt'] != 1 or retreat['executed_stage_names'] != [RETREAT]
                or retreat['stage_names'] != [RETREAT] or not retreat_valid
                or retreat['executed_home_verified'] is not False or retreat['controller_stop_unconfirmed'] is not False
                or retreat['controller_cancellations'] != [] or retreat['attached_payload_motion_stage_count'] != 0
                or retreat['cartesian_motion_stage_count'] != 1 or retreat['gripper_motion_stage_count'] != 0
                or type(retreat['validated_sample_count']) is not int or retreat['validated_sample_count'] < 2):
            raise ValueError('released-world retreat motion or collision audit is incomplete')
        errors = scene_errors(retreat)
        if errors:
            return errors
        actions = [e for e in retreat['execution_events'] if e.get('event') == 'arm_controller_result']
        endpoints = [e for e in retreat['execution_events'] if e.get('event') == 'measured_endpoint']
        guards = [e for e in retreat['execution_events'] if e.get('event') == 'execution_scene_readback'
                  and e.get('checkpoint') == 'before_command']
        if (len(actions) != 1 or len(endpoints) != 1 or len(guards) != 1
                or actions[0]['stage'] != RETREAT or actions[0]['action_status'] != 4
                or type(actions[0]['action_status']) is not int or actions[0]['error_code'] != 1
                or type(actions[0]['error_code']) is not int or endpoints[0]['stage'] != RETREAT
                or guards[0]['stage'] != RETREAT or guards[0]['payload_contact_phase'] != 'READY_WORLD'
                or any(phase_errors(yaml.safe_load(guards[0][k]), 'READY_WORLD')
                       for k in ('expected_yaml', 'observed_yaml'))):
            raise ValueError('retreat did not pass strict arm terminal, endpoint and unmasked-world guard')
        for part in (original, retreat, result):
            if (part['collision_model_input_sha256'] != original['collision_model_input_sha256']
                    or part['shared_grasp_ids'] != original['shared_grasp_ids']
                    or part['shared_grasp_pose_values'] != original['shared_grasp_pose_values']):
                raise ValueError('recovery changed the model or shared object-frame candidate family')
        refresh = result['native_recovery_refresh']
        admission = refresh['admission']
        canonical = admitted_scene_pose(admission)
        if (result['native_recovery_stationarity_acknowledged'] is not True
                or admission_errors(admission)
                or unchanged_release_errors(original['native_recovery_rollback']['admission'], admission)
                or refresh['canonical_pose'] != canonical or refresh['projected_pose'] != projected_world_pose(admission)):
            raise ValueError('recovery did not refresh supported-object admission after independent stopping')
        guard = refresh['readback']
        expected = yaml.safe_load(guard['expected_yaml'])
        if (guard['event'] != 'execution_scene_readback' or guard['stage'] != 'native recovery refresh'
                or guard['checkpoint'] != 'after_apply' or guard['match'] is not True or guard['errors'] != []
                or guard['payload_contact_phase'] != 'READY_WORLD' or phase_errors(expected, 'READY_WORLD')
                or snapshot_errors(expected, yaml.safe_load(guard['observed_yaml']))
                or expected['world']['collision_objects'][0]['pose'] != {
                    k: refresh['projected_pose'][k] for k in ('position', 'orientation')}):
            raise ValueError('refreshed recovery geometry lacks exact acknowledged unmasked-world readback')
        if result['native_preclose_drift']['reference'] != canonical:
            raise ValueError('fresh preclose drift does not bind the admitted measured object')
        seed = result['measured_joint_positions']
        end = endpoints[0]['positions']
        if (len(seed) != 9 or len(end) != 9 or any(
                abs(number(a)-number(b)) > (.001 if i < 7 else .0001)
                for i, (a, b) in enumerate(zip(seed, end)))):
            raise ValueError('fresh nominal plan seed does not bind measured retreat completion')
        original_commands, retreat_commands, retry_commands = (commands(part) for part in (original, retreat, result))
        if len(retreat_commands) != 1 or retreat_commands[0]['stage'] != RETREAT:
            raise ValueError('unexpected or repeated retreat command')
        stopped = number(result['native_recovery_stopped_at'])
        planned = number(result['native_recovery_planned_at'])
        completed = number(result['native_recovery_plan_completed_at'])
        clocks = [number(e['commanded_monotonic_s']) for e in original_commands + retreat_commands + retry_commands]
        if (any(a >= b for a, b in zip(clocks, clocks[1:])) or not clocks[len(original_commands)-1] < stopped
                or retreat_commands[0]['commanded_monotonic_s'] < stopped+1.3
                or not retreat_commands[0]['commanded_monotonic_s'] < planned < completed < retry_commands[0]['commanded_monotonic_s']
                or any(type(e['native_recovery_attempt']) is not int or e['native_recovery_attempt'] != 0
                       for e in original_commands)
                or any(type(e['native_recovery_attempt']) is not int or e['native_recovery_attempt'] != 1
                       for e in retreat_commands+retry_commands)):
            raise ValueError('recovery commands precede stationarity/fresh replanning or reuse the wrong attempt')
        if admission['admitted_monotonic_s'] < stopped+1.3:
            raise ValueError('refreshed admission predates the stopped window')
        total = 1 + sum(part['execution_scene_readback_count'] for part in (original, retreat, result))
        if (type(total) is not int or not 0 < total <= 64
                or result['total_execution_scene_readback_count'] != total):
            raise ValueError('recovery silently resets the global scene-readback budget')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError, yaml.YAMLError) as error:
        return ['native recovery continuation evidence: '+str(error)]
