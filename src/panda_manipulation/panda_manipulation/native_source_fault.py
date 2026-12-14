"""Source-bound complete-task source RPC rejection; never task success."""
from copy import deepcopy
import json
import re

import yaml

from .native_lift_probe import readback_errors as probe_errors, number, stationarity_errors
from .shared_hand_execution import readback_errors as hand_errors
from .native_preclose import readback_errors as preclose_errors
from .execution_scene_readback import guard_errors, snapshot_errors
from .shared_payload_contact import phase_errors
from .shared_recovery import disturbance_lifecycle_errors
from .source_authority import authority_representation_errors

POLICY = 'native_source_rpc_fault_v1'
SERVICE = '/native_recovery_source_fault'
PROFILES = {
    'source_absent_v1': 'native rollback source service unavailable',
    'source_timeout_v1': 'native rollback source acquisition timed out',
    'source_diff_v1': 'authoritative prediction source requires a full matching robot scene',
    'source_acm_v1': 'native rollback source owner/ACM differs',
}


def fixture_events(lines):
    values = []
    for line in lines:
        if 'native_source_fault_fixture' not in line or '{' not in line:
            continue
        try:
            value = json.loads(line[line.index('{'):])
            if isinstance(value, dict) and value.get('policy') == POLICY:
                values.append(value)
        except (ValueError, TypeError):
            pass
    return values


def readback_errors(result, profile, stopped, physical, fixture, authority, disturbance):
    try:
        fault = result['native_source_failure']
        reason = PROFILES[profile]
        if (result['final_state'] != 'FAILED' or result['failure_reason'] != reason
                or result['native_source_fault_profile'] != profile or result['native_source_failure_handled'] is not True
                or result['native_recovery_attempt'] != 0 or type(result['native_recovery_attempt']) is not int
                or result['native_runtime_recovery_completed'] is not False
                or result['native_recovery_original'] is not None or result['native_recovery_retreat'] is not None
                or result['native_recovery_refresh'] is not None
                or result['native_recovery_stationarity_acknowledged'] is not False
                or result['payload_contact_phase'] != 'ATTACHED_LIFT'
                or fault['state'] != 'FAILED_CLOSED' or fault['profile'] != profile or fault['reason'] != reason
                or fault['service'] != SERVICE or fault['source_components'] != 1023
                or type(fault['source_components']) is not int or fault['restart_required'] is not True
                or fault['rollback_applied'] is not False or fault['motion_continued'] is not False):
            raise ValueError('source fault was not reached, promoted, retried or incorrectly rolled back')
        errors = (probe_errors(result, failed=True, source_failed=True) + hand_errors(result, native=True)
                  + preclose_errors(result) + guard_errors(result) + stationarity_errors(stopped, result))
        if errors:
            return errors
        if (result['trajectory_validation_passed'] is not True or result['native_recovery_policy'] != 'native_failed_lift_recovery_v1'
                or result['total_execution_scene_readback_count'] != result['execution_scene_readback_count']
                or not 0 < result['execution_scene_readback_count'] <= 64
                or any(result[k] != 0 for k in ('native_recovery_planned_at', 'native_recovery_plan_completed_at',
                                               'native_recovery_stopped_at'))):
            raise ValueError('source fault continued with a new context or skipped original audit')
        opened, requested, failed = (number(fault[k]) for k in (
            'opened_monotonic_s', 'requested_monotonic_s', 'failed_monotonic_s'))
        wall, response = number(fault['wall_s']), number(fault['response_monotonic_s'])
        if (not 0 < opened <= requested < failed or not 0 <= wall <= 2.05
                or fault['identity_policy'] != 'fastrtps_8_4_3_response_reader_v1'
                or fault['client_gid'] == fault['request_header_gid']
                or any(re.fullmatch('[0-9a-f]{32}', fault[k]) is None or fault[k] == '0'*32
                       for k in ('client_gid', 'request_header_gid'))):
            raise ValueError('source fault clock, transport budget or owned client identity differs')
        opened_result = fault['open_result']
        if (opened_result['stage'] != 'gripper_recovery_open' or opened_result['action_status'] != 4
                or type(opened_result['action_status']) is not int or opened_result['error_code'] != 0
                or type(opened_result['error_code']) is not int or opened_result['success'] is not True
                or opened_result['action_failure_promoted'] is not False):
            raise ValueError('source acquisition precedes strict successful opening')
        for feedback in (opened_result['measured_feedback'], fault['stopped_feedback']):
            if (feedback['joint_names'] != stopped['joint_names'] or len(feedback['positions']) != 9
                    or len(feedback['velocities']) != 9
                    or any(abs(number(v)) > (.02 if i < 7 else .002) for i, v in enumerate(feedback['velocities']))
                    or any(not 0 <= number(feedback[k]) <= .15 for k in ('header_age_s', 'receipt_age_s'))
                    or any(abs(number(p)-.035) > .004 for p in feedback['positions'][-2:])):
                raise ValueError('source fault feedback is stale, moving or not open')
        if any(abs(number(a)-number(b)) > (.001 if i < 7 else .0001) for i, (a, b) in enumerate(zip(
                opened_result['measured_feedback']['positions'], fault['stopped_feedback']['positions']))):
            raise ValueError('robot moved during source acquisition')
        expected = yaml.safe_load(fault['expected_yaml'])
        if phase_errors(expected, 'ATTACHED_LIFT'):
            raise ValueError('pre-source owner/contact snapshot differs')
        representation_errors = authority_representation_errors(authority)
        if representation_errors:
            return representation_errors
        if (authority['components'] != 1023 or type(authority['components']) is not int
                or authority['scene_write'] is not False or authority['controller_command'] is not False
                or not failed < number(authority['requested_monotonic_s']) < number(authority['received_monotonic_s'])
                or number(authority['wall_s']) > 2.05 or number(authority['wall_s']) < 0
                or snapshot_errors(expected, yaml.safe_load(authority['observed_yaml']))):
            raise ValueError('independent post-failure authority readback differs or was not obtained')
        absent = profile == 'source_absent_v1'
        events = ['READY'] if absent else ['READY', 'REQUEST', 'AUTHORITY', 'RESPONSE']
        if [e['event'] for e in fixture] != events:
            raise ValueError('source fixture lifecycle missing, duplicated or failed')
        pid = fixture[0]['pid']
        for event in fixture:
            if (event['policy'] != POLICY or event['profile'] != profile or event['service'] != SERVICE
                    or event['authority_modified'] is not False or event['server_created'] is not (not absent)
                    or event['error'] != '' or type(event['pid']) is not int or event['pid'] != pid or pid <= 0):
                raise ValueError('source fixture identity or read-only scope differs')
        if not number(fixture[0]['monotonic_s']) < requested:
            raise ValueError('source fixture readiness follows acquisition')
        if absent:
            if (fault['service_available'] is not False or fault['request_submitted'] is not False
                    or fault['request_sequence'] != 0 or type(fault['request_sequence']) is not int
                    or fault['pending_request_removed'] is not False or response != 0 or wall < 1.9):
                raise ValueError('absent service fabricated an actual request or bypassed its deadline')
        else:
            sequence = fault['request_sequence']
            if (type(sequence) is not int or sequence <= 0 or fault['request_submitted'] is not True
                    or fault['service_available'] is not True):
                raise ValueError('source fault did not submit one owned request')
            for event in fixture[1:]:
                if (event['components'] != 1023 or type(event['components']) is not int
                        or event['request_header_gid'] != fault['request_header_gid'] or event['request_sequence'] != sequence
                        or type(event['request_sequence']) is not int):
                    raise ValueError('source fixture response belongs to a different request')
            sent, actual, replied = (number(e['monotonic_s']) for e in fixture[1:])
            if not requested <= sent < actual < replied:
                raise ValueError('source fixture request/authority/response clocks differ')
            raw = yaml.safe_load(fixture[2]['source_yaml'])
            outgoing = yaml.safe_load(fixture[3]['response_yaml'])
            if (phase_errors(raw, 'ATTACHED_LIFT') or snapshot_errors(expected, raw)
                    or fixture[3]['source_yaml'] != fixture[2]['source_yaml']):
                raise ValueError('source fixture did not forward the actual unchanged source')
            mutated = deepcopy(raw)
            if profile == 'source_diff_v1':
                mutated['is_diff'] = True
            if profile == 'source_acm_v1':
                acm = mutated['allowed_collision_matrix']
                i, j = acm['entry_names'].index('target_cube'), acm['entry_names'].index('panda_link1')
                if acm['entry_values'][i]['enabled'][j] or acm['entry_values'][j]['enabled'][i]:
                    raise ValueError('source already permits the declared forbidden pair')
                acm['entry_values'][i]['enabled'][j] = acm['entry_values'][j]['enabled'][i] = True
            if outgoing != mutated:
                raise ValueError('source response mutation differs from the declared one-only fault')
            timeout = profile == 'source_timeout_v1'
            if timeout:
                if (not actual < failed < replied or response != 0 or fault['pending_request_removed'] is not True
                        or wall < 1.9 or replied-actual < 2.5):
                    raise ValueError('late response was consumed or pending request not removed')
            elif (not replied <= response <= failed or fault['pending_request_removed'] is not False):
                raise ValueError('malformed response was not rejected before continuation')
        errors = disturbance_lifecycle_errors(disturbance, 'probe_down_8n_v1')
        probe = result['native_payload_probe_observations'][0]
        if (errors or not probe['started_monotonic_s']*1e9 <= disturbance[0]['monotonic_ns']
                < disturbance[2]['monotonic_ns'] <= probe['evaluated_monotonic_s']*1e9
                or not probe['evaluated_monotonic_s'] < opened):
            raise ValueError('real failed lift was not caused by the predeclared first-probe wrench')
        if physical['final_state'] != 'FAILED' or physical['pipeline_state'] != 'FAILED':
            raise ValueError('physical task failure was promoted or terminal evidence missing')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError, yaml.YAMLError) as error:
        return ['native source fault evidence: '+str(error)]
