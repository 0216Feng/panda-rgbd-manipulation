"""One new connected suffix for a measured, still-held, uncommanded projection refusal."""
import json
from math import dist,radians
from .attachment_calibration import rotation_distance
from .calibrated_suffix import STEP,_confirmed,verified
from .projection_refusal import PREFIX,decode
from .transfer_spline_projection import STRETCH_PROFILES_MILLI
from .carry_time_law import ARM
from .execution_scene_readback import snapshot_errors
from .transfer_dispatch_guard import rejection_reasons

LABEL='single_unsent_projection_replan_v1'


def duplicate_path(audit,digest):
    proof=audit.get('projection_replan')
    return bool(proof and proof['previous']['input_trajectory_sha256']==digest)


def eligible(event,previous,events):
    reason=event['projection_refused_reference']['reason']
    attempts=json.loads(reason.removeprefix(PREFIX))
    if (not reason.startswith(PREFIX) or not isinstance(attempts,list)
            or [r['stretch_milli'] for r in attempts]!=list(STRETCH_PROFILES_MILLI)
            or any(set(r)!={'stretch_milli','infeasible_joint'} or r['infeasible_joint'] not in ARM for r in attempts)
            or event['step']!=STEP or event['phase']!='ATTACHED_TRANSFER'
            or event['controller_commanded'] is not False or event['executed'] is not False
            or any(k in event for k in ('action_status','execution_trajectory_sha256','spline_guard','spline_projection'))
            or not previous['preview_passed'] or not verified(previous,events)
            or any(k in previous for k in ('projection_replan','bridge_probe','common_prefix','transfer_seed_retry'))
            or event['input_trajectory_sha256']!=previous['input_trajectory_sha256']
            or event['source_expected']!=previous['anchor']['source_expected']
            or snapshot_errors(event['source_expected'],event['source_observed'])
            or rejection_reasons(event['transfer_dispatch_guard'])
            or event['path_constraints_checked'] is not True):
        raise ValueError('first refusal or complete suffix is not eligible')
    decode(event)


def confirm(before,after):
    a=before['physical_reference']['sample'];b=after['physical_reference']['sample']
    xyz=lambda s:[s['pose']['position'][k] for k in 'xyz']
    if (not _confirmed(before,after) or not b['sequence']>=a['sequence']
            or not b['received_monotonic_s']>=a['received_monotonic_s']
            or not dist(xyz(a),xyz(b))<=.002 or not rotation_distance(a['pose'],b['pose'])<=radians(1)
            or after['feedback']['stamp_ns']<=before['feedback']['stamp_ns']):
        raise ValueError('retry measured source, joints, payload or owner changed')


def retry(operation,event,reason):
    import time
    from .calibrated_suffix import Execution
    from .private_loaded_reverse import verify_anchor,verify_attachment
    n=operation.node
    if not getattr(n,'enable_projection_replan',False) or 'projection_replan' in operation.audit:return False
    if (not n.active or n.private_loaded_execution is not operation or operation.prefix
            or reason!=event['projection_refused_reference']['reason']
            or n.arm_timing_events[-1] is not event or event['errors']
            or any(e['controller_commanded'] is not False for e in n.arm_timing_events if e['phase']=='ATTACHED_TRANSFER')
            or getattr(n,'shared_hand_stop_unconfirmed',False) or not prior_controllers_closed(n.arm_action_deadline_events)
            or any(k[1]=='ATTACHED_TRANSFER' for k in n.arm_timing_approved)
            or n.arm_action_operation is not None and (not n.arm_action_operation.finished
                or n.arm_action_operation.record['outcome']!='SUCCESS')):
        raise ValueError('transfer may already have been sent or ownership is unresolved')
    eligible(event,operation.audit,n.private_prediction_events)
    budget=n.computation_budget
    remaining=budget.admit(LABEL)
    verify_anchor(n,operation.anchor)
    replacement=Execution(n,publish_audit=False)
    confirm(operation.anchor,replacement.anchor)
    event['errors'].append(reason)
    event['projection_retry_refused']=True
    replacement.audit['projection_replan']=dict(policy=LABEL,previous=operation.audit,
        timing_sequence=event['sequence'],prediction_floor=len(n.private_prediction_events),
        budget_sequence=budget.events[-1]['sequence'],remaining_s=remaining,
        action_count_before=len(n.arm_action_deadline_events))
    n.private_loaded_execution=replacement
    n.calibrated_suffix_audit=replacement.audit
    n.current_start_state=None
    verify_attachment(n,'pre_transfer_attachment_check',replacement.preview,after_monotonic_s=time.monotonic())
    return True


def prior_controllers_closed(actions):
    return bool(actions) and all(e['stage']!=STEP and e['outcome']=='SUCCESS'
        and e['action_status']==4 and e['error_code']==1 and e['stop_unconfirmed'] is False
        and e['transport_attempted'] is True for e in actions)


def verify_retry(task):
    from .computation_budget import LIMIT_S
    audit=task.get('calibrated_suffix_audit') or {};proof=audit.get('projection_replan')
    events=task.get('arm_timing_events',[])
    refused=[e for e in events if 'projection_retry_refused' in e]
    if proof is None:
        if refused:raise ValueError('orphaned projection retry refusal')
        return
    e,=refused
    if (task.get('enable_projection_replan') is not True or proof['policy']!=LABEL
            or e['projection_retry_refused'] is not True or proof['timing_sequence']!=e['sequence']
            or e is not events[e['sequence']-1] or e['errors']!=[e['projection_refused_reference']['reason']]):
        raise ValueError('projection retry identity differs')
    previous=proof['previous'];pred=task['private_prediction_events'];floor=proof['prediction_floor']
    if type(floor)!=int or not 0<floor<=len(pred):raise ValueError('invalid projection retry prediction boundary')
    eligible(e,previous,pred[:floor]);confirm(previous['anchor'],audit['anchor'])
    if any(c.get('private_prediction_sequence',floor+1)<=floor for c in audit['checks']):
        raise ValueError('retry reused an old suffix prediction')
    budget=task['computation_budget']['events'][proof['budget_sequence']-1]
    actions=task['arm_action_deadline_events'];count=proof['action_count_before']
    if (sum(r['kind']=='admission' and r['label']==LABEL for r in task['computation_budget']['events'])!=1
            or budget['sequence']!=proof['budget_sequence'] or budget['kind']!='admission' or budget['label']!=LABEL
            or not 0<proof['remaining_s']<=LIMIT_S or abs(LIMIT_S-budget['consumed_s']-proof['remaining_s'])>1e-6
            or not 0<count<=len(actions) or not prior_controllers_closed(actions[:count])
            or any(not a['completed_monotonic_s']<=budget['monotonic_s'] for a in actions[:count])
            or any(a['stage']==STEP and a['sent_monotonic_s']<budget['monotonic_s'] for a in actions)
            or any(v['phase']=='ATTACHED_TRANSFER' and v['controller_commanded'] for v in events[:e['sequence']])):
        raise ValueError('retry budget or original controller ledger differs')
    if audit['checks'] or audit['preview_passed']:
        observation=audit['pre_transfer_attachment_check']['observation']
        if not (audit['pre_transfer_attachment_check']['passed'] is True
                and observation['sample']['received_monotonic_s']>budget['monotonic_s']
                and observation['joint_received_monotonic_s']>budget['monotonic_s']):
            raise ValueError('retry lacks a fresh measured attachment before the new preview')
