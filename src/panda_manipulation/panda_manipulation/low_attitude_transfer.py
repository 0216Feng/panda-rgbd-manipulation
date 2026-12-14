"""Low-attitude timing evidence for whole-suffix candidate admission."""
from copy import deepcopy
from math import dist, isfinite

SERVICE = '/evaluate_low_attitude_transfer'
PROOF = 'low-attitude transfer timed and validated; not executed'
FIELD = 'low_attitude_timing'


def constraint(target):
    from .loaded_transfer_orientation import constraint as base
    value = base(target)
    item, = value.orientation_constraints
    item.absolute_x_axis_tolerance = item.absolute_y_axis_tolerance = item.absolute_z_axis_tolerance = .1
    return value


def metrics(trajectory):
    from .carry_time_law import ARM, time_ns
    from .shared_arm_timing import trajectory_digest
    path = trajectory.joint_trajectory
    rows = [list(point.positions) for point in path.points]
    stamps = [time_ns(point) for point in path.points]
    if (list(path.joint_names) != list(ARM) or not 2<=len(rows)<=4096 or stamps[0]!=0
            or any(a>=b for a,b in zip(stamps,stamps[1:]))
            or any(len(row)!=7 or not all(isfinite(q) for q in row) for row in rows)):
        raise ValueError('low-attitude preview did not return finite timed Panda motion')
    return dict(length_rad=sum(dist(a,b) for a,b in zip(rows,rows[1:])),
                duration_ns=stamps[-1],trajectory_sha256=trajectory_digest(trajectory))


def refusals(timing):
    from .transfer_dispatch_guard import POLICY, rejection_reasons
    return rejection_reasons(dict(policy=POLICY, joint_path_rad=timing['length_rad'],
                                  duration_ns=timing['duration_ns']))


def checked(report, events, *, rejected=False):
    """Bind a successful or unsent over-limit path to its constrained private response."""
    try:
        from .neutral_pre_place import FIELD as IK
        from rosidl_runtime_py.convert import message_to_ordereddict
        sequence = report['private_prediction_sequence']
        if type(sequence) is not int or not 1<=sequence<=len(events):
            return False
        event = events[sequence-1]
        plan = event['request']['motion_plan_request']
        proof = report[FIELD]
        reasons = refusals(proof)
        digest = proof['trajectory_sha256']
        return (report['stage']=='transfer' and report['executed'] is False
                and event['sequence']==sequence and event['service']==SERVICE
                and event['executed'] is False
                and event['source_phase'] in ('APPROACH_WORLD','ATTACHED_TRANSFER')
                and event['phase']=='ATTACHED_TRANSFER' and event['mode']==2 and event['fraction']==1.
                and event['request']['mode']==2 and event['request']['phase']=='ATTACHED_TRANSFER'
                and event['request']['source_phase']==event['source_phase']
                and event['source_acquisition_report']['valid'] is True and not event['errors']
                and not event['source_validation_errors'] and event['service_reason']==PROOF
                and event[FIELD]==proof and isinstance(digest,str) and len(digest)==64
                and set(digest)<=set('0123456789abcdef')
                and plan['path_constraints']==message_to_ordereddict(constraint(report[IK]['goal']))
                and (report['success'] is False and bool(reasons) and report['reason']=='; '.join(reasons)
                     if rejected else not reasons))
    except (KeyError,ValueError,TypeError,AttributeError,IndexError):
        return False


def retime_constraints(node, step, request):
    if not getattr(node,'enable_low_attitude_transfer',False) or request.phase!='ATTACHED_TRANSFER':
        return None
    from .calibrated_suffix import STEP
    from .grip_compare_prefix import STEP as PREFIX, constraints
    from rosidl_runtime_py.set_message import set_message_fields
    operation=node.private_loaded_execution
    if operation is None or operation.audit['preview_passed'] is not True:
        raise ValueError('low-attitude retiming needs a checked calibrated transfer')
    if step==PREFIX and getattr(node,'grip_compare_prefix',None):
        expected=constraints(node.grip_compare_prefix)
        set_message_fields(request.path_constraints,deepcopy(expected))
        return expected
    if step!=STEP:
        raise ValueError('low-attitude retiming needs a checked calibrated transfer')
    transfer=operation.audit['checks'][0]
    if not checked(transfer,node.private_prediction_events):
        raise ValueError('low-attitude retiming lost the original checked request')
    event=node.private_prediction_events[transfer['private_prediction_sequence']-1]
    expected=deepcopy(event['request']['motion_plan_request']['path_constraints'])
    set_message_fields(request.path_constraints,deepcopy(expected))
    return expected


def readback_errors(task, enabled):
    try:
        if task.get('enable_low_attitude_transfer',False) is not enabled:
            raise ValueError('requested and effective options differ')
        events=task.get('private_prediction_events',[])
        if not enabled and any(e.get('service')==SERVICE for e in events):
            raise ValueError('unrequested low-attitude service evidence')
        if enabled and task.get('final_state')=='SUCCESS' and not any(e.get('service')==SERVICE for e in events):
            raise ValueError('low-attitude transfer was not evaluated')
        rows=list(task.get('grasp_candidate_prevalidation_results',[]))
        rows.extend(a['forward'] for s in task.get('open_reverse_branch_audits',[])
                    for a in s['attempts'] if a.get('forward') is not None)
        audit=task.get('calibrated_suffix_audit')
        checks=[c for r in rows for c in (r.get('loaded_path_checks') or [])]
        checks+=audit['checks'] if audit else []
        for c in checks:
            if c['stage']!='transfer' or 'private_prediction_sequence' not in c:
                continue
            seq=c['private_prediction_sequence']
            if type(seq) is not int or not 1<=seq<=len(events):
                raise ValueError('bad transfer prediction index')
            event=events[seq-1]
            if (event.get('service')==SERVICE)!=enabled:
                raise ValueError('transfer bypassed the requested attitude route')
            if enabled and event['source_acquisition_report']['valid'] and not checked(c,events,rejected=not c['success']):
                raise ValueError('low-attitude transfer proof or bound differs')
        for event in task.get('arm_timing_events',[]):
            if enabled and event['phase']=='ATTACHED_TRANSFER' and event['controller_commanded']:
                from .calibrated_bridge_probe import STEP as BRIDGE, TAIL, verify_record
                if event['step'] in (BRIDGE,TAIL):
                    verify_record(task,audit)
                    continue
                from .grip_compare_prefix import STEP as PREFIX, constraints
                seq=audit['checks'][0]['private_prediction_sequence']
                expected=(constraints(task['grip_compare_prefix']) if event['step']==PREFIX else
                          events[seq-1]['request']['motion_plan_request']['path_constraints'])
                if (event.get('path_constraints_checked') is not True
                        or event.get('low_attitude_constraints')!=expected):
                    raise ValueError('controller transfer bypassed the preview attitude constraint')
        return []
    except (KeyError,ValueError,TypeError,AttributeError,IndexError) as error:
        return ['low-attitude transfer: '+str(error)]
