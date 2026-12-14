"""Deadline-bounded held observation after private trajectory validation."""
from copy import deepcopy
from contextlib import contextmanager, nullcontext
from functools import lru_cache
import gc
from math import isfinite
from time import monotonic_ns, thread_time_ns

from .attachment_calibration import event_errors
from .execution_scene_readback import snapshot_errors
from .held_state_window import (
    ContactContinuityError, DEADLINE_NS, IncompleteWindow, calibrated_attachment_evidence, coherent_snapshot, decode_receipts,
)
from . import held_clock_reacquisition as reacquire
from .joint_refusal import check_reading
from .outside_handoff import check_expired_entry, check_progress, moving_sample, transfer_clock_entry_allowed
from .outside_scene_handoff import ORIGIN_CLOCK_STEP_NS, SceneAgreement, replay_scene, within
from .payload_contact_session import scene_dict_snapshot
from .shared_payload_contact import phase_acm, phase_errors
from .start_scene_admission import JointReadbackError, NAMES
from .velocity_limited_descent import ExpiredHandoffFeedback, check_feedback, measured_state, verify_start

STEP = 'cartesian_pre_place_transfer_stage_2_of_4'
FIRST_TRANSFER = 'cartesian_pre_place_transfer_stage_1_of_4'
TRANSFER_MONITOR_POLICY = 'owned_transfer_monitor_alignment_v1'
TRANSFER_PUBLICATION_POLICY = 'owned_transfer_single_publication_request_v1'
COLD_TRANSFER_PUBLICATION_POLICY = 'owned_transfer_cold_monitor_publication_request_v1'
COLD_TRANSFER_RETRY_POLICY = 'owned_transfer_cold_monitor_retry_v1'
STALE_LIFT_RETRY_POLICY = 'owned_transfer_stale_lift_monitor_retry_v1'
COLD_TRANSFER_RETRY = 'phase_monitor_publication_retry'
# The guarded MoveGroup monitor publishes at 20 Hz; leave an observation window after one repeat.
COLD_RETRY_INTERVAL_NS = 50_000_000
COLD_RETRY_RESERVE_NS = 25_000_000
TRANSFER_PUBLICATION_SERVICE = '/move_group/request_held_transfer_scene_publication'
TRANSFER_MONITOR_COMPONENTS = frozenset(('world', 'attached', 'acm'))
STOP = 'late held-state diagnostic: no dispatch'
DRIFT = 'observed payload drift exceeds held-state limits'
HELD_ENTRY_POLICY = 'guarded_flat_pad_entry_wait_v1'
CLOCK_ENTRY = 'one_step_joint_clock_lead'
HELD_ENTRY_FIELDS = ('enable_held_dispatch', 'use_scene_origin', 'compact_held_read',
                     'batched_held_tail', 'held_gc_boundary', 'fixed_pad_diagnostic')
PUBLISHERS = {
    'contact': ('/gazebo/target_cube/contacts', 'gazebo_bridge', 'ros_gz_interfaces/msg/Contacts'),
    'pose': ('/gazebo/target_pose_acquired', 'gazebo_acquisition_pose_bridge', 'geometry_msgs/msg/TransformStamped'),
}


def publishers(node):
    result = {}
    for kind, (topic, owner, type_) in PUBLISHERS.items():
        endpoints = node.get_publishers_info_by_topic(topic)
        if len(endpoints) != 1:
            raise ValueError(f'{kind} does not have one publisher: {len(endpoints)}')
        ep = endpoints[0]
        if (ep.node_name, ep.node_namespace, ep.topic_type) != (owner, '/', type_):
            raise ValueError(f'{kind} publisher does not match the registered bridge')
        result[kind] = bytes(ep.endpoint_gid).hex()
    return result


def calibration_event(events, expected):
    found = [item for item in events if 'calibration' in item]
    if (len(found) != 1 or event_errors(found[0])
            or found[0]['calibration']['measured_object_in_hand_pose'] != expected):
        raise ValueError('missing or inconsistent original attachment calibration')
    return found[0]


def newer_pose_stamps(raw,window,primary_stamp,latest_joint_stamp):
    """Do not skip any source-acquired poses bracketed by the stationary feedback."""
    return [pose['stamp_ns'] for pose in raw['poses'] if window <= pose['wall_ns'] <= raw['read_ns']
            and primary_stamp < pose['stamp_ns'] <= latest_joint_stamp]


def check_stationary_restart(initial, moving, observed_ns, began_ns):
    check_feedback(initial)
    if (not began_ns <= observed_ns <= began_ns+DEADLINE_NS or moving['joint'] not in NAMES[7:]
            or len(moving['velocities'])!=9 or not all(map(isfinite,moving['velocities']))
            or moving['stamp_ns'] <= initial['stamp_ns'] or not within(initial['positions'],moving['positions'])
            or not all(0<=moving[k]<=DEADLINE_NS/1e9 for k in ('header_age_s','receipt_age_s'))
            or any(abs(v)>.02 for v in moving['velocities'][:7])
            or abs(moving['velocities'][NAMES.index(moving['joint'])])<=.002):
        raise ValueError('cannot reacquire after arm motion or inconsistent finger feedback')


def check_held_entry_discard(row, entry):
    old = entry['discarded']
    at = entry['discarded_at_ns']
    began = row['began_ns']
    if (type(at) is not int or not began <= at <= began+DEADLINE_NS or row['started'] != began/1e9
            or row['commands'] != 0
            or type(entry['scene_revision']) is not int or entry['scene_revision'] < 0):
        raise ValueError('expired held entry did not precede the original window')
    if entry.get('kind') == CLOCK_ENTRY:
        check_reading(old, 'initial joints are future-dated')
        if (old['age_ns'] != -ORIGIN_CLOCK_STEP_NS
                or not row['started'] <= entry['received_monotonic_s'] <= at/1e9):
            raise ValueError('clock lead is not a one-step receipt inside the original hold')
    else:
        if 'kind' in entry or not old['received_monotonic_s'] < row['started']:
            raise ValueError('expired held entry did not precede the original window')
        check_expired_entry(old, at/1e9, row['started'])


def check_held_entry_replacement(row, entry, feedback):
    old = entry['discarded']
    verify_start(feedback, row['path_start'])
    old_ros_s = old['now_ns']/1e9 if entry.get('kind') == CLOCK_ENTRY else old['ros_now_s']
    if (not entry['discarded_at_ns']/1e9 < feedback['received_monotonic_s']
            <= feedback['observed_monotonic_s'] <= (row['began_ns']+DEADLINE_NS)/1e9
            or feedback['ros_now_s'] < old_ros_s
            or abs(feedback['observed_monotonic_s']-feedback['received_monotonic_s']-feedback['receipt_age_s'])>1e-8
            or abs(feedback['ros_now_s']-feedback['stamp_ns']/1e9-feedback['header_age_s'])>1e-8):
        raise ValueError('held replacement did not arrive within the original window')
    if entry.get('kind') == CLOCK_ENTRY:
        if feedback['stamp_ns'] <= old['stamp_ns']:
            raise ValueError('clock-lead replacement did not advance beyond the discarded sample')
    else:
        check_progress(old['positions'], old['stamp_ns'], feedback['stamp_ns'], feedback['positions'])


def held_entry_enabled(task):
    return all(task.get(name) is True for name in HELD_ENTRY_FIELDS)


def matched_scene_anchor(row):
    if not row['scene_reads'] or 'accepted' not in row:
        raise ValueError('missing retained scene agreement')
    last = row['scene_reads'][-1]
    if last['status']!='MATCHED' or last['after']!=row['accepted']:
        raise ValueError('retained scene does not bind matched feedback')
    verify_start(row['accepted'], row['path_start'])
    return dict(sequence=last['sequence'],stamp_ns=row['accepted']['stamp_ns'],checked=last['checked'])


def check_midwindow_clock_discard(row, gap):
    check_held_entry_discard(row, gap)
    stable = row['stable']
    verify_start(stable, row['path_start'])
    raw = gap['joint']
    retained = gap.get('retained_scene')
    if retained is None:
        permitted_step = row['step'].startswith('cartesian_place_descent_stage_')
    else:
        from .held_dispatch import loaded_phase
        permitted_step = (loaded_phase(row['step']) == row['phase'] and
                          row['phase'] in ('ATTACHED_TRANSFER','ATTACHED_DESCENT'))
        if (retained != matched_scene_anchor(row) or gap['scene_reads'] != len(row['scene_reads'])
                or not row['started'] <= retained['checked'] < gap['received_monotonic_s']
                or retained['stamp_ns'] >= gap['discarded']['stamp_ns']
                or not within(row['accepted']['positions'],stable['positions'])):
            raise ValueError('post-scene clock wait does not retain the earlier matched scene')
    if (gap['kind'] != CLOCK_ENTRY or not permitted_step
            or row.get('fresh_held_entry') is not None or row.get('restart') is not None
            or not row['started'] <= stable['received_monotonic_s'] < gap['received_monotonic_s']
            or not stable['stamp_ns'] < gap['discarded']['stamp_ns'] == raw['stamp_ns']
            or not stable['ros_now_s'] <= gap['discarded']['now_ns']/1e9
            or raw['received_ns']/1e9 != gap['received_monotonic_s']
            or len(raw['positions']) != 9 or len(raw['velocities']) != 9
            or not all(map(isfinite, raw['positions']+raw['velocities']))
            or any(abs(v) > limit for v,limit in zip(raw['velocities'],[.02]*7+[.002]*2))
            or not within(raw['positions'], stable['positions'])):
        raise ValueError('mid-window clock lead differs from stationary joint history')
    if (type(gap['reads']) is not int or not 0 < gap['reads'] <= row['reads']
            or type(gap['scene_reads']) is not int or not 0 <= gap['scene_reads'] <= len(row['scene_reads'])):
        raise ValueError('mid-window clock lead does not bind prior reads')


def check_midwindow_replacement(row, gap, feedback):
    check_held_entry_replacement(row, gap, feedback)
    if (not within(feedback['positions'], row['stable']['positions'])
            or not within(feedback['positions'], gap['joint']['positions'])):
        raise ValueError('mid-window clock replacement drifted from the stationary hold')


def replay_midwindow_clock(row, task):
    gap = row.get('midwindow_clock')
    if gap is None:
        return
    if (not held_entry_enabled(task) or row.get('held_entry_policy') != HELD_ENTRY_POLICY
            or row.get('scene_endpoint') != '/move_group/read_scene_origin'):
        raise ValueError('unexpected mid-window clock wait')
    check_midwindow_clock_discard(row, gap)
    discarded = gap['discarded_at_ns']
    if (discarded > row['ended_ns'] or row.get('scene_revision', gap['scene_revision']) != gap['scene_revision']
            or any(read['sent'] > discarded/1e9 for read in row['scene_reads'][:gap['scene_reads']])):
        raise ValueError('mid-window clock lead did not preserve the prior scene')
    replacement = gap.get('replacement')
    if replacement is None:
        retained = gap.get('retained_scene') is not None
        if (row['status'] != 'REFUSED' or row.get('send') or ('accepted' in row and not retained)
                or row['reads'] != gap['reads'] or len(row['scene_reads']) != gap['scene_reads']
                or (retained and any(read['send_ns']>discarded for read in row['wire_reads']))):
            raise ValueError('held observation advanced while joint feedback was unconfirmed')
        return
    check_midwindow_replacement(row, gap, replacement)
    if (replacement['observed_monotonic_s'] > row['ended_ns']/1e9
            or any(read['sent'] < replacement['observed_monotonic_s']
                   for read in row['scene_reads'][gap['scene_reads']:])
            or any(discarded/1e9 < read['send_ns']/1e9 < replacement['observed_monotonic_s']
                   for read in row['wire_reads'])):
        raise ValueError('held reads advanced before confirmed replacement feedback')
    if ('accepted' in row and gap.get('retained_scene') is None
            and row['accepted']['stamp_ns'] < replacement['stamp_ns']):
        raise ValueError('scene agreement predates the confirmed replacement')


def replay_held_entry(row, task):
    entry = row.get('fresh_held_entry')
    policy = row.get('held_entry_policy')
    if policy is None and entry is None:
        return
    if (policy != HELD_ENTRY_POLICY or not held_entry_enabled(task)
            or row.get('scene_endpoint') != '/move_group/read_scene_origin'):
        raise ValueError('unexpected wait for fresh held-entry feedback')
    if entry is None:
        return
    check_held_entry_discard(row, entry)
    replacement = entry.get('replacement')
    if replacement is None:
        if (row['status'] != 'REFUSED' or row['reads'] or row['scene_reads'] or row['wire_reads']
                or row.get('send') or 'stable' in row):
            raise ValueError('held observation advanced without a fresh entry replacement')
        return
    check_held_entry_replacement(row, entry, replacement)
    initial = row['restart']['prior_stable'] if 'restart' in row else row['stable']
    received = replacement['received_monotonic_s']
    if (replacement != initial or replacement['observed_monotonic_s'] > row['ended_ns']/1e9
            or row.get('scene_revision', entry['scene_revision']) != entry['scene_revision']
            or any(read['sent'] < received for read in row['scene_reads'])
            or any(read['send_ns']/1e9 < received for read in row['wire_reads'])):
        raise ValueError('held read was not bound to the fresh replacement and unchanged scene')


def check_scene_request_feedback(fb, pose_stamp_ns, request_ns, ros_ns):
    if (type(request_ns) is not int or type(ros_ns) is not int
            or not 0 < pose_stamp_ns <= fb['stamp_ns']
            or not 0 <= ros_ns-fb['stamp_ns'] <= DEADLINE_NS
            or not 0 <= request_ns/1e9-fb['received_monotonic_s'] <= DEADLINE_NS/1e9):
        raise ValueError('first pose scene request lacks fresh bracketing feedback')


def monitored_transfer_scope(journal):
    parts = journal.scene_components
    if not TRANSFER_MONITOR_COMPONENTS <= parts.keys():
        return None
    return scene_dict_snapshot(dict(world=dict(collision_objects=list(parts['world'].values())),
               robot_state=dict(attached_collision_objects=list(parts['attached'].values())),
               allowed_collision_matrix=parts['acm']))


def monitor_is_only_previous_lift(expected, scope):
    if scope is None or snapshot_errors(expected, scope) != ['ACM entries or defaults differ']:
        return False
    prior = dict(expected, allowed_collision_matrix=phase_acm(
        expected['allowed_collision_matrix'], 'ATTACHED_LIFT'))
    return not snapshot_errors(prior, scope)


def monitor_publication_policy(expected, prior):
    missing = prior['missing_components']
    scope = prior['scope']
    if (type(prior['revision']) is int and prior['revision'] == 0 and prior.get('observed_components') == []
            and missing == sorted(TRANSFER_MONITOR_COMPONENTS) and scope is None and prior['errors'] == []):
        return COLD_TRANSFER_PUBLICATION_POLICY
    if not missing and prior['errors'] == ['ACM entries or defaults differ'] and monitor_is_only_previous_lift(expected, scope):
        return TRANSFER_PUBLICATION_POLICY
    return None


def _publication_retry_time(first, began, request_ns):
    policy={
        COLD_TRANSFER_PUBLICATION_POLICY:COLD_TRANSFER_RETRY_POLICY,
        TRANSFER_PUBLICATION_POLICY:STALE_LIFT_RETRY_POLICY,
    }.get(first.get('policy'))
    reply=first.get('reply') or {}
    acknowledged=reply.get('observed_ns')
    sent=first.get('request_ns')
    if (policy is not None and reply.get('acknowledged') is True
            and all(type(v) is int for v in (began,sent,acknowledged,request_ns))
            and began<=sent<=acknowledged<=request_ns-COLD_RETRY_INTERVAL_NS
            and request_ns+COLD_RETRY_RESERVE_NS<=began+DEADLINE_NS):
        return policy
    return None


def _publication_retry_due(row, owner, journal, at_ns):
    first=row.get('phase_monitor_publication_request')
    if (first is None or COLD_TRANSFER_RETRY in row
            or row.get('scene_reads') or 'phase_monitor_alignment' in row):
        return None
    policy=_publication_retry_time(first,row['began_ns'],at_ns)
    if policy==COLD_TRANSFER_RETRY_POLICY:
        if journal.scene_revision==row.get('phase_monitor_pending_revision')==0 and not journal.scene_components:
            return policy
    elif policy==STALE_LIFT_RETRY_POLICY:
        prior=first['prior_monitor']
        if (row.get('restart') is None and 'scene_revision' not in row
                and row.get('phase_monitor_last_deferral')==prior
                and journal.scene_revision==row.get('phase_monitor_pending_revision')==prior['revision']
                and monitor_publication_policy(owner,prior)==TRANSFER_PUBLICATION_POLICY
                and monitored_transfer_scope(journal)==prior['scope']):
            return policy
    return None


def _publication_intent(row, owner, prior, journal, sent, completed_request):
    policy=monitor_publication_policy(owner,prior)
    if policy is None or not row['began_ns']<=sent<=row['began_ns']+DEADLINE_NS:
        return None
    key='phase_monitor_publication_request'
    if key in row:
        if not completed_request:
            return None
        policy=_publication_retry_due(row,owner,journal,sent)
        if policy is None or prior!=row.get('phase_monitor_last_deferral'):
            return None
        key=COLD_TRANSFER_RETRY
        prior=dict(prior,checked_ns=sent)
    return key,dict(policy=policy,request_ns=sent,prior_monitor=deepcopy(prior))


def poll_scene_agreement(row, gate, fb, at_ns, journal, *, request_publication=None):
    align = row.get('held_entry_policy')==HELD_ENTRY_POLICY and row.get('step')==FIRST_TRANSFER
    if align and journal is None:
        raise ValueError('first transfer requires its observed scene journal')
    if journal is not None:
        revision = row.get('scene_revision')
        if revision is not None and revision != journal.scene_revision:
            row['scene_delta'] = journal.scene_delta(revision)
            raise ValueError('observed planning geometry changed during late scene read')
        if align and 'phase_monitor_alignment' not in row:
            pending = row.get('phase_monitor_pending_revision')
            if pending == journal.scene_revision:
                if request_publication is not None and _publication_retry_due(row,gate.owner,journal,at_ns):
                    request_publication(row['phase_monitor_last_deferral'])
                return
            scope = monitored_transfer_scope(journal)
            errors = [] if scope is None else snapshot_errors(gate.owner, scope) or phase_errors(scope,'ATTACHED_TRANSFER')
            if scope is None or errors:
                row['phase_monitor_pending_revision'] = journal.scene_revision
                # Retain the last rejected projection, without reparsing or logging on each poll.
                prior = row['phase_monitor_last_deferral'] = dict(revision=journal.scene_revision, checked_ns=at_ns,
                    missing_components=sorted(TRANSFER_MONITOR_COMPONENTS - journal.scene_components.keys()),
                    scope=scope, errors=errors)
                if journal.scene_revision == 0 and not journal.scene_components:
                    prior['observed_components'] = []
                row['waiting_for'] = 'observed attachment and ACM for committed transfer phase'
                if (request_publication is not None and 'phase_monitor_publication_request' not in row
                        and monitor_publication_policy(gate.owner, prior) is not None):
                    request_publication(prior)
                return
            row['phase_monitor_alignment'] = dict(policy=TRANSFER_MONITOR_POLICY, scope=scope,
                revision=journal.scene_revision, checked_ns=at_ns, waited=pending is not None)
            row.pop('phase_monitor_pending_revision', None)
        row.setdefault('scene_revision', journal.scene_revision)
    if reacquire.FIELD in row:
        reacquire.cap_scene_poll(row,gate,at_ns/1e9)
    if gate.poll(fb, at_ns/1e9):
        row['accepted'] = fb


def replay_phase_monitor_alignment(row, task):
    proof=row.get('phase_monitor_alignment')
    required=row.get('step')==FIRST_TRANSFER and held_entry_enabled(task)
    publication=row.get('phase_monitor_publication_request')
    retry=row.get(COLD_TRANSFER_RETRY)
    if retry is not None and publication is None:
        raise ValueError('scene publication retry lacks the original request')
    if not required and proof is None and publication is None:
        return
    reads=row.get('restart',{}).get('discarded_scene_reads',[])+row.get('scene_reads',[])
    if publication is not None:
        if (not required or row.get('held_entry_policy')!=HELD_ENTRY_POLICY or row.get('phase')!='ATTACHED_TRANSFER'
                or publication['policy'] not in (TRANSFER_PUBLICATION_POLICY,COLD_TRANSFER_PUBLICATION_POLICY)):
            raise ValueError('unexpected authoritative scene publication request')
        event,=[e for e in task['payload_contact_events'] if e['sequence']==row['scene_owner_sequence']
                and e['phase']=='ATTACHED_TRANSFER' and e['apply_acknowledged'] is True and not e['errors']]
        prior=publication['prior_monitor']
        sent=publication['request_ns']
        bound=min(row['began_ns']+DEADLINE_NS,row['ended_ns'])
        if (snapshot_errors(event['expected'],event['observed'])
                or publication['policy'] != monitor_publication_policy(event['expected'],prior)
                or not all(type(t) is int for t in (sent,prior['checked_ns'],prior['revision']))
                or not row['began_ns']<=prior['checked_ns']<=sent<=bound
                or prior['revision']<0 or any(r['sent']<sent/1e9 for r in reads)
                or (proof is not None and (proof['checked_ns']<sent or proof['revision']<=prior['revision']))):
            raise ValueError('scene publication request lacks a timely, bound monitor deferral')
        if publication['policy'] == COLD_TRANSFER_PUBLICATION_POLICY:
            if ((proof is None and (row.get('status') != 'REFUSED' or row.get('commands') != 0 or row.get('send')))
                    or (proof is not None and proof.get('waited') is not True)):
                raise ValueError('cold scene publication did not wait for an actual monitored phase')
        reply=publication.get('reply')
        if reply is not None and (type(reply['acknowledged']) is not bool or type(reply['observed_ns']) is not int
                or not sent<=reply['observed_ns']<=bound):
            raise ValueError('scene publication reply is outside the original deadline')
        if retry is not None:
            second=retry['request_ns']; updated=retry['prior_monitor']; response=retry.get('reply')
            expected_retry=_publication_retry_time(publication,row['began_ns'],second)
            if (expected_retry is None or retry['policy']!=expected_retry
                    or (expected_retry==STALE_LIFT_RETRY_POLICY and row.get('restart') is not None)
                    or updated!=dict(prior,checked_ns=second) or second>bound
                    or any(r['sent']<second/1e9 for r in reads)
                    or (proof is not None and (proof['checked_ns']<second or proof['revision']<=updated['revision']))
                    or (response is not None and (type(response['acknowledged']) is not bool
                        or type(response['observed_ns']) is not int or not second<=response['observed_ns']<=bound))):
                raise ValueError(('cold' if publication['policy']==COLD_TRANSFER_PUBLICATION_POLICY else 'stale lift')
                                 +' publication retry was not one bounded request from the same monitor scope')
            if (expected_retry==STALE_LIFT_RETRY_POLICY
                    and ((proof is None and (row.get('status')!='REFUSED' or row.get('commands')!=0 or row.get('send')))
                         or (proof is not None and proof.get('waited') is not True))):
                raise ValueError('stale lift publication retry did not wait for an actual monitored phase')
    if proof is None:
        if required and reads:
            raise ValueError('first transfer scene read lacks monitored phase alignment')
        return
    if not required or row.get('held_entry_policy')!=HELD_ENTRY_POLICY or row.get('phase')!='ATTACHED_TRANSFER':
        raise ValueError('unexpected monitored transfer alignment')
    owner,=[e['expected'] for e in task['payload_contact_events'] if e['sequence']==row['scene_owner_sequence']
            and e['phase']=='ATTACHED_TRANSFER' and e['apply_acknowledged'] is True and not e['errors']]
    checked=proof['checked_ns']; revision=proof['revision']
    if (proof['policy']!=TRANSFER_MONITOR_POLICY or type(proof['waited']) is not bool
            or type(revision) is not int or revision<0 or revision!=row['scene_revision']
            or type(checked) is not int or not row['began_ns']<=checked<=min(row['began_ns']+DEADLINE_NS,row['ended_ns'])
            or any(r['sent']<checked/1e9 for r in reads)
            or snapshot_errors(owner,proof['scope']) or phase_errors(proof['scope'],'ATTACHED_TRANSFER')):
        raise ValueError('monitored transfer alignment differs from its bound phase, revision or time')


def replay_inline_scene_request(row, task):
    inline = row.get('inline_scene_request')
    if inline is None:
        return
    if (not held_entry_enabled(task) or row.get('held_entry_policy') != HELD_ENTRY_POLICY
            or row.get('scene_endpoint') != '/move_group/read_scene_origin'):
        raise ValueError('unexpected inline scene request')
    at = inline['request_ns']
    first = row['scene_reads'][0]
    check_scene_request_feedback(first['before'], row['pose_ready'], at, inline['ros_ns'])
    if (not row['began_ns'] <= at <= min(row['ended_ns'], row['began_ns']+DEADLINE_NS)
            or first['sent'] != at/1e9
            or not any(w['client_observed_ns'] <= at for w in row['wire_reads'])):
        raise ValueError('inline scene request is not bound to the original held read and deadline')


@contextmanager
def defer_cyclic_gc():
    """Keep cyclic collection out of one synchronous aperture callback, not the executor."""
    was_enabled=gc.isenabled()
    if was_enabled:gc.disable()
    try:
        yield
    finally:
        if was_enabled:gc.enable()
        else:gc.disable()


def prepare_gc_boundary(node):
    operation=getattr(node,'arm_action_operation',None)
    if operation is not None and not operation.finished:
        raise ValueError('cannot prepare the GC boundary while an arm action is live')
    node.computation_budget.check()
    # A full scan here starves the same executor that must drain contact batches.
    scope={name:getattr(node,name,False) for name in HELD_ENTRY_FIELDS}
    generation=0 if held_entry_enabled(scope) else 2
    start=monotonic_ns();cpu=thread_time_ns()
    collected=gc.collect(generation)
    end=monotonic_ns();used=thread_time_ns()-cpu
    node.computation_budget.check()
    return dict(start_ns=start,end_ns=end,thread_cpu_ns=used,collected=collected,generation=generation)


def capture(node, timing_event, path_start, failed, *, trajectory=None, ready=None):
    from rclpy.clock import Clock, ClockType
    from rclpy.time import Time
    from std_srvs.srv import Trigger
    from tf2_ros import TransformException
    from .held_dispatch import Permit, faults_precede_window, loaded_phase, tail_issuer
    from .held_hand_fk import POLICY as HAND_FK, bracket, world_hand

    guarded = ready is not None
    entry_enabled = guarded and held_entry_enabled({name: getattr(node, name, False) for name in HELD_ENTRY_FIELDS})
    step = timing_event['step'] if guarded else STEP
    phase = loaded_phase(step)
    journal = node.held_dispatch_inputs if guarded else None

    gc_boundary=guarded and getattr(node,'held_gc_boundary',False)
    gc_preparation=prepare_gc_boundary(node) if gc_boundary else None
    batched=guarded and getattr(node,'batched_held_tail',False)
    with journal.tail_lock if batched else nullcontext():
        receipt=journal.refresh_tail() if batched else None
        began = receipt['captured_ns'] if receipt is not None else monotonic_ns()
        tail_revision = journal.tail_fault_revision if batched else None
    trace=getattr(node,'held_executor_trace',None)
    if trace is not None:
        from .hand_effort_runtime import HELD_WINDOW_STAGE
        trace=trace if entry_enabled and step==HELD_WINDOW_STAGE else None
        if trace is not None:
            trace.open_window(began)
    session = node.payload_contact_session
    owner, sequence = deepcopy(session.expected), session.events[-1]['sequence']
    expected = deepcopy(node.candidate['object_in_hand_pose'])
    calibrated = calibration_event(session.events, expected)
    key = 'late_held_dispatch' if guarded else 'late_held_diagnostic'
    row = timing_event[key] = dict(step=step, phase=phase,
        began_ns=began, started=began/1e9, status='PENDING', commands=0, scene_reads=[], joint_motion=[],
        expected_in_hand=expected, calibration_sequence=calibrated['sequence'], path_start=list(path_start), polls=0, reads=0)
    if gc_boundary:row['gc_preparation']=gc_preparation
    if entry_enabled:row['held_entry_policy']=HELD_ENTRY_POLICY
    if guarded:
        row['trajectory_sha256'] = timing_event['outside_final_trajectory_sha256']
        row['pose_fault_revision'] = journal.pose_fault_revision
        row['joint_fault_revision'] = journal.joint_fault_revision
        row['hand_pose_method'] = HAND_FK
        if batched:
            row.update(tail_issuer=tail_issuer(node),tail_fault_revision=tail_revision)
            if receipt is not None:
                from .held_tail_receiver import clock_id
                row.update(tail_window_snapshot=receipt,clock_issuer=clock_id(node))
    gate = SceneAgreement(node, row, owner, allow_clock_confirmation=entry_enabled)
    client = node.late_held_reader_client
    compact = getattr(node,'compact_held_read',False)
    row['wire_reads'] = []
    timer = future = None
    publication_future = None
    publication_client = (getattr(node,'transfer_scene_publication_client',None)
                          if entry_enabled and step==FIRST_TRANSFER else None)
    sent_ns = None
    decoded = None
    finished = False

    def request_publication(prior):
        nonlocal publication_future
        committed=session.events[-1]
        if (publication_client is None or not owner_still()
                or not publication_client.service_is_ready()
                or committed['phase']!='ATTACHED_TRANSFER' or committed['sequence']!=sequence
                or committed['apply_acknowledged'] is not True or committed['errors']
                or snapshot_errors(owner,committed['observed'])):
            return
        intent=_publication_intent(row,owner,prior,journal,monotonic_ns(),
                                   publication_future is not None and publication_future.done())
        if intent is None:
            return
        key, record=intent
        row[key]=record
        publication_future=publication_client.call_async(Trigger.Request())

    def owner_still():
        return (node.active and node.payload_contact_session is session and not session.busy
                and session.phase == phase and session.expected == owner
                and session.events[-1]['sequence'] == sequence and node.candidate['object_in_hand_pose'] == expected)

    def observe_pose(snapshot):
        evidence = {}
        stamp = snapshot['pose_stamp_ns']
        if guarded:
            from .outside_route import model
            samples = bracket(journal.joints,stamp)
            read = monotonic_ns()
            base = calibrated['calibration']['observation']['fk_sampling']['response_poses'][1]
            hand = world_hand(samples,stamp,began=began,read=read,latest=row['latest'],stable=row['stable'],
                              base=base,fk=model(node).fk)
            evidence['measured_hand_fk'] = dict(policy=HAND_FK,samples=samples,read_ns=read,
                model_sha256=node.start_scene_admission['robot_description_sha256'])
        else:
            tf = node.tf_buffer.lookup_transform('world', 'panda_hand', Time(nanoseconds=stamp))
            if tf.header.stamp.sec*10**9 + tf.header.stamp.nanosec != stamp or tf.child_frame_id != 'panda_hand':
                raise ValueError('hand transform not at acquired pose stamp')
            hand = dict(frame_id=tf.header.frame_id,
                position={k:getattr(tf.transform.translation, k) for k in 'xyz'},
                orientation={k:getattr(tf.transform.rotation, k) for k in 'xyzw'})
        attach = calibrated_attachment_evidence(snapshot, hand, calibrated['calibration'])
        return dict(snapshot=snapshot, hand_world=hand, hand_stamp_ns=stamp, attachment=attach,**evidence)

    def stop(status, reason):
        nonlocal finished
        finished = True
        row.update(status=status, reason=reason, ended_ns=monotonic_ns())
        if trace is not None:
            trace.close_window(row['ended_ns'])
        gate.close()
        if future is not None and not future.done():
            client.remove_pending_request(future)
        if publication_future is not None and not publication_future.done():
            publication_client.remove_pending_request(publication_future)
        if timer is not None:
            timer.cancel()
            node.destroy_timer(timer)
        if node.active and status != 'READY':
            failed(('late held dispatch refused' if guarded else STOP) + ': ' + reason)

    def poll_once():
        nonlocal future,gate,sent_ns,decoded
        if finished:
            return
        try:
            node.computation_budget.check()
            now = monotonic_ns()
            row['polls'] += 1
            if not 0 <= now-began <= DEADLINE_NS:
                raise ValueError('150 ms deadline: ' + row.get('waiting_for', 'stationary joints'))
            publication = row.get(COLD_TRANSFER_RETRY) or row.get('phase_monitor_publication_request')
            if publication_future is not None and publication_future.done() and 'reply' not in publication:
                response=publication_future.result()
                publication['reply']=dict(observed_ns=now,acknowledged=response is not None and response.success)
            if not owner_still():
                raise ValueError('payload phase, model or ownership changed')
            if guarded and journal.pose_fault_revision != row['pose_fault_revision']:
                raise ValueError('opposite, duplicated or invalid pose arrived during observation')
            if guarded and journal.joint_fault_revision != row['joint_fault_revision']:
                raise ValueError('joint history changed identity or time order during hold')
            if 'tail_issuer' in row:
                journal.refresh_tail()
                if monotonic_ns()-began>DEADLINE_NS:
                    raise ValueError('150 ms deadline: independent tail refresh')
                revision,faults=journal.tail_fault_snapshot(row['tail_fault_revision'])
                row['tail_faults']=faults
                if not faults_precede_window(faults,began,row['tail_fault_revision'],revision):
                    bad=next((f for f in faults if f['native_cut_ns'] is None or f['native_cut_ns']>=began),None)
                    raise ValueError('independent tail delivery failed during hold: '+(bad['reason'] if bad else 'unbound fault history'))
            if 'publishers' not in row:
                row['publishers'] = publishers(node)
            entry = row.get('fresh_held_entry')
            pending_entry = entry is not None and 'replacement' not in entry
            clock_gap = row.get('midwindow_clock')
            recovery = row.get(reacquire.FIELD)
            pending_recovery = recovery is not None and 'replacement' not in recovery
            pending_clock_gap = clock_gap is not None and 'replacement' not in clock_gap
            if recovery is not None and journal.scene_revision != recovery['scene_revision']:
                raise ValueError('planning geometry changed during held clock reacquisition')
            if pending_recovery:
                if node.get_clock().now().nanoseconds < recovery['discarded_refusal']['now_ns']:
                    raise ValueError('simulation clock regressed during held clock reacquisition')
                if node.latest_joint_state_received_monotonic_s <= recovery['discarded_ns']/1e9:
                    return
            if pending_clock_gap:
                if journal.scene_revision != clock_gap['scene_revision']:
                    raise ValueError('planning geometry changed during mid-window clock wait')
                if node.get_clock().now().nanoseconds < clock_gap['discarded']['now_ns']:
                    raise ValueError('joint observation clock regressed during mid-window wait')
                if node.latest_joint_state_received_monotonic_s <= clock_gap['discarded_at_ns']/1e9:
                    return
            if entry is not None and journal.scene_revision != entry['scene_revision']:
                raise ValueError('planning geometry changed after the discarded held entry')
            if pending_entry and entry.get('kind') == CLOCK_ENTRY and (
                    node.get_clock().now().nanoseconds < entry['discarded']['now_ns']):
                raise ValueError('joint observation clock regressed after the discarded held entry')
            if pending_entry and node.latest_joint_state_received_monotonic_s <= entry['discarded_at_ns']/1e9:
                return
            try:
                _, fb = measured_state(node, report_expired=entry_enabled)
            except ExpiredHandoffFeedback as err:
                if (recovery is not None or not entry_enabled or entry is not None or row['polls'] != 1
                        or row['scene_endpoint'] != '/move_group/read_scene_origin'):
                    raise
                candidate = dict(discarded=deepcopy(err.feedback), discarded_at_ns=monotonic_ns(),
                                 scene_revision=journal.scene_revision)
                check_held_entry_discard(row, candidate)
                row['fresh_held_entry'] = candidate
                row['waiting_for'] = 'first fresh stationary feedback after expired entry'
                return
            except JointReadbackError as err:
                if err.witness is not None:
                    row['last_joint_refusal'] = deepcopy(err.witness)
                if recovery is not None:
                    raise
                if (entry_enabled and entry is None and err.reason == 'future_joint_stamp'
                        and isinstance(err.witness,dict) and err.witness.get('age_ns') == -ORIGIN_CLOCK_STEP_NS
                        and row['scene_endpoint'] == '/move_group/read_scene_origin'
                        and 'stable' not in row and not row['reads'] and not row['scene_reads']
                        and not row['joint_motion']
                        and node.latest_joint_state_received_monotonic_s >= row['started']):
                    candidate = dict(kind=CLOCK_ENTRY,discarded=deepcopy(err.witness),discarded_at_ns=monotonic_ns(),
                                     scene_revision=journal.scene_revision,
                                     received_monotonic_s=node.latest_joint_state_received_monotonic_s)
                    check_held_entry_discard(row, candidate)
                    row['fresh_held_entry'] = candidate
                    row['waiting_for'] = 'new stationary joints after one-step clock lead'
                    return
                after_scene_match = ('accepted' in row and
                    journal.scene_revision == row.get('scene_revision') and
                    loaded_phase(step) in ('ATTACHED_TRANSFER','ATTACHED_DESCENT'))
                before_scene_match = 'accepted' not in row and step.startswith('cartesian_place_descent_stage_')
                if (entry_enabled and entry is None and clock_gap is None
                        and err.reason == 'future_joint_stamp' and isinstance(err.witness,dict)
                        and err.witness.get('age_ns') == -ORIGIN_CLOCK_STEP_NS
                        and (after_scene_match or before_scene_match)
                        and row['scene_endpoint'] == '/move_group/read_scene_origin'
                        and 'stable' in row and 'restart' not in row
                        and row['reads'] and journal.joints):
                    candidate = dict(kind=CLOCK_ENTRY, discarded=deepcopy(err.witness),
                        discarded_at_ns=monotonic_ns(), scene_revision=journal.scene_revision,
                        received_monotonic_s=node.latest_joint_state_received_monotonic_s,
                        joint=deepcopy(journal.joints[-1]), reads=row['reads'],
                        scene_reads=len(row['scene_reads']))
                    # Keep the matched authority read, but never use the future joint sample.
                    if after_scene_match:
                        candidate['retained_scene']=matched_scene_anchor(row)
                    check_midwindow_clock_discard(row, candidate)
                    row['midwindow_clock'] = candidate
                    row['waiting_for'] = 'new stationary joints after mid-window clock lead'
                    return
                policy = None
                protected_transfer = False
                if entry_enabled and err.reason == 'future_joint_stamp' and isinstance(err.witness,dict) and journal.joints:
                    protected_transfer = (getattr(node,'require_scene_handoff',False) is True
                        and getattr(node,'settled_transfer_handoff',False) is True
                        and transfer_clock_entry_allowed(getattr(node,'qualified_python_success_path',None),
                            getattr(node,'use_scene_origin',False),getattr(node,'enable_held_dispatch',False),
                            phase,step,getattr(node,'arm_timing_events',[])))
                    policy = reacquire.proposed(row,scene=getattr(node,'fixed_pad_scene',''),future=future,
                                               decoded=decoded,scene_future=getattr(gate,'future',None),
                                               refusal=err.witness,protected_transfer=protected_transfer)
                if policy is not None:
                    reject = dict(policy=policy,scene=node.fixed_pad_scene,discarded_ns=monotonic_ns(),
                        discarded_refusal=deepcopy(err.witness),discarded_joint=deepcopy(journal.joints[-1]),
                        prior={key:row[key] for key in reacquire.RAW_FIELDS},
                        scene_revision=journal.scene_revision,source_ids=reacquire.source_ids(node),
                        prior_private_reads=row['reads'])
                    if policy == reacquire.PENDING_POLICY:
                        if row['scene_revision'] != journal.scene_revision:
                            raise ValueError('planning geometry changed before discarding pending scene evidence')
                        reject.update(discarded_scene_request=deepcopy(row['scene_reads'][0]),
                            discarded_inline_request=deepcopy(row['inline_scene_request']),
                            discarded_pose_ready=row['pose_ready'],scene_owner_sequence=row['scene_owner_sequence'])
                    if reject['discarded_joint']['received_ns']/1e9 != node.latest_joint_state_received_monotonic_s:
                        raise ValueError('discarded joint receipt differs from the live sample')
                    reacquire.check_discard(row,reject,protected_transfer=protected_transfer)
                    if policy == reacquire.PENDING_POLICY:
                        gate.close()
                        if gate.future is not None:
                            raise ValueError('discarded scene reader still owns a reply')
                        del row['pose_ready'],row['inline_scene_request']
                        gate = SceneAgreement(node,row,owner,allow_clock_confirmation=entry_enabled)
                        reacquire.prepare_gate(row,gate,reject)
                    for key in reacquire.RAW_FIELDS:
                        del row[key]
                    # Do not carry private or scene observations across the invalidated read.
                    decoded = sent_ns = None
                    row[reacquire.FIELD] = reject
                    row['waiting_for'] = 'new stationary joints before fresh private held read'
                    return
                if pending_entry or clock_gap is not None or err.reason != 'moving_joint':
                    raise
                moving = moving_sample(node, err)
                if any(abs(v) > .02 for v in moving['velocities'][:7]):
                    raise ValueError('arm moving during held observation') from err
                if 'stable' in row:
                    if not guarded or 'restart' in row:
                        raise
                    restarted = monotonic_ns()
                    check_stationary_restart(row['stable'],moving,restarted,began)
                    if 'scene_revision' in row and row['scene_revision']!=journal.scene_revision:
                        raise ValueError('planning geometry changed before reacquisition')
                    gate.close()
                    if future is not None and not future.done():
                        client.remove_pending_request(future)
                    future = None
                    row['restart'] = dict(at_ns=restarted,moving=moving,prior_stable=row['stable'],
                                          discarded_scene_reads=row['scene_reads'],commands=0)
                    for key in ('stable','accepted','pose_ready','snapshot','hand_world','hand_stamp_ns','attachment',
                                'raw','evidence','latest','anchor','pose_seen_through_ns','followup','measured_hand_fk',
                                'inline_scene_request'):
                        row.pop(key,None)
                    gate = SceneAgreement(node,row,owner,allow_clock_confirmation=entry_enabled)
                if not row['joint_motion'] or moving['stamp_ns'] != row['joint_motion'][-1]['stamp_ns']:
                    row['joint_motion'].append(moving)
                row['waiting_for'] = 'fingers still moving'
                return
            verify_start(fb, row['path_start'])
            if fb['received_monotonic_s'] < row['started']:
                row['waiting_for'] = 'joint feedback received after opening window'
                return
            restart = row.get('restart')
            if restart is not None and (fb['stamp_ns'] <= restart['moving']['stamp_ns']
                    or fb['received_monotonic_s'] <= restart['at_ns']/1e9):
                row['waiting_for'] = 'new stationary feedback after invalidation'
                return
            if restart is not None and not within(fb['positions'],restart['prior_stable']['positions']):
                raise ValueError('stationary replacement exceeded joint drift limit')
            if pending_entry:
                check_held_entry_replacement(row, entry, fb)
                entry['replacement'] = deepcopy(fb)
            if pending_clock_gap:
                check_midwindow_replacement(row, clock_gap, fb)
                clock_gap['replacement'] = deepcopy(fb)
            if pending_recovery:
                if (not journal.joints or publishers(node) != row['publishers']
                        or reacquire.source_ids(node) != recovery['source_ids']):
                    raise ValueError('held clock reacquisition changed publishers')
                receipt = deepcopy(journal.joints[-1])
                reacquire.check_new(row,recovery,fb,receipt)
                recovery.update(replacement=deepcopy(fb),replacement_joint=receipt)
            row.pop('last_joint_refusal',None)
            stable = row.setdefault('stable', fb)
            if fb['stamp_ns'] < stable['stamp_ns'] or not within(fb['positions'], stable['positions']):
                raise ValueError('feedback regressed or drifted after stationary observation')
            if 'pose_ready' in row and 'accepted' not in row:
                at = monotonic_ns()
                if entry_enabled and not row['scene_reads']:
                    check_scene_request_feedback(fb, row['pose_ready'], at, node.get_clock().now().nanoseconds)
                poll_scene_agreement(row, gate, fb, at, journal,request_publication=request_publication)
            if not client.service_is_ready():
                raise ValueError('held-state reader unavailable')
            if future is None:
                row['reads'] += 1
                sent_ns = monotonic_ns()
                future = client.call_async(Trigger.Request())
                row['waiting_for'] = 'held-state response'
                return
            if not future.done():
                return
            completed_read = future
            future = None
            if decoded is None or decoded[0] is not completed_read:
                received_ns = monotonic_ns()
                response = completed_read.result()
                if not response.success:
                    raise ValueError('held-state reader refused: ' + response.message)
                decode_start = monotonic_ns()
                decode_cpu = thread_time_ns()
                raw = decode_receipts(response.message,compact=compact)
                consumed_cpu = thread_time_ns()-decode_cpu
                decode_end = monotonic_ns()
                decoded = completed_read,raw
                row['wire_reads'].append(dict(compact=compact,payload_bytes=len(response.message.encode('utf-8')),
                    send_ns=sent_ns,server_cut_ns=raw['read_ns'],server_encode_ns=raw.get('encode_ns'),
                    client_observed_ns=received_ns,decode_ns=decode_end-decode_start,decode_cpu_ns=consumed_cpu,
                    decode_cyclic_gc_enabled=gc.isenabled()))
                if decode_end-began>DEADLINE_NS:
                    raise ValueError('150 ms deadline exceeded while decoding held-state evidence')
            else:
                raw = decoded[1]
            through = min(fb['stamp_ns'], row.get('accepted', fb)['stamp_ns'])
            evidence = dict(began_ns=began, read_ns=monotonic_ns(), ros_ns=node.get_clock().now().nanoseconds,
                stable_joint_ns=stable['stamp_ns'], joint_through_ns=through, source_frame='panda_table',
                expected_publishers=row['publishers'])
            if guarded and journal.contact_profile!='stock':
                evidence['contact_profile']=journal.contact_profile
            row.update(raw=raw, evidence=evidence, latest=fb)
            try:
                snapshot = coherent_snapshot(raw, **evidence)
                if recovery is not None:
                    reacquire.fresh_pose(row,snapshot,raw)
            except IncompleteWindow as err:
                row['waiting_for'] = str(err)
                return
            if 'accepted' not in row:
                if 'pose_ready' not in row:
                    row['pose_ready'] = snapshot['pose_stamp_ns']
                    if entry_enabled:
                        at = monotonic_ns()
                        ros_ns = node.get_clock().now().nanoseconds
                        check_scene_request_feedback(fb, row['pose_ready'], at, ros_ns)
                        poll_scene_agreement(row, gate, fb, at, journal,request_publication=request_publication)
                        if row['scene_reads']:
                            row['inline_scene_request'] = dict(request_ns=at, ros_ns=ros_ns)
                if 'phase_monitor_pending_revision' not in row:
                    row['waiting_for'] = 'MoveIt scene agreement'
                return
            try:
                row.update(observe_pose(snapshot))
            except (TransformException, IncompleteWindow) as err:
                row['waiting_for'] = 'exact pose-time hand transform: ' + str(err)
                return
            if publishers(node) != row['publishers'] or monotonic_ns()-began > DEADLINE_NS:
                raise ValueError('publishers changed or observation exceeded deadline')
            if not row['attachment']['passed']:
                stop('REFUSED', DRIFT)
                return
            if not guarded:
                stop('MATCHED_NO_DISPATCH', 'consistent fresh readings; diagnostic stopped before controller dispatch')
                return
            anchor = next(c for c in reversed(raw['contacts']) if began <= c['wall_ns'] <= raw['read_ns'])
            stamps = newer_pose_stamps(raw,began,snapshot['pose_stamp_ns'],fb['stamp_ns'])
            followup = row['followup'] = []
            for stamp in stamps:
                try:
                    new = coherent_snapshot(raw, **dict(evidence, joint_through_ns=stamp))
                    followup.append(observe_pose(new))
                except (TransformException, IncompleteWindow) as err:
                    row['waiting_for'] = 'full proof for later acquired pose: ' + str(err)
                    return
                if not followup[-1]['attachment']['passed']:
                    raise ValueError('new source pose shows payload drift before send')
            row.update(anchor=anchor, pose_seen_through_ns=stamps[-1] if stamps else snapshot['pose_stamp_ns'])
            if anchor['sequence'] != snapshot['last_contact_seq']:
                raise ValueError('contact anchor does not bind certified snapshot')
            if journal.pose_stamp_ns > row['pose_seen_through_ns'] or journal.pose_stamp_ns <= 0:
                row['waiting_for'] = 'newer local pose awaiting authoritative read and stationary feedback'
                return
            if journal.scene_revision != row['scene_revision']:
                row['scene_delta'] = journal.scene_delta(row['scene_revision'])
                raise ValueError('observed planning geometry changed after late scene read')
            row['contact_tail_status'] = journal.tail_status(anchor)
            tail = journal.tail(anchor, raw['read_ns'], monotonic_ns())
            if tail is None:
                row['waiting_for'] = 'local contact tail not yet at independent read'
                # Keep evaluating this read first so faster Gazebo ticks cannot move the target away.
                future = completed_read
                return
            if monotonic_ns()-began > DEADLINE_NS:
                raise ValueError('held approval expired during validation')
            stop('READY', 'evidence sealed for a single checked goal')
        except (ValueError, KeyError, TypeError, RuntimeError, AttributeError, IndexError) as err:
            if isinstance(err,ContactContinuityError):
                row['contact_refusal']=err.witness
            stop('REFUSED', str(err))
            return
        if guarded and row['status'] == 'READY':
            ready(trajectory, Permit(node, timing_event, trajectory, owner_still))

    def poll():
        if gc_boundary:
            with defer_cyclic_gc():poll_once()
        else:poll_once()

    timer = node.create_timer(.005, poll, clock=Clock(clock_type=ClockType.STEADY_TIME))
    poll()


def replay(task):
    """Recompute the matched observation and verify the stage never reached a controller."""
    events = [event for event in task['arm_timing_events'] if event['step'] == STEP]
    if (len(events) != 1 or events[0].get('controller_commanded') is not False
            or not events[0].get('outside_final_trajectory_sha256')):
        raise ValueError('missing or transmitted diagnostic timing stage')
    if task['final_state'] != 'FAILED' or STOP not in task['failure_reason']:
        raise ValueError('task did not stop at read-only boundary')
    row = events[0]['late_held_diagnostic']
    if row['commands'] != 0 or row['step'] != STEP or row['phase'] != 'ATTACHED_TRANSFER':
        raise ValueError('wrong diagnostic scope or action count')
    if any(e.get('stage') == STEP and e.get('transport_attempted') for e in task['arm_action_deadline_events']):
        raise ValueError('arm transport attempt recorded at diagnostic step')
    if row['status'] == 'REFUSED':
        if not row['reason']:
            raise ValueError('unexplained diagnostic refusal')
        if row['reason'] != DRIFT:
            return row['status']
    elif row['status'] != 'MATCHED_NO_DISPATCH':
        raise ValueError('invalid diagnostic terminal state')
    replay_evidence(row, task)
    return row['status']


def replay_evidence(row, task):
    if not 0 <= row['ended_ns']-row['began_ns'] <= DEADLINE_NS:
        raise ValueError('invalid diagnostic terminal state or deadline')
    if task.get('held_gc_boundary',False):
        preparation=row['gc_preparation']
        generation=preparation.get('generation',2)
        if (not 0<preparation['start_ns']<=preparation['end_ns']<=row['began_ns']
                or type(generation) is not int or generation not in (0,2)
                or (generation==0 and not held_entry_enabled(task))
                or not row['wire_reads'] or any(w['decode_cyclic_gc_enabled'] is not False for w in row['wire_reads'])):
            raise ValueError('held evidence was not observed within the declared GC boundary')
    replay_scene(dict(row, status='ACCEPTED'), task,
                 allow_clock_confirmation=held_entry_enabled(task) and row.get('held_entry_policy')==HELD_ENTRY_POLICY)
    restart = row.get('restart')
    if restart is not None:
        check_stationary_restart(restart['prior_stable'],restart['moving'],restart['at_ns'],row['began_ns'])
        stable = row['stable']
        first = row['scene_reads'][0]
        if (restart['commands'] != 0 or stable['stamp_ns'] <= restart['moving']['stamp_ns']
                or stable['received_monotonic_s'] <= restart['at_ns']/1e9 or first['sent']<=restart['at_ns']/1e9
                or any(r['sent']>=restart['at_ns']/1e9 for r in restart['discarded_scene_reads'])
                or not within(stable['positions'],restart['prior_stable']['positions'])):
            raise ValueError('scene or stationary feedback reused after moving sample')
    for fb in (row['stable'], row['accepted'], row['latest']):
        check_feedback(fb)
        verify_start(fb, row['path_start'])
        if fb['received_monotonic_s'] < row['started'] or not within(fb['positions'], row['stable']['positions']):
            raise ValueError('stationary boundary feedback drifted or predates window')
    ev = row['evidence']
    from .finger_contact_geometry import task_contact_profile
    if ev.get('contact_profile','stock')!=task_contact_profile(task):
        raise ValueError('held observation surface differs from the declared diagnostic model')
    if (ev['began_ns'] != row['began_ns'] or ev['stable_joint_ns'] != row['stable']['stamp_ns']
            or ev['joint_through_ns'] != min(row['latest']['stamp_ns'], row['accepted']['stamp_ns'])
            or ev['expected_publishers'] != row['publishers'] or ev['source_frame'] != 'panda_table'
            or ev['read_ns'] > row['ended_ns'] or row['pose_ready'] > row['scene_reads'][0]['before']['stamp_ns']):
        raise ValueError('held read not bound to the recorded joint and time window')
    snapshot = coherent_snapshot(row['raw'], **ev)
    calibrated = calibration_event(task['payload_contact_events'], row['expected_in_hand'])
    if calibrated['sequence'] != row['calibration_sequence'] or calibrated['sequence'] > row['scene_owner_sequence']:
        raise ValueError('calibration did not precede the scene read')
    replay_hand(row,row,task,calibrated['calibration'])
    attach = calibrated_attachment_evidence(snapshot, row['hand_world'], calibrated['calibration'])
    if (snapshot != row['snapshot'] or snapshot['pose_stamp_ns'] != row['hand_stamp_ns']
            or snapshot['pose_stamp_ns'] > row['accepted']['stamp_ns']
            or attach != row['attachment'] or attach['passed'] != (row['status'] in ('MATCHED_NO_DISPATCH', 'READY'))):
        raise ValueError('pose and attachment do not replay with stationary scene')
    if row['status'] == 'READY':
        stamps = newer_pose_stamps(row['raw'],row['began_ns'],snapshot['pose_stamp_ns'],row['latest']['stamp_ns'])
        if len(stamps) != len(row['followup']):
            raise ValueError('new source poses were skipped before send')
        for stamp, follow in zip(stamps,row['followup'],strict=True):
            pose = coherent_snapshot(row['raw'], **dict(ev,joint_through_ns=stamp))
            replay_hand(follow,row,task,calibrated['calibration'])
            computed = calibrated_attachment_evidence(pose,follow['hand_world'],calibrated['calibration'])
            if (pose != follow['snapshot'] or stamp != follow['hand_stamp_ns'] or stamp != pose['pose_stamp_ns']
                    or computed != follow['attachment'] or not computed['passed']):
                raise ValueError('later acquired pose is not verified at its source stamp')
        if row['pose_seen_through_ns'] != (stamps[-1] if stamps else snapshot['pose_stamp_ns']):
            raise ValueError('local pose witness exceeds source checks')


@lru_cache(maxsize=2)
def replay_solver(profile, expected_sha):
    from hashlib import sha256
    from .admission_model import installed_descriptions
    from panda_manipulation_cpp.endpoint_fk import EndpointFk

    xml,_=installed_descriptions(profile)
    if sha256(xml.encode()).hexdigest() != expected_sha:
        raise ValueError('replay URDF differs from admitted held robot')
    return xml, EndpointFk(xml)


def replay_hand(proof,row,task,calibration):
    from .admission_model import verify_fk
    from .held_hand_fk import POLICY, world_hand

    if row.get('hand_pose_method') is None:return
    evidence=proof['measured_hand_fk']
    admission=task['start_scene_admission']
    digest=admission['robot_description_sha256']
    if (row['hand_pose_method']!=POLICY or evidence['policy']!=POLICY or evidence['model_sha256']!=digest
            or not row['began_ns']<=evidence['read_ns']<=row['ended_ns']):
        raise ValueError('hand FK evidence does not use the admitted robot and original deadline')
    xml,fk=replay_solver(task['finger_contact_profile'],digest)
    verify_fk(admission,xml,fk)
    base=calibration['observation']['fk_sampling']['response_poses'][1]
    expected=world_hand(evidence['samples'],proof['hand_stamp_ns'],began=row['began_ns'],read=evidence['read_ns'],
                        latest=row['latest'],stable=row['stable'],base=base,fk=fk)
    if expected!=proof['hand_world']:
        raise ValueError('hand pose does not replay from bracketed source feedback')
