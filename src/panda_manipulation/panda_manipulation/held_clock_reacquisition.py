"""One new observation before the original held deadline, after a rejected joint sample."""

from math import isfinite, isclose

from .held_state_window import DEADLINE_NS, IncompleteWindow, coherent_snapshot
from .joint_refusal import check_reading
from .outside_scene_handoff import MAX_READS, ORIGIN_CLOCK_STEP_NS, SPACING, within
from .velocity_limited_descent import verify_start


STEP = 'cartesian_place_descent_stage_4_of_6'
PENDING_STEP = 'cartesian_pre_place_transfer_stage_3_of_4'
POLICY = 'pre_scene_discard_and_reobserve_v1'
TRANSFER_POLICY = 'later_transfer_pre_scene_single_tick_reobserve_v1'
PENDING_POLICY = 'pending_scene_discard_and_reobserve_v1'
FIELD = 'clock_reacquisition'
INCOMPLETE = 'no acquired pose after stationary joint feedback'
RAW_FIELDS = ('raw', 'evidence', 'latest', 'stable')
SCENES = frozenset(f'obstacle.negative_y_barrier.{i:02}' for i in range(1, 11))
INPUTS = {
    'joint': ('/joint_states','joint_state_broadcaster','sensor_msgs/msg/JointState'),
    'clock': ('/clock','gazebo_bridge','rosgraph_msgs/msg/Clock'),
}


def required(ok, reason):
    if not ok:
        raise ValueError(reason)


def supports(row, scene, policy, *, protected_transfer=False):
    if policy == TRANSFER_POLICY:
        from .outside_route import CARRY_STEPS
        return (protected_transfer is True and row['phase'] == 'ATTACHED_TRANSFER'
                and row['step'] in CARRY_STEPS[1:] and isinstance(scene,str) and bool(scene))
    expected = {POLICY: (STEP,'ATTACHED_DESCENT'), PENDING_POLICY: (PENDING_STEP,'ATTACHED_TRANSFER')}
    return (row['step'],row['phase']) == expected.get(policy) and scene in SCENES


def source_ids(node):
    result = {}
    for key, (topic, name, type_) in INPUTS.items():
        endpoints = node.get_publishers_info_by_topic(topic)
        required(len(endpoints) == 1, 'held clock recovery input publisher is not unique: '+topic)
        ep, = endpoints
        gid = bytes(ep.endpoint_gid)
        required((ep.node_name,ep.node_namespace,ep.topic_type) == (name,'/',type_) and any(gid),
                 'held clock recovery input publisher differs: '+topic)
        result[key] = gid.hex()
    return result


def proposed(row, *, scene, future, decoded, scene_future, refusal, protected_transfer=False):
    if (future is not None or decoded is None or row['reads'] != len(row['wire_reads']) or not row['reads']
            or any(k in row for k in (FIELD,'fresh_held_entry','midwindow_clock','restart',
                                       'accepted','snapshot','attachment','anchor','send'))
            or not all(k in row for k in RAW_FIELDS)):
        return None
    pre_scene = (row.get('waiting_for') == INCOMPLETE and row['reads'] == 1
                 and not row['scene_reads'] and 'pose_ready' not in row and 'inline_scene_request' not in row)
    if pre_scene and supports(row,scene,POLICY):
        return POLICY
    if (pre_scene and scene_future is None and row['commands'] == 0
            and refusal.get('age_ns') == -ORIGIN_CLOCK_STEP_NS
            and supports(row,scene,TRANSFER_POLICY,protected_transfer=protected_transfer)):
        return TRANSFER_POLICY
    if (supports(row,scene,PENDING_POLICY) and refusal['age_ns'] == -ORIGIN_CLOCK_STEP_NS
            and row.get('waiting_for') == 'MoveIt scene agreement' and scene_future is not None
            and len(row['scene_reads']) == 1 and row['scene_reads'][0]['status'] == 'PENDING'
            and all(k in row for k in ('pose_ready','inline_scene_request','scene_revision','scene_owner_sequence'))):
        return PENDING_POLICY
    return None


def prior_read_count(recovery):
    return recovery.get('prior_private_reads',1)


def check_discarded_scene(row, recovery):
    pending = recovery['discarded_scene_request']
    inline = recovery['discarded_inline_request']
    pose = recovery['discarded_pose_ready']
    fb = pending['before']
    verify_start(fb,row['path_start'])
    sent = inline['request_ns']
    required(set(pending) == {'before','components','sent','sequence','status'}
             and pending['status'] == 'PENDING' and pending['sequence'] == 1 and pending['components'] == 1023
             and type(sent) is int and type(inline['ros_ns']) is int
             and row['began_ns'] <= sent < recovery['discarded_ns'] and sent/1e9 == pending['sent']
             and recovery['scene_owner_sequence'] == row['scene_owner_sequence']
             and 0 < pose <= fb['stamp_ns'] and 0 <= inline['ros_ns']-fb['stamp_ns'] <= DEADLINE_NS
             and 0 <= pending['sent']-fb['received_monotonic_s'] <= DEADLINE_NS/1e9
             and within(fb['positions'],recovery['prior']['stable']['positions'])
             and any(w['client_observed_ns'] <= sent for w in row['wire_reads'][:prior_read_count(recovery)]),
             'discarded scene request was not the original pending read')


def prepare_gate(row, gate, recovery):
    gate.next_at = max(gate.next_at,recovery['discarded_scene_request']['sent']+SPACING)
    required(row['scene_owner_sequence'] == recovery['scene_owner_sequence'] and gate.future is None,
             'new scene reader changed ownership or retained a pending reply')


def cap_scene_poll(row, gate, now_s):
    recovery = row.get(FIELD)
    if (recovery and recovery['policy'] == PENDING_POLICY and gate.future is None and now_s >= gate.next_at
            and len(row['scene_reads'])+1 >= MAX_READS):
        raise ValueError('scene read budget includes the discarded pending request')


def check_discard(row, recovery, *, replay=False, protected_transfer=False):
    prior, joint, bad = (recovery[k] for k in ('prior','discarded_joint','discarded_refusal'))
    at = recovery['discarded_ns']
    began = row['began_ns']
    check_reading(bad,'initial joints are future-dated')
    verify_start(prior['stable'],row['path_start'])
    verify_start(prior['latest'],row['path_start'])
    count = prior_read_count(recovery)
    required(type(count) is int and 0 < count <= len(row['wire_reads']) and
             (count == 1 if recovery['policy'] in (POLICY,TRANSFER_POLICY) else 'prior_private_reads' in recovery),
             'discarded private read count differs')
    wire = row['wire_reads'][count-1]
    ev = prior['evidence']
    required(supports(row,recovery['scene'],recovery['policy'],protected_transfer=protected_transfer)
             and row['commands'] == 0 and
             row['scene_endpoint'] == '/move_group/read_scene_origin' and
             type(at) is int and began < at < began+DEADLINE_NS and
             type(recovery['scene_revision']) is int and recovery['scene_revision'] >= 0 and
             set(recovery['source_ids']) == set(INPUTS) and
             all(isinstance(gid,str) and len(gid) >= 2 and set(gid) <= set('0123456789abcdef') and
                 any(c!='0' for c in gid) for gid in recovery['source_ids'].values()),
             'wrong scope, identity or deadline for discarded held observation')
    required(began <= wire['send_ns'] <= wire['server_cut_ns'] <= wire['client_observed_ns'] <= at and
             prior['raw']['read_ns'] == wire['server_cut_ns'] and
             ev['began_ns'] == began and wire['client_observed_ns'] <= ev['read_ns'] <= at and
             ev['stable_joint_ns'] == prior['stable']['stamp_ns'] and
             ev['joint_through_ns'] == prior['latest']['stamp_ns'] and
             ev['expected_publishers'] == row['publishers'] and ev['source_frame'] == 'panda_table' and
             within(prior['latest']['positions'],prior['stable']['positions']),
             'discarded private observation does not match its original read')
    required(type(joint['received_ns']) is int and prior['latest']['received_monotonic_s'] < joint['received_ns']/1e9
             <= at/1e9 and prior['latest']['stamp_ns'] < joint['stamp_ns'] == bad['stamp_ns'] and
             prior['latest']['ros_now_s'] <= bad['now_ns']/1e9 and
             len(joint['positions']) == len(joint['velocities']) == 9 and
             all(map(isfinite,joint['positions']+joint['velocities'])) and
             all(abs(v) <= limit for v,limit in zip(joint['velocities'],[.02]*7+[.002]*2)) and
             within(joint['positions'],prior['stable']['positions']),
             'rejected sample does not match the same stationary joint stream')
    if recovery['policy'] == TRANSFER_POLICY:
        required(bad['age_ns'] == -ORIGIN_CLOCK_STEP_NS,'later transfer recovery requires the original one-step lead')
    if recovery['policy'] == PENDING_POLICY:
        required(bad['age_ns'] == -ORIGIN_CLOCK_STEP_NS,'pending scene recovery requires the original one-step lead')
        check_discarded_scene(row,recovery)
    elif any(key in recovery for key in ('discarded_scene_request','discarded_inline_request','discarded_pose_ready')):
        raise ValueError('pre-scene recovery cannot discard a pending scene')
    if replay:
        try:
            coherent_snapshot(prior['raw'],**ev)
        except IncompleteWindow as error:
            required(recovery['policy'] in (POLICY,TRANSFER_POLICY) and str(error) == INCOMPLETE,
                     'discarded evidence was not the expected private read')
        else:
            required(recovery['policy'] == PENDING_POLICY,'discarded pre-scene read already had a usable pose')


def check_new(row, recovery, feedback, receipt):
    verify_start(feedback,row['path_start'])
    old = recovery['discarded_refusal']
    received = feedback['received_monotonic_s']
    observed = feedback['observed_monotonic_s']
    ros = feedback['ros_now_s']
    stamp = feedback['stamp_ns']
    required(recovery['discarded_ns']/1e9 < received <= observed < (row['began_ns']+DEADLINE_NS)/1e9 and
             type(stamp) is int and old['stamp_ns'] < stamp and old['now_ns']/1e9 <= ros and
             stamp/1e9 <= ros and received == receipt['received_ns']/1e9 and stamp == receipt['stamp_ns'] and
             receipt['positions'] == feedback['positions'] and receipt['velocities'] == feedback['velocities'] and
             isclose(ros-stamp/1e9,feedback['header_age_s'],abs_tol=1e-8,rel_tol=0.) and
             isclose(observed-received,feedback['receipt_age_s'],abs_tol=1e-8,rel_tol=0.) and
             within(feedback['positions'],recovery['prior']['stable']['positions']) and
             within(feedback['positions'],recovery['discarded_joint']['positions']),
             'held recovery needs a genuinely newer stationary receipt in the original window')


def fresh_pose(row, snapshot, raw=None):
    recovery = row.get(FIELD)
    if recovery is None:
        return
    raw = row['raw'] if raw is None else raw
    rows = [pose for pose in raw['poses'] if pose['stamp_ns'] == snapshot['pose_stamp_ns']]
    if len(rows) != 1 or rows[0]['wall_ns']/1e9 <= recovery['replacement']['observed_monotonic_s']:
        raise IncompleteWindow('no new acquired pose received after held clock reacquisition')


def replay_reacquisition(row, scene, *, protected_transfer=False):
    recovery = row.get(FIELD)
    if recovery is None:
        return
    check_discard(row,recovery,replay=True,protected_transfer=protected_transfer)
    count = prior_read_count(recovery)
    required(recovery['scene'] == scene and recovery['discarded_ns'] <= row['ended_ns'] and
             row.get('scene_revision',recovery['scene_revision']) == recovery['scene_revision'] and
             not any(k in row for k in ('restart','midwindow_clock','fresh_held_entry')),
             'held recovery changed scene or combined incompatible policies')
    if recovery['policy'] == PENDING_POLICY:
        old = recovery['discarded_scene_request']
        required(len(row['scene_reads'])+1 <= MAX_READS and
                 (not row['scene_reads'] or row['scene_reads'][0]['sent'] >= old['sent']+SPACING),
                 'scene reads exceeded the original allowance or reused the discarded request interval')
    replacement = recovery.get('replacement')
    if replacement is None:
        required(row['status'] == 'REFUSED' and row['reads'] == len(row['wire_reads']) == count and not row['scene_reads']
                 and not any(k in row for k in (*RAW_FIELDS,'accepted','pose_ready','send')),
                 'held recovery advanced before new feedback')
        return
    check_new(row,recovery,replacement,recovery['replacement_joint'])
    observed = replacement['observed_monotonic_s']
    required(row['stable'] == replacement and observed <= row['ended_ns']/1e9 and
             all(read['send_ns']/1e9 >= observed and read['server_cut_ns'] >= read['send_ns']
                 for read in row['wire_reads'][count:]) and
             all(read['sent'] >= observed for read in row['scene_reads']),
             'held reads advanced without a fresh observation after recovery')
    if recovery['policy'] == PENDING_POLICY and row['scene_reads']:
        required(any(read['client_observed_ns']/1e9 <= row['scene_reads'][0]['sent']
                     for read in row['wire_reads'][count:]),
                 'new scene request preceded a fresh private read')
    if row['status'] == 'READY':
        required(len(row['wire_reads']) > count and bool(row['scene_reads']) and
                 row['accepted']['stamp_ns'] >= replacement['stamp_ns'] and
                 row['raw']['read_ns'] == row['wire_reads'][-1]['server_cut_ns'],
                 'ready held recovery reused old private or scene evidence')
        try:
            fresh_pose(row,row['snapshot'])
        except IncompleteWindow as error:
            raise ValueError(str(error)) from error
