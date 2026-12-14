"""Guarded no-motion continuation for a single-point pre-grasp alignment."""

from copy import deepcopy
from math import dist, isfinite
import time

from .attachment_calibration import rotation_distance
from .computation_budget import BudgetExceeded
from .execution_scene_readback import snapshot_errors
from .payload_contact_session import scene_snapshot
from .shared_hand_execution import ARM_JOINTS, JOINTS, measured_feedback
from .shared_payload_contact import phase_errors


STEP = 'cartesian_pre_grasp_alignment'
PHASE = 'APPROACH_WORLD'
PROOF = 'stationary alignment verified; no motion'
POLICY = 'stationary_pregrasp_alignment_v1'
MAX_AGE_S = .15
POSITION_TOLERANCE_M = .001
ROTATION_TOLERANCE_RAD = .01
JOINT_DRIFT_LIMIT = .0001
OUTSIDE_GUARDS = ('online_outside_connection','settled_transfer_handoff','require_scene_handoff',
                  'use_scene_origin','bound_transfer_derivatives')


def _pose(stamped):
    pose = stamped.pose
    return dict(frame_id=stamped.header.frame_id,
                position={k: getattr(pose.position,k) for k in 'xyz'},
                orientation={k: getattr(pose.orientation,k) for k in 'xyzw'})


def _capture(node):
    now=time.monotonic();ros_ns=node.get_clock().now().nanoseconds
    receipt=node.latest_joint_state_received_monotonic_s
    feedback=measured_feedback(node.latest_joint_state,ros_ns*1e-9,now-receipt)
    evidence=dict(feedback=feedback,captured_monotonic_s=now,received_monotonic_s=receipt,ros_now_ns=ros_ns)
    _feedback(evidence)
    return evidence


def _feedback(evidence):
    row=evidence['feedback'];names=row['joint_names'];q=row['positions'];vel=row['velocities']
    age=row['header_age_s'];receipt=row['receipt_age_s']
    if (names!=ARM_JOINTS+JOINTS or len(q)!=9 or len(vel)!=9
            or any(type(x) not in (int,float) or not isfinite(x) for x in [*q,*vel,age,receipt])
            or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(vel))
            or not 0<=age<=MAX_AGE_S or not 0<=receipt<=MAX_AGE_S
            or type(row['stamp_ns']) is not int or row['stamp_ns']<=0
            or type(evidence['ros_now_ns']) is not int or evidence['ros_now_ns']<=0
            or any(type(evidence[k]) not in (int,float) or not isfinite(evidence[k])
                   for k in ('captured_monotonic_s','received_monotonic_s'))
            or abs(evidence['ros_now_ns']*1e-9-row['stamp_ns']*1e-9-age)>1e-8
            or abs(evidence['captured_monotonic_s']-evidence['received_monotonic_s']-receipt)>1e-8):
        raise ValueError('alignment requires fresh stationary nine-joint feedback')
    return row


def _verify_record(record):
    initial=_feedback(record['before'])
    point=record['singleton_positions']
    if (len(point)!=7 or any(type(x) not in (int,float) or not isfinite(x) for x in point)
            or any(abs(q-p)>.001 for q,p in zip(initial['positions'][:7],point))):
        raise ValueError('singleton does not match the measured arm')
    captured=record['correction']['verification_start'] if 'correction' in record else record['before']
    before=_feedback(captured);after=_feedback(record['after'])
    if (after['stamp_ns']<before['stamp_ns']
            or record['after']['captured_monotonic_s']<captured['captured_monotonic_s']
            or record['after']['received_monotonic_s']<captured['received_monotonic_s']
            or any(abs(a-b)>JOINT_DRIFT_LIMIT for a,b in zip(before['positions'],after['positions']))):
        raise ValueError('measured posture changed during alignment verification')
    target=record['target'];actual=record['measured_pose']
    if (target['frame_id']!='panda_link0' or actual['frame_id']!='panda_link0'
            or rotation_distance(target,actual)>ROTATION_TOLERANCE_RAD
            or dist([target['position'][k] for k in 'xyz'],[actual['position'][k] for k in 'xyz'])>POSITION_TOLERANCE_M):
        raise ValueError('measured FK does not satisfy the alignment target')
    if (not 0<=record['source_wall_s']<=2. or not record['source_wall_s']<=record['wall_s']<3.
            or snapshot_errors(record['source_expected'],record['source_observed'])
            or phase_errors(record['source_observed'],PHASE)):
        raise ValueError('stationary alignment source scene differs')
    clearance=record['clearance']
    if clearance['policy']=='phase_world_clearance_v1':
        if (type(clearance['minimum_m']) not in (int,float) or not isfinite(clearance['minimum_m']) or clearance['minimum_m']< -1e-9
                or not clearance['robot_body'] or not clearance['world_object']):
            raise ValueError('stationary alignment clearance evidence is invalid')
    elif clearance['policy']!='none':raise ValueError('unexpected stationary alignment clearance policy')


def _record_verification(node,record,value):
    record.update(after=_capture(node),measured_pose=_pose(value.measured_pose),source_observed=scene_snapshot(value.source_scope),
        wall_s=value.wall_time_s,source_wall_s=value.source_acquisition_wall_s,
        clearance=dict(policy=value.command_clearance_policy,minimum_m=value.minimum_world_clearance_m,
                       robot_body=value.clearance_robot_body,world_object=value.clearance_world_object))


def try_alignment(node,step,pose_key,cartesian_request,response,next_callback):
    path=response.solution.joint_trajectory
    outside=(all(getattr(node,k,False) is True for k in OUTSIDE_GUARDS)
             and getattr(node,'command_clearance_policy','none')=='phase_world_clearance_v1')
    guarded=(getattr(node,'loaded_reverse_branch_policy','none')=='private_loaded_reverse_seed_v1'
             or getattr(node,'enable_calibrated_suffix',False) is True or outside)
    if (step!=STEP or pose_key!='pre_grasp_pose' or len(path.points)!=1 or not node.execute_trajectories
            or node.visualize_only_execution or getattr(node,'arm_timing_policy','none')!='shared_arm_timing_v1'
            or not guarded):
        return False
    if not node.active:return True
    record=dict(policy=POLICY,step=STEP,phase=PHASE,controller_commanded=False,verified=False,errors=[])
    if outside:record['route']='guarded_online_outside'
    node.stationary_alignment_events.append(record)

    def failed(reason):
        record['errors'].append(str(reason))
        if node.active:node.finish_failed('stationary pre-grasp alignment: '+str(reason))

    try:
        from panda_manipulation_cpp.srv import VerifyStationaryAlignment
        from moveit_msgs.msg import RobotState
        from geometry_msgs.msg import PoseStamped
        if len(node.stationary_alignment_events)+len(node.arm_timing_events)>64:
            raise ValueError('shared arm admission budget exceeded')
        node.computation_budget.check()
        session=node.payload_contact_session;owner=session.events[-1];candidate=deepcopy(node.candidate)
        previous=node.arm_timing_events[-1]
        operation=getattr(node,'arm_action_operation',None)
        if (session.busy or session.phase!=PHASE or owner['phase']!=PHASE or owner['apply_acknowledged'] is not True
                or owner['errors'] or node.controlled_execution_guarded is not True
                or previous['step']!='ompl_to_pre_grasp' or previous['executed'] is not True
                or previous['controller_commanded'] is not True or previous['errors']
                or operation is not None and (not operation.finished or operation.record['outcome']!='SUCCESS')):
            raise ValueError('alignment is not after the owned pre-grasp command')
        expected=deepcopy(session.expected)
        if snapshot_errors(expected,owner['expected']):raise ValueError('alignment phase ownership differs')
        if (cartesian_request is None or cartesian_request.header.frame_id!='panda_link0'
                or cartesian_request.group_name!='panda_arm' or cartesian_request.link_name!='panda_hand'
                or not cartesian_request.avoid_collisions or response.fraction!=1. or response.error_code.val!=1
                or len(cartesian_request.waypoints)!=1 or cartesian_request.waypoints[0]!=node.to_pose(candidate[pose_key])):
            raise ValueError('singleton was not a complete collision-checked alignment request')
        point=path.points[0];names=list(path.joint_names)
        multi=response.solution.multi_dof_joint_trajectory
        if (len(names)!=7 or set(names)!=set(ARM_JOINTS) or len(point.positions)!=7 or multi.points or multi.joint_names
                or point.time_from_start.sec or point.time_from_start.nanosec
                or any(values and (len(values)!=7 or any(v!=0. for v in values))
                       for values in (point.velocities,point.accelerations,point.effort))):
            raise ValueError('malformed singleton alignment trajectory')
        position=dict(zip(names,point.positions));point_q=[position[name] for name in ARM_JOINTS]
        before=_capture(node);feedback=before['feedback']
        if any(not isfinite(p) or abs(p-q)>.001 for p,q in zip(point_q,feedback['positions'])):
            raise ValueError('singleton does not match the measured arm')
        request=VerifyStationaryAlignment.Request()
        state=RobotState(is_diff=True)
        state.joint_state.header.stamp.sec,state.joint_state.header.stamp.nanosec=divmod(feedback['stamp_ns'],10**9)
        state.joint_state.name=feedback['joint_names'];state.joint_state.position=feedback['positions']
        state.joint_state.velocity=feedback['velocities'];request.measured_state=state
        request.target=PoseStamped(header=deepcopy(cartesian_request.header),pose=deepcopy(cartesian_request.waypoints[0]))
        request.command_clearance_policy=getattr(node,'command_clearance_policy','none')
        record.update(target=_pose(request.target),candidate_id=candidate['candidate_id'],source_expected=expected,
            source_event_sequence=owner['sequence'],pregrasp_timing_sequence=previous['sequence'],
            singleton_positions=point_q,before=before)
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
        failed(error);return True

    def check_owner():
        if (not node.active or node.payload_contact_session is not session or session.busy or session.phase!=PHASE
                or session.events[-1]['sequence']!=owner['sequence'] or snapshot_errors(session.expected,expected)
                or node.candidate!=candidate):
            raise ValueError('alignment ownership changed during verification')

    def received(value):
        if not node.active:return
        try:
            node.computation_budget.check()
            check_owner()
            if (node.arm_timing_events[-1] is not previous
                    or getattr(node,'arm_action_operation',None) is not operation):
                raise ValueError('alignment ownership changed during verification')
            if value.valid is not True or value.reason!=PROOF:
                if outside and value.valid is False and value.reason=='stationary alignment target is not satisfied':
                    from .pregrasp_correction import begin
                    begin(node,request,cartesian_request,value,record,check_owner,failed,next_callback)
                    return
                raise ValueError(value.reason or 'stationary verification rejected')
            if value.command_clearance_policy!=request.command_clearance_policy:
                raise ValueError('alignment clearance policy differs')
            _record_verification(node,record,value)
            _verify_record(record)
            start=node.measured_robot_state()
            if start is None:raise ValueError('measured alignment start is unavailable')
            node.current_start_state=start
            record.update(verified=True,step_index=len(node.steps))
            node.record_step(STEP,True,PROOF)
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,RuntimeError,BudgetExceeded) as error:
            failed(error);return
        next_callback()

    node.call_place_precheck_service(node.stationary_alignment_client,request,received,failed,
                                     timeout_s=3.15,remove_pending_on_failure=True)
    return True


def readback_errors(task):
    try:
        from .pregrasp_correction import COMMAND,verify_record as verify_correction
        records=task.get('stationary_alignment_events',[])
        steps=task.get('steps',[])
        declared=[i for i,row in enumerate(steps) if row.get('step')==STEP and row.get('reason') in (PROOF,COMMAND+', executed')]
        if not records and not declared:return []
        if len(records)+len(task['arm_timing_events'])>64 or sum('correction' in row for row in records)>1:
            raise ValueError('alignment evidence budget exceeded')
        checked=[]
        for record in records:
            corrected='correction' in record
            if (record['policy']!=POLICY or record['step']!=STEP or record['phase']!=PHASE or record['errors']
                    or record['verified'] is not True or record['controller_commanded'] is not corrected):
                raise ValueError('alignment proof is not a verified stationary or bounded correction event')
            owner=record['source_event_sequence'];index=record['step_index']
            if type(owner) is not int or not 1<=owner<=len(task['payload_contact_events']) or type(index) is not int or index not in declared:
                raise ValueError('alignment phase or step ownership is missing')
            source=task['payload_contact_events'][owner-1]
            timing_sequence=record['pregrasp_timing_sequence'];timings=task['arm_timing_events']
            if type(timing_sequence) is not int or not 1<=timing_sequence<=len(timings):
                raise ValueError('owned pre-grasp command evidence missing')
            pregrasp=timings[timing_sequence-1]
            if task.get('online_outside_connection') is True or 'route' in record:
                if (record.get('route')!='guarded_online_outside' or not all(task.get(k) is True for k in OUTSIDE_GUARDS) or
                        record['clearance']['policy']!='phase_world_clearance_v1' or
                        (not corrected and (any(e.get('step')==STEP and e.get('controller_commanded') for e in timings) or
                            any(e.get('stage')==STEP and e.get('transport_attempted')
                                for e in task['arm_action_deadline_events'])))):
                    raise ValueError('online stationary alignment differs from the guarded route')
            if (source['sequence']!=owner or source['phase']!=PHASE or source['apply_acknowledged'] is not True
                    or source['errors'] or snapshot_errors(source['expected'],record['source_expected'])
                    or steps[index]['success'] is not True or not record['candidate_id']
                    or record['clearance']['policy']!=task.get('command_clearance_policy','none')
                    or pregrasp['sequence']!=timing_sequence or pregrasp['step']!='ompl_to_pre_grasp'
                    or pregrasp['executed'] is not True or pregrasp['controller_commanded'] is not True or pregrasp['errors']):
                raise ValueError('alignment is not tied to the admitted scene and task step')
            _verify_record(record)
            if corrected:
                verify_correction(task,record)
            elif steps[index]['reason']!=PROOF:
                raise ValueError('stationary proof cannot support a commanded correction step')
            checked.append(index)
        if checked!=declared:raise ValueError('alignment continuation lacks matching no-motion evidence')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['stationary alignment evidence: '+str(error)]
