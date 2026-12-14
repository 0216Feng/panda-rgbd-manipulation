"""One scene-audited arm correction after a legitimate stationary alignment miss."""

from copy import deepcopy
from hashlib import sha256
from math import dist, isfinite
import time

from .arm_action_deadlines import POLICY as ARM_POLICY
from .command_clearance import metric_errors
from .computation_budget import BudgetExceeded
from .execution_scene_readback import snapshot_errors
from .payload_contact_session import scene_snapshot
from .shared_arm_timing import trajectory_digest
from .shared_payload_contact import phase_errors
from .stationary_alignment import (
    ARM_JOINTS, JOINT_DRIFT_LIMIT, MAX_AGE_S, PHASE, POSITION_TOLERANCE_M, PROOF, ROTATION_TOLERANCE_RAD,
    STEP, _capture, _feedback, _pose, _verify_record, rotation_distance,
)

POLICY = 'bounded_pregrasp_translation_correction_v1'
TARGET_MISS = 'stationary alignment target is not satisfied'
COMMAND = 'bounded pre-grasp correction'
MAX_TRANSLATION_M = .005
MAX_PATH_RAD = .02
MAX_KNOTS = 6


def _gap(target, measured):
    if target['frame_id']!='panda_link0' or measured['frame_id']!='panda_link0':
        raise ValueError('pre-grasp correction requires the Panda base frame')
    offset = dist([target['position'][k] for k in 'xyz'],[measured['position'][k] for k in 'xyz'])
    angle = rotation_distance(target,measured)
    if not isfinite(offset) or not isfinite(angle):
        raise ValueError('nonfinite pre-grasp pose residual')
    return offset,angle


def _bounded_miss(target, measured, maximum):
    translation,angle = _gap(target,measured)
    if not POSITION_TOLERANCE_M < translation <= maximum <= MAX_TRANSLATION_M or angle>ROTATION_TOLERANCE_RAD:
        raise ValueError('stationary miss is not a bounded translation correction')


def _path_length(points):
    if (len(points)<2 or any(len(q)!=7 or not all(type(v) in (float,int) and isfinite(v) for v in q) for q in points)):
        raise ValueError('bounded correction joint knots malformed')
    length = sum(dist(a,b) for a,b in zip(points,points[1:]))
    if not 0.<length<=MAX_PATH_RAD:
        raise ValueError('bounded correction joint path length refused')
    return length


def _trajectory(knots):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint

    result = RobotTrajectory()
    result.joint_trajectory.joint_names = ARM_JOINTS
    result.joint_trajectory.points = [JointTrajectoryPoint(positions=q) for q in knots]
    return result


def _proposal_trajectory(proposal, before, target, expected):
    knots = proposal['knots']
    if (proposal['policy']!=POLICY or not 2<=len(knots)<=MAX_KNOTS or knots[0]!=before['positions'][:7]
            or any(abs(q[6]-knots[0][6])>1e-9 for q in knots)):
        raise ValueError('bounded correction must start at measured joints with the same wrist branch')
    _path_length(knots)
    _bounded_miss(target,proposal['rejected_pose'],proposal['maximum_translation_m'])
    residual = _gap(target,proposal['proposed_pose'])
    if residual[0]>1e-5 or residual[1]>1e-5:
        raise ValueError('bounded correction proposal misses its requested pose')
    if (snapshot_errors(expected,proposal['source_scope']) or phase_errors(proposal['source_scope'],PHASE)
            or not 0<=proposal['source_wall_s']<=2. or not proposal['source_wall_s']<=proposal['wall_s']<3.):
        raise ValueError('bounded correction source scene differs')
    return _trajectory(knots)


def _proposal(node, target, measured, before, maximum):
    from panda_manipulation_cpp.endpoint_fk import EndpointFk
    from .ik_consistency import source_position_domains
    from .outside_connection import section
    from .outside_route import flat,pose

    _bounded_miss(target,measured,maximum)
    xml = node.get_parameter('admission_fk_xml').value
    witness = node.start_scene_admission['robot_description_sha256']
    if not isinstance(xml,str) or sha256(xml.encode()).hexdigest()!=witness:
        raise ValueError('correction model differs from the admitted Panda model')
    model = EndpointFk(xml)
    bounds = source_position_domains(xml)
    initial = before['positions'][:7]
    agreement = _gap(measured,pose(model.pose(initial)))
    if max(agreement)>1e-6:
        raise ValueError('rejected stationary FK differs from the admitted model')
    # The branch sampler is kinematic only. The shared retimer must audit this path against the live scene.
    _, knots = section(model,initial,flat(target),initial[6],bounds['lower_bounds'],bounds['upper_bounds'],
                       calibrated=True)
    return dict(knots=knots.tolist(),proposed_pose=pose(model.pose(knots[-1].tolist())),model_sha256=witness)


def _same_stationary(before, after):
    a,b = _feedback(before),_feedback(after)
    if (b['stamp_ns']<a['stamp_ns'] or after['received_monotonic_s']<before['received_monotonic_s']
            or after['captured_monotonic_s']<before['captured_monotonic_s']
            or max(abs(x-y) for x,y in zip(a['positions'],b['positions']))>JOINT_DRIFT_LIMIT):
        raise ValueError('measured joints changed before bounded alignment dispatch')


def _terminal_action(action):
    completed = action['completed_monotonic_s']
    if (action['policy']!=ARM_POLICY or action['stage']!=STEP or action['outcome']!='SUCCESS'
            or action['transport_attempted'] is not True or action['action_status']!=4 or action['error_code']!=1
            or type(completed) not in (int,float) or not isfinite(completed) or completed<action['sent_monotonic_s']):
        raise ValueError('bounded correction lacks a successful owned action result')
    return completed


def _fresh_after_action(node, terminal, first, ready, failed):
    end = time.monotonic()+MAX_AGE_S
    timer = None

    def close():
        if timer is not None:
            timer.cancel()
            node.destroy_timer(timer)

    def sample():
        if not node.active:
            close()
            return True
        if time.monotonic()>=end:
            close()
            failed('no fresh stationary joint feedback after bounded correction')
            return True
        try:
            node.computation_budget.check()
        except BudgetExceeded as error:
            close()
            failed(str(error))
            return True
        try:
            feedback = _capture(node)
        except (ValueError,KeyError,TypeError,AttributeError,IndexError):
            return False
        if feedback['received_monotonic_s']<terminal or feedback['feedback']['stamp_ns']<=first:
            return False
        close()
        ready(feedback)
        return True

    if not sample():
        from rclpy.clock import Clock, ClockType
        timer = node.create_timer(.01,sample,clock=Clock(clock_type=ClockType.STEADY_TIME))


def begin(node, original, cartesian_request, rejected, record, check_owner, failed, next_callback):
    if (getattr(node,'arm_action_deadline_policy','none')!=ARM_POLICY or
            len(node.stationary_alignment_events)+len(node.arm_timing_events)>=64 or
            any('correction' in event for event in node.stationary_alignment_events)):
        raise ValueError('bounded correction is not available to this task or has already been attempted')
    measured = _pose(rejected.measured_pose)
    if not isfinite(cartesian_request.max_step):
        raise ValueError('bounded correction requires a finite Cartesian step')
    maximum = min(MAX_TRANSLATION_M,cartesian_request.max_step)
    before = _feedback(record['before'])
    source = scene_snapshot(rejected.source_scope)
    if snapshot_errors(record['source_expected'],source) or phase_errors(source,PHASE):
        raise ValueError('rejected stationary witness does not own the correction scene')
    proposed = dict(policy=POLICY,rejected_pose=measured,source_scope=source,
                    source_wall_s=rejected.source_acquisition_wall_s,wall_s=rejected.wall_time_s,
                    maximum_translation_m=maximum)
    proposed.update(_proposal(node,record['target'],measured,before,maximum))
    trajectory = _proposal_trajectory(proposed,before,record['target'],record['source_expected'])
    proposed['input_sha256'] = trajectory_digest(trajectory)
    record['correction'] = proposed
    step_index = len(node.steps)

    def dispatch(timed, approval):
        check_owner()
        node.computation_budget.check()
        measured_start = _capture(node)
        _same_stationary(record['before'],measured_start)
        path = timed.joint_trajectory
        points = [list(p.positions) for p in path.points]
        digest = trajectory_digest(timed)
        operation = node.arm_action_operation
        if (proposed.get('dispatch') is not None or approval['step']!=STEP or approval['phase']!=PHASE
                or approval['sequence']!=record['pregrasp_timing_sequence']+1 or approval['errors']
                or approval['input_trajectory_sha256']!=proposed['input_sha256']
                or approval['retimed_trajectory_sha256']!=digest
                or snapshot_errors(record['source_expected'],approval['source_observed'])
                or metric_errors(approval['clearance'],approval['validated_samples'])
                or path.joint_names!=ARM_JOINTS or not 2<=len(points)<=128 or _path_length(points)>MAX_PATH_RAD
                or any(abs(x-y)>1e-8 for x,y in zip(points[0],proposed['knots'][0]))
                or any(abs(x-y)>1e-8 for x,y in zip(points[-1],proposed['knots'][-1]))
                or operation.record['stage']!=STEP):
            raise ValueError('bounded correction retimed command differs from the admitted path or scene')
        proposed['dispatch'] = dict(feedback=measured_start,timing_sequence=approval['sequence'],
                                    action_sequence=operation.record['sequence'],trajectory_sha256=digest)
        record['controller_commanded'] = True

    def executed():
        if not node.active:
            return
        try:
            action = node.arm_action_operation.record
            terminal = _terminal_action(action)
            admitted = proposed['dispatch']
            if admitted['action_sequence']!=action['sequence']:
                raise ValueError('bounded correction finished on a different arm action')
            check_owner()
        except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
            failed(error)
            return

        def verify_start(feedback):
            try:
                check_owner()
                node.computation_budget.check()
                query = deepcopy(original)
                row = feedback['feedback']
                joint = query.measured_state.joint_state
                joint.header.stamp.sec,joint.header.stamp.nanosec = divmod(row['stamp_ns'],10**9)
                joint.position = row['positions']
                joint.velocity = row['velocities']
                proposed['verification_start'] = feedback
            except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
                failed(error)
                return

            def verified(value):
                if not node.active:
                    return
                try:
                    node.computation_budget.check()
                    check_owner()
                    if value.valid is not True or value.reason!=PROOF or value.command_clearance_policy!=query.command_clearance_policy:
                        raise ValueError('bounded correction did not meet the original stationary target: '+value.reason)
                    from .stationary_alignment import _record_verification
                    _record_verification(node, record, value)
                    _verify_record(record)
                    if node.steps[step_index]!=dict(step=STEP,success=True,reason=COMMAND+', executed'):
                        raise ValueError('bounded correction execution step does not match its stationary proof')
                    start = node.measured_robot_state()
                    if start is None:
                        raise ValueError('measured correction endpoint is unavailable')
                    node.current_start_state = start
                    node.pregrasp_correction_dispatch = None
                    record.update(verified=True,step_index=step_index)
                except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
                    failed(error)
                    return
                next_callback()

            node.call_place_precheck_service(node.stationary_alignment_client,query,verified,failed,
                                             timeout_s=3.15,remove_pending_on_failure=True)

        _fresh_after_action(node,terminal,admitted['feedback']['feedback']['stamp_ns'],verify_start,failed)

    # The normal owned execution path retimes and checks the authoritative planning scene before calling dispatch.
    node.pregrasp_correction_dispatch = dispatch
    node.handle_successful_trajectory(STEP,'pre_grasp_pose',trajectory,COMMAND,executed,original.measured_state)


def verify_record(task, record):
    proof = record['correction']
    if (record['route']!='guarded_online_outside' or record['controller_commanded'] is not True
            or proof['model_sha256']!=task['start_scene_admission']['robot_description_sha256']):
        raise ValueError('correction replay lacks its admitted route or model')
    trajectory = _proposal_trajectory(proof,_feedback(record['before']),record['target'],record['source_expected'])
    dispatch = proof['dispatch']
    _same_stationary(record['before'],dispatch['feedback'])
    timing = task['arm_timing_events'][dispatch['timing_sequence']-1]
    actions = task['arm_action_deadline_events']
    action = actions[dispatch['action_sequence']-1]
    if (trajectory_digest(trajectory)!=proof['input_sha256'] or timing['sequence']!=dispatch['timing_sequence']
            or timing['sequence']!=record['pregrasp_timing_sequence']+1
            or timing['input_trajectory_sha256']!=proof['input_sha256']
            or timing['retimed_trajectory_sha256']!=dispatch['trajectory_sha256']
            or timing['execution_trajectory_sha256']!=dispatch['trajectory_sha256']
            or timing['step']!=STEP or timing['phase']!=PHASE or timing['errors']
            or timing['executed'] is not True or timing['controller_commanded'] is not True
            or timing['action_status']!=4 or timing['error_code']!=1
            or metric_errors(timing['clearance'],timing['validated_samples'])
            or snapshot_errors(record['source_expected'],timing['source_expected'])
            or snapshot_errors(record['source_expected'],timing['source_observed'])
            or action['sequence']!=dispatch['action_sequence']
            or sum(e['step']==STEP and e['controller_commanded'] for e in task['arm_timing_events'])!=1
            or sum(e['stage']==STEP and e['transport_attempted'] for e in actions)!=1):
        raise ValueError('correction replay lacks one matching audited executed command')
    terminal = _terminal_action(action)
    stationary = proof['verification_start']
    if (stationary['received_monotonic_s']<terminal
            or _feedback(stationary)['stamp_ns']<=_feedback(dispatch['feedback'])['stamp_ns']
            or task['steps'][record['step_index']]!=dict(step=STEP,success=True,reason=COMMAND+', executed')):
        raise ValueError('correction replay lacks stationary proof taken after the owned action')
