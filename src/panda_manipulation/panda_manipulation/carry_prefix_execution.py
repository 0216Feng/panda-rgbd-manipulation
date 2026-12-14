"""One exact frozen time law sent to the simulated joint trajectory controller."""
from copy import deepcopy

from .carry_time_law import build_pair, geometry_digest, time_ns
from .shared_arm_timing import trajectory_digest

STEP = 'joint_frozen_carry_prefix'
ACTION = '/panda_arm_controller/follow_joint_trajectory'
ROLES = ('reference', 'slower')
POLICY = 'frozen_carry_direct_controller_v1'
COMPLETE = 'frozen carry prefix executed; diagnostic ends before placement'


def validate_role(role, fixture, join_enabled):
    if role != 'none' and (role not in ROLES or fixture is None or join_enabled is not True):
        raise ValueError('frozen carry execution requires a role, fixture and watched join policy')
    return role


def build_goal(role, fixture, source):
    from control_msgs.action import FollowJointTrajectory
    from moveit_msgs.msg import RobotTrajectory
    if role not in ROLES or trajectory_digest(source) != fixture['retimed_trajectory_sha256']:
        raise ValueError('frozen carry source time law differs')
    reference, slower, _ = build_pair(source)
    for label, trajectory in zip(ROLES, (reference, slower)):
        if (geometry_digest(trajectory) != fixture['geometry_sha256']
                or trajectory_digest(trajectory) != fixture[label+'_time_law_sha256']):
            raise ValueError('frozen carry geometry or time law differs')
    selected = reference if role == 'reference' else slower
    goal = FollowJointTrajectory.Goal(trajectory=selected.joint_trajectory)
    if trajectory_digest(RobotTrajectory(joint_trajectory=goal.trajectory)) != fixture[role+'_time_law_sha256']:
        raise ValueError('direct controller goal does not preserve the frozen time law')
    return goal


def dispatch(operation, fixture, record, source, check_state):
    from rclpy.clock import Clock, ClockType
    from .arm_action_deadlines import ArmActionExecution
    from .computation_budget import BudgetExceeded
    from .loaded_transfer_watch import admit_for_node, consume_admission

    node = operation.node
    role = node.carry_prefix_execution_role
    audit = dict(policy=POLICY, role=role, action=ACTION, approved_goal_sha256=fixture[role+'_time_law_sha256'],
                 dispatch_start=None, arm_action_sequence=None)
    record['execution'] = audit

    def fail(reason):
        node.finish_failed(STEP+': '+str(reason))

    def ready(watch):
        if not node.active:
            return
        try:
            previous = node.arm_action_operation
            if (previous is None or not previous.finished or previous.record['outcome'] != 'SUCCESS'
                    or len(node.arm_action_deadline_events) >= 128 or audit['arm_action_sequence'] is not None
                    or node.arm_controller_action_name != ACTION or not node.arm_trajectory_client.server_is_ready()):
                raise ValueError('frozen carry controller owner or command capacity differs')
            rows = []
            check_state(rows)
            audit['dispatch_start'] = rows[0]
            def accepted(handle):
                node.active_execute_goal_handle = handle
                node.active_execution_step = STEP
            def finish(success, reason):
                node.active_execute_goal_handle = None
                node.active_execution_step = None
                node.record_step(STEP, success, reason)
                deferred = node.arm_action_deferred_result
                node.arm_action_deferred_result = None
                if deferred is not None:
                    node.publish_result(*deferred)
                elif success:
                    node.finish_failed(COMPLETE)
                else:
                    fail(reason)
            def before_send(trajectory_hash):
                if trajectory_hash != audit['approved_goal_sha256'] or record['controller_requested']:
                    raise ValueError('frozen controller wire goal differs or was already sent')
                record['controller_requested'] = True
            motion = ArmActionExecution(node, node.arm_trajectory_client, goal, ACTION, STEP, accepted,
                lambda _: finish(True, 'frozen controller action completed'), lambda reason: finish(False, reason),
                Clock(clock_type=ClockType.STEADY_TIME), transfer_watch=watch, direct_before_send=before_send)
            consume_admission(node, watch)
            node.arm_action_operation = motion
            sequence = len(node.arm_action_deadline_events)+1
            audit['arm_action_sequence'] = sequence
            motion.record['sequence'] = sequence
            node.arm_action_deadline_events.append(motion.record)
            node.publish_demo_state(STEP, None, 'executing')
            motion.start()
        except (ValueError, KeyError, TypeError, AttributeError, IndexError, BudgetExceeded) as error:
            fail(error)

    try:
        if not record['admitted'] or not record['geometry_rechecked_after_retime']:
            raise ValueError('frozen carry has no live trajectory and geometry admission')
        goal = build_goal(role, fixture, source)
    except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
        fail(error)
        return
    admit_for_node(node, ready, fail)


def wire_trajectory(goal_data):
    from control_msgs.action import FollowJointTrajectory
    from moveit_msgs.msg import RobotTrajectory
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.set_message import set_message_fields
    goal = FollowJointTrajectory.Goal()
    set_message_fields(goal, deepcopy(goal_data))
    if goal_data != message_to_ordereddict(FollowJointTrajectory.Goal(trajectory=goal.trajectory)):
        raise ValueError('direct controller goal modified other fields')
    return RobotTrajectory(joint_trajectory=goal.trajectory)


def readback(task, fixture, role):
    """Use the serialized controller goal and native action terminal, not the task verdict."""
    from .carry_prefix_admission import match
    from .arm_action_deadlines import readback_errors as action_errors
    from .loaded_transfer_watch import readback_errors as watch_errors

    result = dict(role=role, dispatched=False, accepted=False, completed=False, duration_ns=None, errors=[])
    try:
        if task.get('carry_prefix_execution_role', 'none') != role:
            raise ValueError('actual frozen carry role differs')
        actions = [row for row in task.get('arm_action_deadline_events', []) if row['stage'] == STEP]
        records = [a['carry_prefix_admission'] for a in task.get('loaded_reverse_execution_audits', [])
                   if 'carry_prefix_admission' in a]
        if len(records) > 1 or len(actions) > 1:
            raise ValueError('frozen carry repeated')
        gate = records[0] if records else {}
        dispatch = gate.get('execution')
        if role == 'none' or not gate.get('admitted'):
            if actions or dispatch is not None or gate.get('controller_requested', False):
                raise ValueError('frozen carry attempted without role or live admission')
            return result
        expected = fixture[role+'_time_law_sha256']
        if (dispatch['role'] != role or dispatch['policy'] != POLICY or dispatch['action'] != ACTION
                or dispatch['approved_goal_sha256'] != expected):
            raise ValueError('frozen carry authorization differs')
        if not actions:
            if dispatch['arm_action_sequence'] is not None or gate['controller_requested']:
                raise ValueError('frozen carry action evidence missing')
            return result
        action, = actions
        start = dispatch['dispatch_start']
        if (action['sequence'] != dispatch['arm_action_sequence'] or action['action'] != ACTION
                or start['metrics'] != match(fixture, start['anchor'], start['identity'], start['candidate_id'])
                or start['metrics']['passed'] is not True
                or not 0 <= action['sent_monotonic_s']-start['anchor']['captured_monotonic_s'] <= .15):
            raise ValueError('frozen carry actual dispatch start or action identity differs')
        if action['direct_goal_attempted'] is not gate['controller_requested']:
            raise ValueError('frozen carry send evidence differs')
        if not gate['controller_requested']:
            if action['outcome'] != 'FAILED' or action.get('direct_goal') is not None:
                raise ValueError('unrequested frozen controller goal appeared')
            return result
        trajectory = wire_trajectory(action['direct_goal'])
        if (geometry_digest(trajectory) != fixture['geometry_sha256'] or trajectory_digest(trajectory) != expected
                or action['direct_goal_sha256'] != expected or type(action['direct_dispatch_ros_ns']) is not int
                or action['direct_dispatch_ros_ns'] <= 0):
            raise ValueError('frozen controller wire goal differs from the selected time law')
        if any(row['step'] in (STEP, 'ompl_to_pre_place') for row in task.get('arm_timing_events', [])):
            raise ValueError('frozen goal was mixed with normal transfer or time parameterization')
        if task.get('final_state') != 'FAILED' or task['arm_action_deadline_events'][-1] != action:
            raise ValueError('frozen carry did not remain a terminal diagnostic')
        errors = action_errors(task)+watch_errors(task)
        if errors:
            raise ValueError('; '.join(errors))
        completed = action['outcome'] == 'SUCCESS'
        if completed != (task['failure_reason'] == COMPLETE):
            raise ValueError('frozen carry completion does not bind the owned action terminal')
        rows = action['loaded_transfer_watch']['samples']
        floor=action['loaded_transfer_watch'].get('acquisition_start_ros_ns')
        if floor is not None and floor!=action['direct_dispatch_ros_ns']:
            raise ValueError('frozen carry acquisition floor differs from the controller clock')
        result.update(dispatched=True, accepted=action['accepted_monotonic_s'] is not None,
                      completed=completed, duration_ns=time_ns(trajectory.joint_trajectory.points[-1]),
                      outcome=action['outcome'], reason=action['original_reason'], cancellation=action['cancellation'],
                      controller_goal_sha256=expected, watch_samples=len(rows),
                      last_sample_sim_elapsed_ns=rows[-1]['ros_ns']-action['direct_dispatch_ros_ns'],
                      watch_trigger=action['loaded_transfer_watch']['trigger'],
                      maximum_translation_m=max(r['translation_m'] for r in rows),
                      maximum_rotation_rad=max(r['rotation_rad'] for r in rows))
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        result['errors'].append('frozen carry execution evidence: '+str(error))
    return result
