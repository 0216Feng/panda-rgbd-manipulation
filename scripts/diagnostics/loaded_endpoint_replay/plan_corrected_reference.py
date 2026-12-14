"""Check a historical corrected target in an isolated MoveIt scene, without execution."""
from copy import deepcopy
from math import dist, isfinite

from moveit_msgs.msg import PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionFK
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict

from execute_live_transit import scene, scene_authority, service
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_arm_timing import POLICY, response_timing_errors


def position(pose):
    return [getattr(pose.position,k) for k in 'xyz']


def corrected_waypoints(start, end):
    length = dist(position(start),position(end))
    if not .07<=length<=.09:
        raise ValueError('corrected endpoint exceeds the bounded approach length')
    if rotation_distance(message_to_ordereddict(start),message_to_ordereddict(end))>.01:
        raise ValueError('corrected endpoint changes the audited approach orientation')
    waypoints = []
    for i in range(1,81):
        sample = deepcopy(end)
        for key in 'xyz':
            a,b = (getattr(p.position,key) for p in (start,end))
            setattr(sample.position,key,a+(b-a)*i/80)
        waypoints.append(sample)
    return waypoints


def fk_pose(node, state):
    req = GetPositionFK.Request(fk_link_names=['panda_hand'],robot_state=state)
    req.header.frame_id = 'panda_link0'
    reply = service(node,GetPositionFK,'/compute_fk',req,3.)
    if (reply.error_code.val!=1 or len(reply.pose_stamped)!=1
            or reply.pose_stamped[0].header.frame_id!='panda_link0'):
        raise ValueError('corrected approach FK unavailable')
    return reply.pose_stamped[0].pose


def plan(node, out, obj, geometry, seed, live, original_endpoint, transit, *, pitch_endpoint=None,pitch=None):
    from audit_reference_geometry import CLEARANCE_M

    if (geometry['verdict']!='CORRECTED_GOAL_REQUIRES_REVALIDATION'
            or not geometry['candidate_expired'] or geometry['used_for_control']):
        raise ValueError('expected archived observation-only corrected geometry')
    correction = geometry['position_correction_m']
    if not (.002<dist([0.,0.,0.],correction)<=.006):
        raise ValueError('correction outside the declared position-only envelope')
    if dist(position(obj.pose),geometry['candidate_center_m'])>1e-9:
        raise ValueError('corrected scene target differs from the audited candidate')
    if dist(position(original_endpoint),geometry['old_hand_endpoint_m'])>1e-6:
        raise ValueError('archived hand endpoint differs from selected grasp branch')
    end = deepcopy(original_endpoint)
    for key,value in zip('xyz',geometry['unvalidated_hand_endpoint_m'],strict=True):
        setattr(end.position,key,value)
    if pitch_endpoint is not None:
        end = deepcopy(pitch_endpoint)

    before = scene(node)
    if before.robot_state.attached_collision_objects or any(o.id==obj.id for o in before.world.collision_objects):
        raise ValueError('corrected plan requires an empty unattached target slot')
    patch = PlanningScene(is_diff=True)
    patch.robot_state.is_diff = True
    patch.world.collision_objects = [obj]
    if not service(node,ApplyPlanningScene,'/apply_planning_scene',
                   ApplyPlanningScene.Request(scene=patch),3.).success:
        raise ValueError('corrected collision target insertion refused')
    installed = scene(node)
    if (scene_authority(installed)[:5]!=scene_authority(before)[:5]
            or [o for o in installed.world.collision_objects if o.id!=obj.id]!=list(before.world.collision_objects)
            or installed.robot_state.attached_collision_objects):
        raise ValueError('unrelated scene changed')
    target, = [o for o in installed.world.collision_objects if o.id==obj.id]
    expected = position(obj.pose)
    if target.header.frame_id=='world':
        expected[2] += .72
    elif target.header.frame_id!='panda_link0':
        raise ValueError('corrected collision object has unexpected frame')
    if dist(position(target.pose),expected)>1e-9 or target.primitives!=obj.primitives or (
            target.primitive_poses!=obj.primitive_poses or target.pose.orientation!=obj.pose.orientation):
        raise ValueError('corrected target did not round-trip')
    atomic(out/'corrected_scene.json',message_to_ordereddict(installed))

    def checked_clearance(name,trajectory):
        req = RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD',
            command_clearance_policy='phase_world_clearance_v1',trajectory=trajectory)
        reply = service(node,RetimeArmTrajectory,'/retime_arm_trajectory',req,8.)
        atomic(out/f'corrected_{name}_retime.json',message_to_ordereddict(reply))
        if (response_timing_errors(req,reply) or not isfinite(reply.minimum_world_clearance_m)
                or reply.minimum_world_clearance_m<CLEARANCE_M or not reply.clearance_samples
                or reply.clearance_samples!=reply.validated_samples
                or not 0<=reply.clearance_sample_index<reply.clearance_samples
                or reply.command_clearance_policy!=req.command_clearance_policy
                or snapshot_errors(scene_snapshot(installed),scene_snapshot(reply.source_scope))):
            raise ValueError(f'corrected {name} retiming or clearance refused: {reply.reason}')
        return reply

    first = checked_clearance('transit',transit)
    state = RobotState(is_diff=True)
    state.joint_state.name = live['joint_state']['names']
    state.joint_state.position = [seed.get(j,q) for j,q in zip(
        state.joint_state.name,live['joint_state']['positions'],strict=True)]
    start = fk_pose(node,state)
    if pitch:
        expected_start = pitch['expected_pregrasp']
        if (dist(position(start),[expected_start['position'][k] for k in 'xyz'])>.001
                or rotation_distance(message_to_ordereddict(start),expected_start)>.01):
            raise ValueError('planned transit did not reach the screened pregrasp')
    req = GetCartesianPath.Request(start_state=state,group_name='panda_arm',link_name='panda_hand',
        max_step=.001,avoid_collisions=True,waypoints=corrected_waypoints(start,end),
        max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15)
    req.header.frame_id = 'panda_link0'
    atomic(out/'corrected_cartesian_request.json',message_to_ordereddict(req))
    reply = service(node,GetCartesianPath,'/compute_cartesian_path',req,8.)
    atomic(out/'corrected_cartesian_reply.json',message_to_ordereddict(reply))
    if reply.fraction!=1. or reply.error_code.val!=1:
        raise ValueError(f'corrected Cartesian path incomplete: {reply.fraction}')
    second = checked_clearance('approach',reply.solution)
    last = second.trajectory.joint_trajectory
    if len(last.joint_names)!=7 or set(last.joint_names)!=set(ARM) or len(last.points)<2:
        raise ValueError('invalid corrected approach joint inventory')
    path_start, path_end = last.points[0], last.points[-1]
    if any(abs(seed[j]-q)>.00051 for j,q in zip(last.joint_names,path_start.positions,strict=True)):
        raise ValueError('corrected approach did not start at the exact transit goal')
    positions = dict(zip(last.joint_names,path_end.positions,strict=True))
    state.joint_state.position = [positions.get(j,q) for j,q in zip(
        state.joint_state.name,state.joint_state.position,strict=True)]
    reached = fk_pose(node,state)
    error = dist(position(reached),position(end))
    rotation = rotation_distance(message_to_ordereddict(reached),message_to_ordereddict(end))
    if error>.001 or rotation>.01 or scene_authority(scene(node))!=scene_authority(installed):
        raise ValueError('corrected endpoint or scene consistency refused')
    return dict(transit_clearance_m=first.minimum_world_clearance_m,
                approach_clearance_m=second.minimum_world_clearance_m,
                transit_samples=first.clearance_samples,approach_samples=second.clearance_samples,
                fraction=reply.fraction,position_error_m=error,rotation_error_rad=rotation,
                measured_by_fk=message_to_ordereddict(reached),expected_endpoint=message_to_ordereddict(end),
                **({'pregrasp_fk':message_to_ordereddict(start)} if pitch else {}),
                commands=False,closure_authorized=False,qualification=False)
