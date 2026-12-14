"""One guarded simulator-only pre-grasp transit; never closes the gripper."""
from math import ceil, dist, isfinite
import time

import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from moveit_msgs.srv import GetCartesianPath, GetPositionFK
from moveit_msgs.msg import RobotState
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_arm_timing import POLICY, response_timing_errors, trajectory_digest
from panda_manipulation.shared_payload_contact import phase_errors
from panda_manipulation.start_scene_admission import HOME, NAMES

from check_live_transit import await_future
from panda_manipulation.attachment_calibration import rotation_distance


def service(node, kind, name, request, timeout):
    client = node.create_client(kind, name)
    try:
        if not client.wait_for_service(timeout_sec=3.):
            raise RuntimeError(f'{name} is unavailable')
        return await_future(node, client.call_async(request), timeout)
    finally:
        node.destroy_client(client)


def scene(node):
    request = GetPlanningScene.Request()
    request.components.components = 1023
    return service(node, GetPlanningScene, '/get_planning_scene', request, 3.).scene


def scene_authority(value):
    return tuple(getattr(value, name) for name in (
        'robot_model_name', 'fixed_frame_transforms', 'allowed_collision_matrix',
        'link_padding', 'link_scale', 'world')) + (value.robot_state.attached_collision_objects,)


def fresh_stationary(node, latest, floor=0.):
    deadline = time.monotonic()+4.
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        message, receipt = latest.get('joint_observation', (None, 0.))
        if message is None or not floor < receipt or not 0. <= time.monotonic()-receipt <= .25:
            continue
        stamp = message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        if not 0. <= node.get_clock().now().nanoseconds*1e-9-stamp <= .25:
            continue
        if not len(message.name) == len(message.position) == len(message.velocity) == 9:
            continue
        q, v = (dict(zip(message.name, data)) for data in (message.position,message.velocity))
        if set(q) != set(ARM) | {'panda_finger_joint1','panda_finger_joint2'}:
            continue
        if any(not isfinite(x) for x in (*q.values(),*v.values())):
            continue
        if any(abs(v[k]) > (.02 if k in ARM else .002) for k in v):
            continue
        initial_hand = dict(zip(NAMES, HOME))
        if any(abs(q[k]-initial_hand[k]) > .00005 for k in q if k not in ARM):
            raise ValueError('transit hand differs from the admitted 40 mm open start')
        return dict(positions=q, velocities=v, stamp_s=stamp)
    raise ValueError('no fresh stationary joint observation')


def execute(node, latest, obj, trajectory, target, out, log, execution, approach=None, backoff=False, *,
            displace_target=False, live_correction=False, planned_authority=None,before_send=None):
    text = log.read_text()
    if (text.count('owned_execute_trajectory_v1 ready') != 1
            or "Loading 'move_group/MoveGroupExecuteTrajectoryAction'" in text):
        raise ValueError('sole owned Gazebo arm execution capability not verified')
    before = scene(node)
    if planned_authority is not None and scene_authority(before)!=planned_authority:
        raise ValueError('authoritative world changed since planning')
    if before.is_diff or before.robot_state.is_diff or before.robot_state.attached_collision_objects:
        raise ValueError('live scene is not a complete unattached world')
    if any(o.id == obj.id for o in before.world.collision_objects):
        raise ValueError('expected target-free source scene')
    diff = PlanningScene(is_diff=True)
    diff.robot_state.is_diff = True
    diff.world.collision_objects = [obj]
    if not service(node, ApplyPlanningScene, '/apply_planning_scene',
                   ApplyPlanningScene.Request(scene=diff), 3.).success:
        raise ValueError('live target scene update not acknowledged')
    inserted = scene(node)
    expected = PlanningScene()
    expected.world.collision_objects = [obj]
    expected.allowed_collision_matrix = before.allowed_collision_matrix
    scope = scene_snapshot(expected)
    observed = scene_snapshot(inserted)
    # MoveIt may normalize the object frame to world. Verify its composed pose
    # using the exact model's fixed 0.72 m mount displacement.
    if observed['world']['collision_objects'][0]['header']['frame_id'] == 'world':
        from copy import deepcopy
        scope = deepcopy(scope)
        payload, = scope['world']['collision_objects']
        payload['header']['frame_id'] = 'world'
        payload['pose']['position']['z'] += .72
    if snapshot_errors(scope,observed) or phase_errors(observed,'READY_WORLD'):
        raise ValueError('inserted target or ACM differs from the planned scene')
    non_target = lambda s: {m.id:m for m in s.world.collision_objects if m.id != obj.id}
    if scene_authority(inserted)[:5] != scene_authority(before)[:5] or non_target(inserted) != non_target(before):
        raise ValueError('scene update changed unrelated geometry or metadata')
    dispatch(node,latest,obj,trajectory,target,out,execution,inserted,observed,before_send=before_send)
    if approach is not None:
        motion, witness = approach
        if scene_authority(scene(node)) != scene_authority(inserted):
            raise ValueError('scene changed before approach planning')
        follow_approach(node,latest,obj,motion,witness,out,inserted,observed,execution,backoff,
                        displace_target=displace_target,live_correction=live_correction)


def dispatch(node, latest, obj, trajectory, target, out, execution, inserted, observed, *, prefix='',
             floor=.005, geometry_check=None, expected_observation=None,before_send=None):
    request = RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD',
        command_clearance_policy='phase_world_clearance_v1',trajectory=trajectory)
    reply = service(node,RetimeArmTrajectory,'/retime_arm_trajectory',request,8.)
    atomic(out/(prefix+'retime.json'),message_to_ordereddict(reply))
    if (response_timing_errors(request,reply)
            or snapshot_errors(observed,scene_snapshot(reply.source_scope))
            or reply.command_clearance_policy != request.command_clearance_policy
            or not floor <= reply.minimum_world_clearance_m < float('inf')
            or reply.clearance_samples != reply.validated_samples
            or not 0 <= reply.clearance_sample_index < reply.clearance_samples
            or not reply.clearance_robot_body or not reply.clearance_world_object):
        raise ValueError(f'actual-scene retiming refused: {reply.reason}')
    path = reply.trajectory.joint_trajectory
    if not 2 <= len(path.points) <= 4096 or set(path.joint_names) != set(ARM) or len(path.joint_names) != 7:
        raise ValueError('unexpected retimed arm inventory')
    if any(len(p.positions) != 7 or not all(isfinite(v) for v in p.positions) for p in path.points):
        raise ValueError('nonfinite retimed arm path')
    if geometry_check is not None:
        geometry_check(reply.trajectory,'retimed')
    times = [p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in path.points]
    if times[0] < 0 or any(a >= b for a,b in zip(times,times[1:])) or times[-1] > 20e9:
        raise ValueError('retimed path timing differs from one transit allowance')
    indices = [path.joint_names.index(k) for k in ARM]
    if max(abs(path.points[-1].positions[i]-v) for i,v in zip(indices,target)) > .00051:
        raise ValueError('retimed path endpoint differs')
    current = scene(node)
    if scene_authority(inserted) != scene_authority(current):
        raise ValueError('full collision scene changed after retiming')
    preflight = fresh_stationary(node,latest,time.monotonic())
    if max(abs(preflight['positions'][k]-path.points[0].positions[i]) for k,i in zip(ARM,indices)) > .005:
        raise ValueError('measured start changed after retiming')
    if 'pose' not in latest:
        raise ValueError('fresh target observation unavailable')
    measured = latest['pose']
    p = measured.pose.position
    age = node.get_clock().now().nanoseconds*1e-9-(measured.header.stamp.sec+measured.header.stamp.nanosec*1e-9)
    wanted = expected_observation if expected_observation is not None else (
        obj.pose.position.x,obj.pose.position.y,obj.pose.position.z)
    if (measured.header.frame_id != 'panda_link0' or not 0. <= age <= .5
            or not dist((p.x,p.y,p.z),wanted) <= .002):
        raise ValueError('target moved before execution')
    action = ActionClient(node,ExecuteTrajectory,'/execute_trajectory')
    try:
        if not action.wait_for_server(timeout_sec=.25):
            raise RuntimeError('owned execution no longer available')
        goal = ExecuteTrajectory.Goal(trajectory=reply.trajectory,controller_names=['panda_arm_controller'])
        atomic(out/(prefix+'execution_request.json'),message_to_ordereddict(goal))
        if before_send is not None:before_send(preflight)
        execution.update(sent=True, trajectory_sha256=trajectory_digest(reply.trajectory),
                         start=preflight, clearance_m=reply.minimum_world_clearance_m,issued_monotonic_s=time.monotonic())
        handle = await_future(node,action.send_goal_async(goal),4.)
        execution['accepted'] = handle.accepted
        if not handle.accepted:
            raise ValueError('owned execution rejected the goal')
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(node,future,timeout_sec=40.)
        if not future.done():
            cancel = await_future(node,handle.cancel_goal_async(),3.)
            execution['cancel_acknowledged'] = bool(cancel.goals_canceling)
            stopped = await_future(node,future,5.)
            execution['cancel_status'] = stopped.status
            raise RuntimeError('owned execution exceeded its wall deadline')
        result = future.result()
        execution.update(status=result.status,moveit_code=result.result.error_code.val,terminal_monotonic_s=time.monotonic())
        if (result.status,result.result.error_code.val) != (4,1):
            raise ValueError('owned execution did not succeed')
        final = fresh_stationary(node,latest,time.monotonic())
        delta = max(abs(final['positions'][k]-v) for k,v in zip(ARM,target))
        execution.update(final=final, maximum_target_error_rad=delta, reached=delta <= .005)
        if not execution['reached']:
            raise ValueError('independent joint feedback did not confirm pre-grasp')
    finally:
        action.destroy()


def follow_approach(node, latest, obj, motion, witness, out, inserted, observed, execution, backoff=False, *,
                    displace_target=False, live_correction=False):
    from audit_vertical import request as read_sample
    from geometry_msgs.msg import Pose
    from rosidl_runtime_py.set_message import set_message_fields
    expected = read_sample(motion / f'{witness}-0-0.cdr')['waypoints'][0]
    prior = read_sample(motion / f'{witness}-0-80.cdr')['waypoints'][0]
    pitch = latest.get('live_pitch')
    if pitch:
        expected = {k:pitch[0]['expected_grasp'][k] for k in ('position','orientation')}
        prior = pitch[0]['expected_pregrasp']
    start = fresh_stationary(node,latest,time.monotonic())
    robot = RobotState(is_diff=True)
    robot.joint_state.name = list(start['positions'])
    robot.joint_state.position = list(start['positions'].values())
    fk = GetPositionFK.Request(fk_link_names=['panda_hand'],robot_state=robot)
    fk.header.frame_id = 'panda_link0'
    now = service(node,GetPositionFK,'/compute_fk',fk,3.)
    if (now.error_code.val != 1 or len(now.pose_stamped) != 1
            or now.pose_stamped[0].header.frame_id != 'panda_link0'):
        raise ValueError('current pre-grasp FK unavailable')
    measured = message_to_ordereddict(now.pose_stamped[0].pose)
    if (dist([measured['position'][k] for k in 'xyz'],[prior['position'][k] for k in 'xyz']) > .001
            or rotation_distance(measured,prior) > .01):
        raise ValueError('pre-grasp FK differs from the audited approach start')
    # Request a new guarded Cartesian motion from the measured start.
    from copy import deepcopy
    initial_center = [getattr(obj.pose.position,k) for k in 'xyz']
    side = latest.get('side_metric')
    if live_correction:
        from live_corrected_scene import install
        side.capture('pre_approach',out,initial_center)
        obj,inserted,observed,expected = install(node,out,obj,inserted,side.live_lease.reference,expected,
            endpoint_reference=pitch[0]['reference_center_m'] if pitch else None)
    waypoints = []
    for i in range(1,81):
        t = i / 80.
        data = deepcopy(expected)
        for k in 'xyz':
            data['position'][k] = measured['position'][k]*(1.-t) + expected['position'][k]*t
        sample = Pose()
        set_message_fields(sample,data)
        waypoints.append(sample)
    req = GetCartesianPath.Request(start_state=robot,group_name='panda_arm',link_name='panda_hand',
        waypoints=waypoints, max_step=.001, avoid_collisions=True)
    req.header.frame_id = 'panda_link0'
    req.max_velocity_scaling_factor = .15
    req.max_acceleration_scaling_factor = .15
    reply = service(node,GetCartesianPath,'/compute_cartesian_path',req,8.)
    atomic(out/'approach_plan_request.json',message_to_ordereddict(req))
    atomic(out/'approach_plan_reply.json',message_to_ordereddict(reply))
    if reply.error_code.val != 1 or reply.fraction != 1.:
        raise ValueError(f'fresh Cartesian approach incomplete: {reply.fraction}')
    path = reply.solution.joint_trajectory
    if (not 2 <= len(path.points) <= 4096 or len(path.joint_names) != 7 or set(path.joint_names) != set(ARM)
            or any(len(p.positions) != 7 or not all(isfinite(q) for q in p.positions) for p in path.points)):
        raise ValueError('fresh approach geometry invalid')
    from trajectory_msgs.msg import JointTrajectoryPoint
    original = list(path.points)
    if sum(dist(a.positions,b.positions) for a,b in zip(original,original[1:])) > .5:
        raise ValueError('approach exceeds bounded joint path length')
    dense = [JointTrajectoryPoint(positions=list(original[0].positions))]
    for a,b in zip(original,original[1:]):
        intervals = max(1,ceil(dist(a.positions,b.positions)/.015))
        for i in range(1,intervals+1):
            dense.append(JointTrajectoryPoint(positions=[x+(y-x)*i/intervals for x,y in zip(a.positions,b.positions)]))
    path.points = dense
    origin = [measured['position'][k] for k in 'xyz']
    end = [expected['position'][k] for k in 'xyz']
    delta = [b-a for a,b in zip(origin,end)]
    length2 = sum(d*d for d in delta)
    low,high = (.074,.086) if live_correction else (.079,.081)
    if not low**2 <= length2 <= high**2:
        raise ValueError('wrong approach distance')

    def verify_geometry(trajectory, label, reverse=False):
        points = trajectory.joint_trajectory
        if (not 2 <= len(points.points) <= 256
                or any(dist(a.positions,b.positions) > .03 for a,b in zip(points.points,points.points[1:]))):
            raise ValueError('fresh approach contains a joint jump or exceeds the FK work bound')
        client = node.create_client(GetPositionFK,'/compute_fk')
        readings = []
        deadline = time.monotonic()+8.
        try:
            if not client.wait_for_service(timeout_sec=2.):
                raise ValueError('FK service unavailable')
            last = float('-inf')
            for p in points.points:
                for k,q in zip(points.joint_names,p.positions):
                    robot.joint_state.position[robot.joint_state.name.index(k)] = q
                sample = await_future(node,client.call_async(fk),max(.001,deadline-time.monotonic()))
                if (time.monotonic() >= deadline or sample.error_code.val != 1 or len(sample.pose_stamped)!=1
                        or sample.pose_stamped[0].header.frame_id != 'panda_link0'):
                    raise ValueError('approach FK missing or expired')
                pose = message_to_ordereddict(sample.pose_stamped[0].pose)
                xyz = [pose['position'][k] for k in 'xyz']
                progress = sum((p-a)*d for p,a,d in zip(xyz,origin,delta))/length2
                error = dist(xyz,[a + min(1.,max(0.,progress))*d for a,d in zip(origin,delta)])
                if reverse:
                    progress = 1.-progress
                rot = rotation_distance(pose,expected)
                if (not -.01 <= progress <= 1.01 or progress < last-.002 or not error <= .001 or not rot <= .01):
                    raise ValueError('approach FK deviates from the intended line or attitude')
                readings.append(dict(progress=progress, position_error_m=error, rotation_error_rad=rot))
                last = progress
            if abs(readings[0]['progress']) > .01 or abs(last-1.) > .01:
                raise ValueError('approach FK does not cover the full segment')
            prefix = 'backoff' if reverse else 'approach'
            atomic(out/f'{prefix}_fk_{label}.json',dict(samples=readings, trajectory_sha256=trajectory_digest(trajectory)))
        finally:
            node.destroy_client(client)
    verify_geometry(reply.solution,'input')
    def simulator_observation(after):
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            pose, received = latest.get('gazebo_pose', (None, 0.))
            if pose is not None and after < received and time.monotonic()-received <= .25:
                return dict(pose=message_to_ordereddict(pose), received_monotonic_s=received)
        raise ValueError('independent Gazebo pose sample unavailable')

    independent_before = simulator_observation(time.monotonic())
    views = latest.get('compare_views')
    if views:
        before_views = views.capture('pre_approach',out)
    side = latest.get('side_metric')
    if side and not live_correction:
        side.capture('pre_approach',out,latest['rgbd_reference']['position_m'])
    endpoint = dict(zip(path.joint_names,path.points[-1].positions))
    record = execution['approach'] = dict(sent=False,reached=False)
    dispatch(node,latest,obj,reply.solution,[endpoint[k] for k in ARM],out,record,inserted,observed,
             prefix='approach_',floor=.005,geometry_check=verify_geometry,
             expected_observation=initial_center if live_correction else None)
    independent_after = simulator_observation(time.monotonic())
    if displace_target:
        from simulator_target_shift import displace
        if dist(*[[o['pose']['position'][axis] for axis in 'xyz']
                  for o in (independent_before,independent_after)])>.002:
            raise ValueError('target moved before the diagnostic displacement')
        independent_after = displace(node,out,independent_after,fresh_stationary(node,latest,time.monotonic()),
                                    simulator_observation,service)
    from approach_rgbd_observation import evaluate, stamp
    settled_ns = node.get_clock().now().nanoseconds
    observations = latest['rgbd_observations']
    initial = observations.paired(stamp(latest['pose']))
    limit = time.monotonic()+2.
    while time.monotonic() < limit:
        rclpy.spin_once(node,timeout_sec=.05)
    window = evaluate(latest['rgbd_reference'],
                      [row for key in observations.poses if (row := observations.paired(key)) is not None],
                      settled_ns)
    window['first_post_approach_pair'] = initial
    if latest.get('observe_top_visibility_guard'):
        window['visibility_refusals'] = [row for key,row in observations.visibility_refusals.items()
                                         if key>settled_ns]
    atomic(out/'rgbd_post_approach.json',window)
    if side:
        if 'closure_check_inputs' in latest:
            from live_closure_check import observe_closure
            inputs = latest['closure_check_inputs']
            side.live_lease.closure_check = lambda online: observe_closure(
                out,*inputs,online,inserted,record['final']['positions'],
                observe_target=simulator_observation,target_before=independent_after,
                inject_shift=latest.get('closure_interlock_shift',False),
                prepared=latest.get('prepared_closure_checker'),
                gazebo_close=latest.get('gazebo_close_probe'),gazebo_lift=latest.get('gazebo_lift_probe',False),
                place_center=latest.get('gazebo_transfer_center'),pitch=pitch)
        side.capture('endpoint',out,latest['rgbd_reference']['position_m'])
    if views:
        from compare_live_views import summarize
        after_views = views.capture('endpoint',out)
        atomic(out/'view_comparison.json',dict(metrics=summarize(before_views,after_views),
                rgb_only=True, pose_admitted=False, closure_authorized=False, qualification=False))
    poses = [item['pose'] for item in (independent_before, independent_after)]
    physical_delta = dist(*[[pose['position'][k] for k in 'xyz'] for pose in poses])
    physical_rot = rotation_distance(*poses)
    record.update(gazebo_before=independent_before,gazebo_after=independent_after,
                  gazebo_translation_m=physical_delta,gazebo_rotation_rad=physical_rot)
    # The box must still agree with the inserted pose after the arm stops.
    sample = latest['pose']
    p = sample.pose.position
    age = node.get_clock().now().nanoseconds*1e-9-(sample.header.stamp.sec+sample.header.stamp.nanosec*1e-9)
    target_delta = dist((p.x,p.y,p.z),(obj.pose.position.x,obj.pose.position.y,obj.pose.position.z))
    record.update(target_delta_m=target_delta,target_age_s=age)
    if not (physical_delta <= .002 and physical_rot <= .017453292519943295):
        raise ValueError('independent Gazebo target moved after open approach')
    if sample.header.frame_id != 'panda_link0' or not 0. <= age <= .5 or target_delta > .002 or not window['compatible']:
        if backoff:
            pose = [p.x,p.y,p.z]
            if (sample.header.frame_id != 'panda_link0' or not 0. <= age <= .5 or not all(map(isfinite,pose))
                    or not .002 < target_delta <= .025 or len(window['samples']) < 3
                    or any(x['visibility'] != 'LOW_VISIBLE_AREA' or dist(pose,x['position_m']) > .002
                           for x in window['samples'])):
                raise ValueError('visual uncertainty is not bounded for backoff')
            recovery = execution['backoff'] = dict(sent=False,reached=False,closure_authorized=False)
            recover_view(node,latest,obj,out,inserted,observed,execution,record,recovery,pose,verify_geometry)
        raise ValueError('target observation changed after the open approach')


def recover_view(node,latest,obj,out,inserted,observed,execution,approach,recovery,estimate,verify_geometry):
    from copy import deepcopy
    from moveit_msgs.msg import RobotTrajectory
    from rosidl_runtime_py.set_message import set_message_fields
    from trajectory_msgs.msg import JointTrajectoryPoint
    from approach_rgbd_observation import evaluate
    from run import octets
    from audit_vertical import read

    # Retain both observed object hypotheses. Neither is silently ignored.
    obstacle = deepcopy(obj)
    obstacle.id = 'rgbd_backoff_uncertain_box'
    obstacle.pose.position.x,obstacle.pose.position.y,obstacle.pose.position.z = estimate
    original = scene(node)
    if scene_authority(inserted) != scene_authority(original):
        raise ValueError('scene changed before backoff')
    diff = PlanningScene(is_diff=True)
    diff.robot_state.is_diff = True
    diff.world.collision_objects = [obstacle]
    if not service(node,ApplyPlanningScene,'/apply_planning_scene',ApplyPlanningScene.Request(scene=diff),3.).success:
        raise ValueError('uncertainty geometry not acknowledged')
    extended = scene(node)
    previous = {m.id:m for m in original.world.collision_objects}
    objects = {m.id:m for m in extended.world.collision_objects}
    actual = objects.pop(obstacle.id,None)
    if (objects != previous or len(extended.world.collision_objects) != len(previous)+1
            or scene_authority(extended)[:5] != scene_authority(original)[:5]
            or extended.robot_state.attached_collision_objects or actual is None):
        raise ValueError('unrelated scene geometry changed')
    # The witness records the exact normalized geometry submitted to retiming.
    normalized = message_to_ordereddict(actual)
    from panda_manipulation.execution_scene_readback import _pose
    from panda_manipulation.geometry import compose_pose
    actual_pose = compose_pose(_pose(normalized['pose']),_pose(normalized['primitive_poses'][0]),'world')
    z = .72 if actual.header.frame_id == 'world' else 0.
    if (actual.header.frame_id not in ('world','panda_link0') or actual.primitives != obstacle.primitives
            or len(actual.primitive_poses) != 1 or actual.meshes or actual.planes
            or dist(list(actual_pose.position.as_dict().values()), [estimate[0],estimate[1],estimate[2]+z]) > 1e-6
            or rotation_distance(actual_pose.as_dict(),message_to_ordereddict(obstacle.pose)) > 1e-5):
        raise ValueError('normalized alternative obstacle differs')
    atomic(out/'backoff_uncertainty.json',normalized)
    retained = RobotTrajectory()
    set_message_fields(retained,octets(read(out/'approach_execution_request.json')['trajectory']))
    if trajectory_digest(retained) != approach['trajectory_sha256']:
        raise ValueError('reverse input does not match executed approach')
    trajectory = RobotTrajectory()
    path = trajectory.joint_trajectory
    path.joint_names = retained.joint_trajectory.joint_names
    path.points = [JointTrajectoryPoint(positions=list(point.positions))
                   for point in reversed(retained.joint_trajectory.points)]
    target = dict(zip(path.joint_names,path.points[-1].positions))
    if max(abs(execution['final']['positions'][k]-target[k]) for k in ARM) > .001:
        raise ValueError('backoff does not return to the measured pre-grasp')
    atomic(out/'backoff_input.json',message_to_ordereddict(trajectory))
    dispatch(node,latest,obj,trajectory,[target[k] for k in ARM],out,recovery,extended,observed,
             prefix='backoff_',floor=.005,expected_observation=estimate,
             geometry_check=lambda traj,label: verify_geometry(traj,label,reverse=True))
    settled = node.get_clock().now().nanoseconds
    limit = time.monotonic()+2.
    while time.monotonic() < limit:
        rclpy.spin_once(node,timeout_sec=.05)
    obs = latest['rgbd_observations']
    window = evaluate(latest['rgbd_reference'],
                      [row for key in obs.poses if (row := obs.paired(key)) is not None],settled)
    atomic(out/'rgbd_post_backoff.json',window)
    recovery.update(visual_recovered=window['compatible'], frames=len(window['samples']))
