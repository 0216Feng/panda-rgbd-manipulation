"""Plan-only motion from an admitted live simulator state to audited pre-grasp joints."""
import argparse
from errno import ENODATA
from math import dist, isfinite
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import String
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, CollisionObject
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.controlled_target_snapshot import validate_snapshot
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.sensor_runtime import read_owned_sdk_sensor
from panda_manipulation.start_scene_admission import replay_readback, paired_admission_errors

from audit_grasp_edges import inspect
from audit_vertical import digest, read, request
from capture_controlled_rgbd_snapshot import source_initialization_complete
from run_gazebo_physics_benchmark import isolated_trial_environment
from run import octets


def joint_map(message):
    assert len(message.name) == len(message.position) and len(set(message.name)) == len(message.name)
    result = dict(zip(message.name,message.position))
    assert all(isfinite(result[k]) for k in ARM)
    return result


def build_goal(admitted, target, world_target):
    if len(target) != 7 or not all(isfinite(v) for v in target):
        raise ValueError('expected finite Panda pre-grasp goal')
    start = admitted['joint_state']
    goal = MoveGroup.Goal()
    goal.planning_options.plan_only = True
    goal.planning_options.replan = False
    scene = goal.planning_options.planning_scene_diff
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene.world.collision_objects = [world_target]
    request = goal.request
    request.group_name = 'panda_arm'
    request.pipeline_id = 'ompl'
    request.planner_id = 'RRTConnectkConfigDefault'
    request.num_planning_attempts = 1
    request.allowed_planning_time = 5.
    request.max_velocity_scaling_factor = .15
    request.max_acceleration_scaling_factor = .15
    request.start_state.is_diff = True
    js = request.start_state.joint_state
    js.name, js.position = start['names'], start['positions']
    request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=k, position=q, tolerance_above=.0005, tolerance_below=.0005, weight=1.)
        for k,q in zip(ARM,target)])]
    return goal


def await_future(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or future.result() is None:
        raise RuntimeError('live ROS observation timed out')
    return future.result()


def validated_path(response, begin, target):
    result = response.result
    trajectory = result.planned_trajectory
    path = trajectory.joint_trajectory
    if response.status != 4 or result.error_code.val != 1:
        return dict(plan_passed=False, reason='MoveGroup rejected candidate',
                    status=response.status, code=result.error_code.val)
    if (len(path.joint_names) != 7 or set(path.joint_names) != set(ARM)
            or not 2 <= len(path.points) <= 4096 or trajectory.multi_dof_joint_trajectory.points):
        raise ValueError('unexpected planning result shape')
    rows, times = [], []
    indices = [path.joint_names.index(k) for k in ARM]
    for point in path.points:
        if len(point.positions) != 7 or not all(isfinite(v) for v in point.positions):
            raise ValueError('nonfinite planned joint values')
        rows.append([point.positions[i] for i in indices])
        times.append(point.time_from_start.sec*10**9 + point.time_from_start.nanosec)
    if (times[0] < 0 or any(a >= b for a,b in zip(times,times[1:]))
            or max(abs(a-b) for a,b in zip(rows[0],begin)) > .005
            or max(abs(a-b) for a,b in zip(rows[-1],target)) > .00051):
        raise ValueError('planner changed the fresh start, exact goal, or timing')
    return dict(plan_passed=True, points=len(rows), duration_s=times[-1]/1e9,
                path_length_rad=sum(dist(a,b) for a,b in zip(rows,rows[1:])),
                actual_start_rad=rows[0], actual_goal_rad=rows[-1])


def run(args):
    repeat_binding = None
    if args.world_y_transfer_repeats:
        from audit_world_y_repeats import audit as audit_repeats

        repeats = audit_repeats(args.world_y_transfer_repeats,args.live_depth_plan)
        if not repeats['all_lifts_passed']:
            raise ValueError('world-Y transfer requires all three fixed lift repeats to pass')
        repeat_binding = dict(plan_sha256=repeats['plan_sha256'],
            results_sha256=[row['result_sha256'] for row in repeats['attempts']],
            traces_sha256=[row['trace_sha256'] for row in repeats['attempts']])
    out = args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected fresh local run')
    evidence = inspect(args.edges,args.contact,args.motion)
    committed = read(args.edge_audit)
    if evidence != committed or not evidence['admitted']:
        raise ValueError('fixed-edge admission differs from the archived audit')
    survey = read(args.survey)
    archived = survey['pipeline_result']['start_scene_admission']
    replay_readback(archived)
    capture = args.capture
    snap = read(capture/'snapshot.json')
    validate_snapshot(snap)
    source = read(capture/'result.json')
    runtime = source['sensor_runtime_before']
    world = capture/'world.sdf'
    if (source['final_state'] != 'SUCCESS' or not source['strict_shutdown_verified']
            or snap['body']['world_sha256'] != archived['world_sha256']
            or digest(world) != archived['world_sha256']):
        raise ValueError('capture and admission world do not match')
    goals = {}
    for key in evidence['admitted']:
        scene = request(args.motion / f'{key}-0-80.cdr')['start_state']['joint_state']
        values = dict(zip(scene['name'],scene['position']))
        if any(values[k] != .035 for k in ('panda_finger_joint1','panda_finger_joint2')):
            raise ValueError('pregrasp was not checked with the original open hand')
        goal = tuple(values[k] for k in ARM)
        goals.setdefault(goal,[]).append(key)
    if args.execute_pregrasp_sim:
        goals = {goal: aliases for goal, aliases in goals.items() if '2-1-1-0' in aliases}
        if len(goals) != 1:
            raise ValueError('one audited negative-Y shifted branch is required')
    corrected = pitch = None
    if args.corrected_reference:
        from audit_online_reference import audit as audit_online
        from audit_reference_geometry import regrade
        corrected = regrade(args.corrected_reference,world,args.survey,args.edge_audit)
        observation = audit_online(args.corrected_reference,world)
        if corrected['verdict']!='CORRECTED_GOAL_REQUIRES_REVALIDATION' or (
                observation['summary']['reason']!='stream_expired'):
            raise ValueError('corrected planning needs an archived nominal reference')
        goals = {goal:aliases for goal,aliases in goals.items() if '2-1-1-0' in aliases}
        if len(goals)!=1:
            raise ValueError('expected one corrected planning branch')
    if args.pitch_screen:
        from pitch_pregrasp_candidate import load_candidate
        geometry = corrected
        if args.live_pitch_plan:
            from audit_corrected_plan import audit as audit_plan
            screened_plan = audit_plan(args.live_pitch_plan)
            geometry = read(args.live_pitch_plan/'corrected_reference.json')
        seed,pitch_endpoint,pitch = load_candidate(args.pitch_screen,args.pitch_source,geometry)
        if args.live_pitch_plan:
            if screened_plan.get('pitch_candidate')!=pitch:
                raise ValueError('execution pitch branch did not pass the matching plan-only replay')
            if read(args.live_pitch_plan/'plan.json')['world_sha256']!=digest(world):
                raise ValueError('pitch plan-only replay used a different world')
            pitch['reference_center_m'] = geometry['candidate_center_m']
            branch = args.pitch_screen/'7.5'/'0.cdr'
            pitch['payload_parameters_sha256'] = read(args.pitch_screen/'result.json')['parameters_sha256']
        goals = {seed:['screened_12.5_deg']}
    if args.depth_screen:
        from depth_pregrasp_candidate import load_candidate
        geometry = corrected
        if args.live_depth_plan:
            from audit_corrected_plan import audit as audit_plan
            screened_plan = audit_plan(args.live_depth_plan)
            geometry = read(args.live_depth_plan/'corrected_reference.json')
        seed,pitch_endpoint,pitch = load_candidate(
            args.depth_screen,args.pitch_source,geometry,args.depth_offset_mm,args.screen_translation_axis)
        if args.live_depth_plan:
            screen = read(args.depth_screen/'result.json')
            if (screened_plan.get('pitch_candidate')!=pitch
                    or read(args.live_depth_plan/'plan.json')['world_sha256']!=digest(world)):
                raise ValueError('execution depth branch differs from the same-world plan-only replay')
            index = next(i for i,row in enumerate(screen['rows']) if row['offset_mm']==args.depth_offset_mm)
            branch = args.depth_screen/str(index)/'0.cdr'
            pitch['reference_center_m'] = geometry['candidate_center_m']
            pitch['payload_parameters_sha256'] = screen['parameters_sha256']
        goals = {seed:[f'screened_{args.screen_translation_axis}_{args.depth_offset_mm:g}_mm']}
    if args.replay_loaded_routes:
        goals = {goal:aliases for goal,aliases in goals.items() if '2-1-1-0' in aliases}
        if len(goals)!=1:
            raise ValueError('expected one replay branch')
    out.mkdir()
    if corrected:
        atomic(out/'corrected_reference.json',corrected)
    if pitch:
        atomic(out/'pitch_candidate.json',pitch)
    side = None
    top = None
    if args.observe_side_metric:
        from side_rgbd_metric import derive_world
        world, side = derive_world(world,out,Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro'),
                                   args.side_mount)
        if args.fuse_side_depth:
            world, top = derive_world(world,out,Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro'),
                args.near_top_mount,filename='dual_camera_world.sdf',receipt_name='near_top_binding.json',
                topic_root='/near_top_metric',frame='near_top_metric_camera_frame')
    if repeat_binding:
        _, tested_world_sha, tested_survey_sha = repeats['cohort'][0]
        tested_checker, tested_parameters = repeats['closure_fingerprints'][0]
        if (digest(world)!=tested_world_sha or digest(args.survey)!=tested_survey_sha
                or digest(args.closure_checker)!=tested_checker
                or digest(args.closure_parameters)!=tested_parameters):
            raise ValueError('transfer world, survey or closure implementation differs from repeats')
    atomic(out/'plan.json',dict(policy=('live_pregrasp_transit_execute_sim_v1' if args.execute_pregrasp_sim
        else 'live_pregrasp_transit_plan_only_v1'), source_commit=subprocess.check_output(
        ['git','-c',f'safe.directory={Path.cwd()}','rev-parse','HEAD'],text=True).strip(),
        original_audit_sha256=digest(args.edge_audit), world_sha256=digest(world),
        survey_sha256=digest(args.survey), runtime=runtime, goals=[dict(joints=list(k), aliases=v) for k,v in goals.items()],
        execute_pregrasp_sim=args.execute_pregrasp_sim, backoff_sim=args.observe_backoff_sim,
        **({'target_shift_sim':True} if args.displace_target_sim else {}),
        **({'native_depth_probe_sha256':digest(args.native_depth_probe)} if args.native_depth_probe else {}),
        **({'ros_depth_probe_sha256':digest(args.ros_depth_probe)} if args.ros_depth_probe else {}),
        **({'bridge_publish_probe_sha256':digest(args.bridge_publish_probe)} if args.bridge_publish_probe else {}),
        **({'compare_depth_qos':True} if args.compare_depth_qos else {}),
        **({'reliable_observation_depth':True} if args.reliable_observation_depth else {}),
        **({'observe_live_lease':True} if args.observe_live_lease else {}),
        **({'live_corrected_approach':True} if args.live_corrected_approach else {}),
        **({'observe_live_closure':True} if args.closure_checker else {}),
        **({'closure_interlock_shift':True} if args.closure_interlock_shift else {}),
        **({'prepared_closure_checker':True} if args.prepare_closure_checker else {}),
        **({'gazebo_close_probe':True} if args.gazebo_close_probe else {}),
        **({'gazebo_lift_probe':True} if args.gazebo_lift_probe else {}),
        **({'gentle_lift':True} if args.gentle_lift else {}),
        **({'trace_lift_contact':True} if args.trace_lift_contact else {}),
        **({'gazebo_lift_hold':True} if args.gazebo_lift_hold else {}),
        **({'gazebo_transfer_probe':True} if args.gazebo_transfer_probe else {}),
        **({'capture_loaded_suffix':True} if args.capture_loaded_suffix else {}),
        **({'execute_loaded_reorientation':True} if args.execute_loaded_reorientation else {}),
        **({'execute_loaded_descent':True} if args.execute_loaded_descent else {}),
        **({'execute_loaded_release':True} if args.execute_loaded_release else {}),
        **({'execute_loaded_retreat':True} if args.execute_loaded_retreat else {}),
        **({'execute_loaded_home':True} if args.execute_loaded_home else {}),
        **({'rgbd_top_visibility_gate':.5} if args.observe_top_visibility_guard else {}),
        **({'estimator_refusal_handover':True} if args.estimator_refusal_handover else {}),
        **({'estimator_bound_full_diagnostic':True} if args.estimator_bound_full_diagnostic else {}),
        **({'observe_acquisition_feedback':True} if args.observe_acquisition_feedback else {}),
        **({'defer_acquisition_shadow':True} if args.defer_acquisition_shadow else {}),
        **({'use_acquisition_guard':True} if args.use_acquisition_guard else {}),
        **({'stamped_joint_history':True} if args.use_acquisition_guard else {}),
        **({'inject_stale_guard_descent':True} if args.inject_stale_guard_descent else {}),
        **({'pause_lease_world':True} if args.pause_lease_world else {}),
        **({'interrupt_oblique_bridge':True} if args.interrupt_oblique_bridge else {}),
        **({'corrected_reference_sha256':digest(out/'corrected_reference.json')} if corrected else {}),
        **({'pitch_candidate_sha256':digest(out/'pitch_candidate.json')} if pitch else {}),
        **({('live_world_y_plan_sha256' if args.screen_translation_axis=='world-y' else
             'live_depth_plan_sha256'):digest(args.live_depth_plan/'corrected_plan_result.json')}
           if args.live_depth_plan else {}),
        **({'world_y_transfer_repeat_binding':repeat_binding} if repeat_binding else {}),
        **({'near_top_mount':args.near_top_mount} if args.near_top_mount!='near_top' else {}),
        **({'replay_loaded_routes':True} if args.replay_loaded_routes else {}),
        **({'replay_loaded_descent':True} if args.replay_loaded_descent else {}),
        **({'replay_measured_connection':True} if args.replay_measured_connection else {}),
        **({'gentle_transfer':True} if args.gentle_transfer else {}),
        physical_success=False, qualification=False))
    env = isolated_trial_environment(1)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):
        env.pop(key,None)
        os.environ.pop(key,None)
    os.environ.update({key: env[key] for key in ('ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','GZ_PARTITION')})
    rclpy.init()
    node = rclpy.create_node('readonly_pregrasp_transit',parameter_overrides=[Parameter('use_sim_time',value=True)])
    latest = {}
    latest['defer_acquisition_shadow'] = args.defer_acquisition_shadow
    latest['use_acquisition_guard'] = args.use_acquisition_guard
    latest['inject_stale_guard_descent'] = args.inject_stale_guard_descent
    if args.observe_acquisition_feedback:
        from geometry_msgs.msg import TransformStamped
        from panda_manipulation.loaded_transfer_watch import ACQUISITION_TOPIC, AcquiredPoseReceipts, gazebo_world_binding
        latest['acquisition_world_binding'] = gazebo_world_binding(world)
        receipts = latest['acquisition_feedback'] = AcquiredPoseReceipts(latest['acquisition_world_binding'])
        node.create_subscription(TransformStamped,ACQUISITION_TOPIC,
            lambda m: receipts.push_transform(m,node.get_clock().now().nanoseconds,time.monotonic()),
            qos_profile_sensor_data)
    if args.observe_top_visibility_guard:
        latest['observe_top_visibility_guard'] = True
    if args.live_pitch_plan or args.live_depth_plan:
        latest['live_pitch'] = (pitch,branch)
    if args.gazebo_close_probe:
        from gazebo_closure_probe import ClosureProbe
        latest['gazebo_close_probe'] = ClosureProbe(node,latest)
        latest['gazebo_lift_probe'] = args.gazebo_lift_probe
        latest['gentle_lift'] = args.gentle_lift
        latest['trace_lift_contact'] = args.trace_lift_contact
        latest['gazebo_lift_hold'] = args.gazebo_lift_hold
        if args.gazebo_transfer_probe:
            from panda_manipulation.object_placement_goal import admit
            place = read(args.survey.parent/'experiment_config.json')['place_center']
            if place!=[.5,-.3,.041]:
                raise ValueError('transfer requires the audited negative-Y placement center')
            latest['gazebo_transfer_center'] = place
            latest['capture_loaded_suffix'] = args.capture_loaded_suffix
            if args.execute_loaded_reorientation:
                latest['live_suffix_setup'] = (args.execute_loaded_reorientation,args.suffix_timed_audit,
                    args.suffix_checker,args.suffix_fk_build,args.closure_parameters)
                latest['execute_loaded_descent'] = args.execute_loaded_descent
                latest['live_release_setup'] = (args.execute_loaded_release,args.release_audit
                    ) if args.execute_loaded_release else None
                latest['execute_loaded_retreat'] = args.execute_loaded_retreat
                latest['execute_loaded_home'] = args.execute_loaded_home
            latest['gentle_transfer'] = args.gentle_transfer
            placement = admit(world,Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro'),place[:2])
            atomic(out/'transfer_placement_admission.json',placement)
    if side:
        from side_rgbd_metric import SideMetric
        latest['side_metric'] = SideMetric(node,side,reliable=args.reliable_observation_depth)
        if top:
            from fuse_side_depth import DualMetric
            witness = None
            if args.observe_silhouette:
                from live_silhouette_witness import SilhouetteWitness
                witness = SilhouetteWitness(node)
            live_lease = None
            if args.observe_live_lease:
                from live_reference_lease import LiveLease
                live_lease = LiveLease(node,pause_world=args.pause_lease_world,
                    joint_witness=latest if args.live_corrected_approach else None)
                live_lease.stop_after_closure_check = args.estimator_bound_full_diagnostic
            latest['side_metric'] = DualMetric(node,latest['side_metric'],
                SideMetric(node,top,reliable=args.reliable_observation_depth),witness,live_lease)
    if args.compare_showcase_rgb:
        from compare_live_views import LiveViews
        latest['compare_views'] = LiveViews(node)
    if args.use_acquisition_guard:
        from stamped_joint_history import StampedJointHistory
        latest['stamped_joint_history'] = StampedJointHistory()

    def joint_feedback(message):
        received = time.monotonic()
        latest.update(joints=message,joint_observation=(message,received))
        if args.use_acquisition_guard:
            latest['stamped_joint_history'].push(message,received)

    node.create_subscription(JointState,'/joint_states',joint_feedback,qos_profile_sensor_data)
    node.create_subscription(PoseStamped,'/detected_object_pose',lambda m: latest.update(pose=m),10)
    if args.execute_approach_sim:
        from approach_rgbd_observation import Observations
        observations = latest['rgbd_observations'] = Observations()
        if args.estimator_refusal_handover:
            latest['side_metric'].live_lease.refusal_source = observations
        node.create_subscription(PoseStamped,'/detected_object_pose',observations.pose,10)
        node.create_subscription(String,'/rgbd_target_detection',observations.diagnostic,10)
        node.create_subscription(Pose,'/gazebo/target_pose',
            lambda m: latest.update(gazebo_pose=(m,time.monotonic())),qos_profile_sensor_data)
    admission = node.create_client(Trigger,'/shared_start_scene_admission')
    planner = ActionClient(node,MoveGroup,'/move_action')
    command = ['ros2','launch','--noninteractive','panda_manipulation','capture_controlled_rgbd.launch.py',
               f'world:={world.resolve()}','enable_start_scene_admission:=true']
    if args.execute_pregrasp_sim:
        if args.capture.name != 'input' or snap['body']['acquisition_binding']['policy'] != 'python_negative_y_contact_endpoint_source_v1':
            raise ValueError('execution diagnostic requires the admitted negative-Y Gazebo capture')
        command.append('enable_transit_execution_diagnostic:=true')
    if args.observe_top_visibility_guard:
        command.append('rgbd_minimum_top_area_ratio:=0.5')
    if args.observe_acquisition_feedback:
        command.append('observe_acquired_target_pose:=true')
    if args.compare_showcase_rgb:
        command.append('observe_showcase_rgb:=true')
    if side:
        command.append('observe_side_metric:=true')
    if top:
        command.append('observe_near_top_metric:=true')
    if corrected or args.replay_loaded_routes:
        launch_file = Path('src/panda_manipulation/launch/capture_controlled_rgbd.launch.py').resolve()
        command[3:5] = [str(launch_file)]
        command.append('enable_clearance_diagnostic:=true')
    if args.bridge_publish_probe:
        from shlex import quote
        launch_file = Path('src/panda_manipulation/launch/capture_controlled_rgbd.launch.py').resolve()
        command[3:5] = [str(launch_file)]
        command.append('diagnostic_depth_bridge_prefix:=env LD_PRELOAD='+
                       quote(str(args.bridge_publish_probe.resolve())))
    execution = dict(sent=False, reached=False)
    rows, errors, cleanup = [], [], None
    strict = False
    process = thread = None
    probes = {}
    prepared = None
    logfile = out/'launch.log'
    from run_mtc_gazebo_smoke import stop_gazebo_service, stop_owned_group
    from check_ros_graph_smoke import shutdown_report
    try:
        process = subprocess.Popen(command,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                   text=True,start_new_session=True)
        if args.closure_checker and args.prepare_closure_checker:
            from live_closure_check import PreparedChecker
            prepared = PreparedChecker(args.closure_checker.resolve(),args.closure_parameters.resolve(),
                                       out/'live_closure')
            latest['prepared_closure_checker'] = prepared
        if args.interrupt_oblique_bridge:
            diagnostic = latest['side_metric']
            diagnostic.live_lease.bridge_outage = (diagnostic.cameras,process,logfile)
        for name,binary in (('native',args.native_depth_probe),('ros',args.ros_depth_probe)):
            if binary:
                with (out/f'{name}_probe.log').open('x') as probe_log:
                    probe_env = dict(env)
                    probe_env.pop('PANDA_DEPTH_QOS_COMPARE',None)
                    if name=='ros' and args.compare_depth_qos:
                        probe_env['PANDA_DEPTH_QOS_COMPARE'] = '1'
                    probes[name] = subprocess.Popen([str(binary.resolve()),str(out/f'{name}_depth.csv')],
                        env=probe_env,stdout=probe_log,stderr=subprocess.STDOUT)
        import threading
        def drain():
            with logfile.open('x') as file:
                for line in process.stdout:
                    file.write(line)
                    file.flush()
        # Keep consuming the same pipe during cooperative shutdown.
        thread = threading.Thread(target=drain,daemon=True)
        thread.start()
        deadline = time.monotonic()+100
        while time.monotonic() < deadline and process.poll() is None:
            rclpy.spin_once(node,timeout_sec=.1)
            try:
                ready_log = logfile.exists() and source_initialization_complete(logfile.read_text())
            except OSError as error:
                if error.errno!=ENODATA:
                    raise
                ready_log = False
            if (latest.get('joints') and latest.get('pose') and admission.service_is_ready()
                    and (prepared is None or prepared.ready())
                    and planner.server_is_ready() and ready_log):
                break
        else:
            raise RuntimeError('fresh simulator graph did not reach readiness')
        sensor = read_owned_sdk_sensor(logfile,process.pid,env,runtime)
        atomic(out/'actual_sensor.json',sensor)
        initial_pose = snap['body']['selected_pose']['position']
        events = survey['pipeline_result']['private_prediction_events']
        saved_object, = [o for o in events[0]['source_expected']['world']['collision_objects']
                         if o['id'] == 'target_cube']
        for number,(target, aliases) in enumerate(goals.items(),1):
            response = await_future(node,admission.call_async(Trigger.Request()),3.)
            if not response.success:
                raise ValueError('shared live admission refused: '+response.message)
            live = replay_readback(json.loads(response.message))
            comparison = archived
            if side:
                derived = (top or side)['derived_sha256']
                if live['world_sha256'] != derived or live['expected_geometry'] != archived['expected_geometry']:
                    raise ValueError('side metric world is not the registered sensor-only derivative')
                comparison = dict(archived, world_sha256=derived)
            if paired_admission_errors(comparison,live):
                raise ValueError('live robot model, scene or start differs from archived evidence')
            measured = latest['pose']
            pose = measured.pose.position
            age = node.get_clock().now().nanoseconds*1e-9-(measured.header.stamp.sec+measured.header.stamp.nanosec*1e-9)
            if (measured.header.frame_id != 'panda_link0' or not 0. <= age <= .5
                    or dist([pose.x,pose.y,pose.z],[initial_pose[k] for k in 'xyz']) > .002):
                raise ValueError('fresh RGB-D pose differs from the audited input')
            atomic(out/f'admission-{number}.json',live)
            obj = CollisionObject()
            set_message_fields(obj, octets(saved_object))
            obj.header.frame_id = 'panda_link0'
            obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = pose.x, pose.y, pose.z
            if args.replay_loaded_routes:
                if args.replay_measured_connection:
                    from replay_measured_connection import replay
                    replay(node,out,args.replay_loaded_routes,obj,descent=args.connection_descent,
                           measured=args.replay_measured_connection,nominal=args.connection_nominal)
                elif args.replay_loaded_descent:
                    from replay_loaded_descent import replay
                    replay(node,out,args.replay_loaded_routes,obj)
                else:
                    from replay_loaded_routes import replay
                    replay(node,out,args.replay_loaded_routes,obj,gentle=args.gentle_transfer)
                break
            if corrected:
                if dist([pose.x,pose.y,pose.z],corrected['planned_center_m'])>.002:
                    raise ValueError('fresh original reference disagrees with corrected replay source')
                obj.pose.position.x,obj.pose.position.y,obj.pose.position.z = corrected['candidate_center_m']
            if args.execute_approach_sim:
                from approach_rgbd_observation import stamp
                key = stamp(measured)
                limit = time.monotonic()+.5
                while observations.paired(key) is None and time.monotonic() < limit:
                    rclpy.spin_once(node,timeout_sec=.02)
                reference = observations.paired(key)
                if reference is None:
                    raise ValueError('planned pose has no matching RGB-D diagnostics')
                latest['rgbd_reference'] = reference
                atomic(out/'rgbd_reference.json',reference)
            goal = build_goal(live,target,obj)
            assert goal.planning_options.plan_only
            goal_handle = await_future(node,planner.send_goal_async(goal),5.)
            if not goal_handle.accepted:
                raise ValueError('MoveGroup refused the plan-only goal')
            reply = await_future(node,goal_handle.get_result_async(),15.)
            start = dict(zip(live['joint_state']['names'],live['joint_state']['positions']))
            row = validated_path(reply,[start[k] for k in ARM],target)
            after = joint_map(latest['joints'])
            drift = max(abs(after[k]-start[k]) for k in ARM)
            if drift > .005:
                raise ValueError('robot moved during plan-only diagnostic')
            row.update(aliases=aliases, joint_drift_rad=drift, fresh_pose_age_s=age)
            atomic(out/f'goal-{number}.json',message_to_ordereddict(goal))
            atomic(out/f'reply-{number}.json',message_to_ordereddict(reply))
            rows.append(row)
            if corrected:
                from plan_corrected_reference import plan
                endpoint = Pose()
                set_message_fields(endpoint, request(args.motion/'2-1-1-0-0-0.cdr')['waypoints'][0])
                if not row['plan_passed']:
                    raise ValueError('corrected transit planning failed')
                receipt = plan(node,out,obj,corrected,dict(zip(ARM,target)),live,endpoint,
                               reply.result.planned_trajectory,pitch_endpoint=pitch_endpoint if pitch else None,
                               pitch=pitch)
                atomic(out/'corrected_plan_result.json',receipt)
            if args.execute_pregrasp_sim:
                if not row['plan_passed']:
                    raise ValueError('fresh transit planning failed')
                from execute_live_transit import execute
                if args.closure_checker:
                    latest['closure_check_inputs'] = (args.motion,args.closure_checker.resolve(),
                                                     args.closure_parameters.resolve())
                    latest['closure_interlock_shift'] = args.closure_interlock_shift
                approach = (args.motion,'2-1-1-0') if args.execute_approach_sim else None
                execute(node,latest,obj,reply.result.planned_trajectory,target,out,logfile,execution,approach,
                        args.observe_backoff_sim, displace_target=args.displace_target_sim,
                        live_correction=args.live_corrected_approach)
    except (ValueError,TypeError,RuntimeError,OSError,KeyError,AssertionError) as error:
        errors.append(f'{type(error).__name__}: {error}')
    finally:
        if prepared is not None:
            prepared.close()
        for name,probe in probes.items():
            running = probe.poll() is None
            if running:
                probe.terminate()
            try:
                probe.wait(timeout=3)
            except subprocess.TimeoutExpired:
                probe.kill()
                probe.wait()
                errors.append(f'{name} depth probe did not stop cleanly')
            if not running or 'SUBSCRIBED' not in (out/f'{name}_probe.log').read_text().splitlines():
                errors.append(f'{name} depth probe exited early or did not confirm subscriptions')
        if process is not None:
            service = stop_gazebo_service(env,logfile,process.pid)
            cleanup = stop_owned_group(process,15)
            thread.join(timeout=3.)
            cleanup['gazebo_stop_service'] = service
            log = logfile.read_text()
            from capture_controlled_rgbd_snapshot import source_shutdown_errors
            health = shutdown_report(log,cleanup['graceful_launch_exit'])
            shutdown_errors = source_shutdown_errors(health,cleanup)
            errors.extend(shutdown_errors)
            strict = not shutdown_errors and not thread.is_alive()
            if thread.is_alive() or (not execution['sent'] and (
                    'Received new action goal' in log or 'Executing trajectory' in log)):
                errors.append('unexpected motion or incomplete launch cleanup')
            atomic(out/'cleanup.json',cleanup)
        planner.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
    atomic(out/'result.json',dict(rows=rows, errors=errors, passed=sum(r['plan_passed'] for r in rows),
        expected=len(goals), strict_shutdown=strict,
        commands=execution['sent'], execution=execution, approach_executed=execution.get('approach',{}).get('sent',False),
        physical_grasp=False, qualification=False))
    print(rows, errors, flush=True)
    return 1 if errors else 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('edges','edge-audit','contact','motion','survey','capture','output'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--execute-pregrasp-sim', action='store_true')
    parser.add_argument('--execute-approach-sim', action='store_true')
    parser.add_argument('--observe-top-visibility-guard',action='store_true')
    parser.add_argument('--estimator-refusal-handover',action='store_true')
    parser.add_argument('--estimator-bound-full-diagnostic',action='store_true')
    parser.add_argument('--observe-acquisition-feedback',action='store_true')
    parser.add_argument('--defer-acquisition-shadow',action='store_true')
    parser.add_argument('--use-acquisition-guard',action='store_true')
    parser.add_argument('--inject-stale-guard-descent',action='store_true')
    parser.add_argument('--observe-backoff-sim', action='store_true')
    parser.add_argument('--compare-showcase-rgb', action='store_true')
    parser.add_argument('--observe-side-metric', action='store_true')
    parser.add_argument('--fuse-side-depth', action='store_true')
    parser.add_argument('--observe-silhouette', action='store_true')
    parser.add_argument('--displace-target-sim', action='store_true')
    parser.add_argument('--native-depth-probe', type=Path)
    parser.add_argument('--ros-depth-probe', type=Path)
    parser.add_argument('--bridge-publish-probe', type=Path)
    parser.add_argument('--compare-depth-qos', action='store_true')
    parser.add_argument('--reliable-observation-depth', action='store_true')
    parser.add_argument('--observe-live-lease', action='store_true')
    parser.add_argument('--pause-lease-world', action='store_true')
    parser.add_argument('--interrupt-oblique-bridge', action='store_true')
    parser.add_argument('--corrected-reference', type=Path)
    parser.add_argument('--pitch-screen',type=Path)
    parser.add_argument('--pitch-source',type=Path)
    parser.add_argument('--depth-screen',type=Path)
    parser.add_argument('--depth-offset-mm',type=float,choices=(-6.,-3.,-1.5,3.))
    parser.add_argument('--live-depth-plan',type=Path)
    parser.add_argument('--screen-translation-axis',choices=('depth','world-y'),default='depth')
    parser.add_argument('--world-y-transfer-repeats',type=Path)
    parser.add_argument('--capture-loaded-suffix',action='store_true')
    parser.add_argument('--execute-loaded-reorientation',type=Path)
    parser.add_argument('--execute-loaded-descent',action='store_true')
    parser.add_argument('--execute-loaded-release',type=Path)
    parser.add_argument('--execute-loaded-retreat',action='store_true')
    parser.add_argument('--execute-loaded-home',action='store_true')
    parser.add_argument('--release-audit',type=Path)
    parser.add_argument('--suffix-timed-audit',type=Path)
    parser.add_argument('--suffix-checker',type=Path)
    parser.add_argument('--suffix-fk-build',type=Path)
    parser.add_argument('--live-pitch-plan',type=Path)
    parser.add_argument('--replay-loaded-routes', type=Path)
    parser.add_argument('--replay-loaded-descent', action='store_true')
    parser.add_argument('--replay-measured-connection', type=Path)
    parser.add_argument('--connection-descent', type=Path)
    parser.add_argument('--connection-nominal', type=Path)
    parser.add_argument('--live-corrected-approach', action='store_true')
    parser.add_argument('--closure-checker',type=Path)
    parser.add_argument('--closure-interlock-shift',action='store_true')
    parser.add_argument('--prepare-closure-checker',action='store_true')
    parser.add_argument('--gazebo-close-probe',action='store_true')
    parser.add_argument('--gazebo-lift-probe',action='store_true')
    parser.add_argument('--gentle-lift',action='store_true')
    parser.add_argument('--trace-lift-contact',action='store_true')
    parser.add_argument('--gazebo-lift-hold',action='store_true')
    parser.add_argument('--gazebo-transfer-probe',action='store_true')
    parser.add_argument('--gentle-transfer',action='store_true')
    parser.add_argument('--closure-parameters',type=Path)
    parser.add_argument('--side-mount', choices=('showcase','elevated','near_top'), default='showcase')
    parser.add_argument('--near-top-mount',choices=('near_top','near_top_opposite'),default='near_top')
    args = parser.parse_args()
    if args.execute_approach_sim and not args.execute_pregrasp_sim:
        parser.error('approach requires guarded pre-grasp simulation execution')
    if args.observe_backoff_sim and not args.execute_approach_sim:
        parser.error('backoff requires the open-approach simulation diagnostic')
    if args.compare_showcase_rgb and not args.execute_approach_sim:
        parser.error('dual-view recording requires the open-approach simulation diagnostic')
    if args.observe_side_metric and not args.execute_approach_sim:
        parser.error('side metric recording requires the open-approach simulation diagnostic')
    if args.side_mount != 'showcase' and not args.observe_side_metric:
        parser.error('alternate mount requires side metric recording')
    if args.fuse_side_depth and (not args.observe_side_metric or args.side_mount != 'showcase'):
        parser.error('fusion requires the existing side mount and near-top sensor')
    if args.near_top_mount!='near_top' and (not args.fuse_side_depth or not args.live_pitch_plan):
        parser.error('alternate near-top mount requires the live pitch depth diagnostic')
    if args.observe_silhouette and (not args.fuse_side_depth or args.observe_backoff_sim):
        parser.error('silhouette recording requires dual depth during the open approach, with no backoff')
    if args.displace_target_sim and not args.observe_silhouette:
        parser.error('target shift requires the open-approach silhouette diagnostic')
    if args.native_depth_probe and not args.observe_silhouette:
        parser.error('native depth probe requires the synchronized witness diagnostic')
    if args.ros_depth_probe and not args.native_depth_probe:
        parser.error('independent ROS comparison requires the native depth probe')
    if args.bridge_publish_probe and not args.ros_depth_probe:
        parser.error('bridge publish tracing requires both independent subscribers')
    if args.compare_depth_qos and not args.bridge_publish_probe:
        parser.error('QoS comparison requires bridge publish tracing')
    if args.reliable_observation_depth and not args.observe_silhouette:
        parser.error('Reliable depth is restricted to the observation-only silhouette diagnostic')
    if args.observe_live_lease and not args.reliable_observation_depth:
        parser.error('live lease witness requires Reliable diagnostic depth')
    if args.pause_lease_world and (not args.observe_live_lease or args.displace_target_sim):
        parser.error('world pause requires the nominal live lease diagnostic')
    if args.interrupt_oblique_bridge and (
            not args.observe_live_lease or args.pause_lease_world or args.displace_target_sim
            or args.bridge_publish_probe):
        parser.error('bridge interruption requires the nominal isolated live lease diagnostic')
    if args.corrected_reference and (args.execute_pregrasp_sim or args.observe_side_metric):
        parser.error('corrected reference is restricted to isolated plan-only validation')
    if ((not (args.pitch_screen or args.depth_screen))!=(args.pitch_source is None)
            or args.pitch_screen and (not (args.corrected_reference or args.live_pitch_plan) or args.replay_loaded_routes)):
        parser.error('screened grasp requires its source and one validated diagnostic mode')
    if ((args.depth_screen is None)!=(args.depth_offset_mm is None)
            or args.depth_screen and (not (args.corrected_reference or args.live_depth_plan)
                or args.pitch_screen or args.replay_loaded_routes)):
        parser.error('depth screening requires a validated diagnostic mode and explicit screened offset')
    handover_close = (args.estimator_refusal_handover and args.observe_top_visibility_guard
        and args.live_corrected_approach and args.live_depth_plan
        and args.screen_translation_axis=='world-y' and args.depth_offset_mm==-6.
        and args.prepare_closure_checker and (not args.gazebo_lift_probe or args.estimator_bound_full_diagnostic)
        and (args.gazebo_close_probe or args.closure_interlock_shift))
    if args.estimator_bound_full_diagnostic and not (
            handover_close and args.gazebo_close_probe and args.gazebo_lift_probe
            and args.gazebo_transfer_probe and args.execute_loaded_home
            and not args.closure_interlock_shift):
        parser.error('estimator-bound full diagnostic requires the complete guarded Gazebo chain')
    if args.observe_acquisition_feedback and not args.estimator_bound_full_diagnostic:
        parser.error('acquisition feedback is comparison-only in the complete isolated diagnostic')
    if args.defer_acquisition_shadow and not args.observe_acquisition_feedback:
        parser.error('simulated delay can affect only an explicitly enabled passive shadow')
    if args.use_acquisition_guard and (not args.observe_acquisition_feedback or args.defer_acquisition_shadow):
        parser.error('acquisition control is isolated to the stamped full diagnostic')
    if args.inject_stale_guard_descent and not args.use_acquisition_guard:
        parser.error('stale guard probe requires the explicit isolated acquisition guard')
    if args.live_depth_plan and (not args.depth_screen or not args.live_corrected_approach
            or args.corrected_reference or args.live_pitch_plan or not (args.gazebo_lift_probe or handover_close)
            or args.gazebo_transfer_probe and not args.world_y_transfer_repeats or args.gazebo_lift_hold):
        parser.error('live depth requires a validated corrected lift-only simulation')
    if args.screen_translation_axis=='world-y' and (not args.depth_screen or not (
            args.corrected_reference or args.live_depth_plan and (args.trace_lift_contact or handover_close)
            and args.prepare_closure_checker and not args.gentle_lift)):
        parser.error('live world-Y requires a verified plan and the prepared, traced nominal lift')
    if args.depth_screen and args.depth_offset_mm not in (
            (-6.,3.) if args.screen_translation_axis=='world-y' else (-3.,-1.5)):
        parser.error('offset is not registered for the selected screening axis')
    if args.world_y_transfer_repeats and not (
            args.screen_translation_axis=='world-y' and args.depth_offset_mm==-6.
            and args.live_depth_plan and args.gazebo_transfer_probe and not args.gentle_transfer):
        parser.error('repeat evidence only enables the nominal minus-6 mm guarded transfer')
    if args.capture_loaded_suffix and not args.world_y_transfer_repeats:
        parser.error('suffix capture requires the guarded minus-6 mm transfer')
    suffix = (args.execute_loaded_reorientation,args.suffix_timed_audit,args.suffix_checker,args.suffix_fk_build)
    if any(suffix) and (not all(suffix) or not args.capture_loaded_suffix):
        parser.error('reorientation requires suffix capture and all four audited replay inputs')
    if args.execute_loaded_descent and not all(suffix):
        parser.error('descent requires a verified same-run reorientation')
    if bool(args.execute_loaded_release)!=bool(args.release_audit) or (
            args.execute_loaded_release and not args.execute_loaded_descent):
        parser.error('release requires verified same-run descent and audited retreat geometry')
    if args.execute_loaded_retreat and not args.execute_loaded_release:
        parser.error('retreat requires same-run measured release')
    if args.execute_loaded_home and not args.execute_loaded_retreat:
        parser.error('Home requires verified same-run retreat')
    if args.observe_top_visibility_guard and (not args.execute_approach_sim
            or not handover_close and (args.closure_checker or args.live_corrected_approach)
            or args.observe_backoff_sim
            or args.displace_target_sim and not args.estimator_refusal_handover):
        parser.error('visibility guard is isolated to an unmodified open-approach observation')
    if args.estimator_refusal_handover and not (
            args.observe_top_visibility_guard and args.observe_live_lease and args.fuse_side_depth
            and args.observe_silhouette and not args.pause_lease_world and not args.interrupt_oblique_bridge):
        parser.error('estimator-refusal handover requires a guarded open trial with both independent depth views')
    if args.live_pitch_plan and (not args.pitch_screen or not args.live_corrected_approach
            or args.corrected_reference or not args.gazebo_lift_probe or args.gazebo_transfer_probe):
        parser.error('live pitch requires validated corrected lift-only simulation')
    if args.replay_loaded_routes and (args.execute_pregrasp_sim or args.observe_side_metric or args.corrected_reference):
        parser.error('loaded route replay is isolated and plan-only')
    if args.replay_loaded_descent and (not args.replay_loaded_routes or args.gentle_transfer):
        parser.error('descent requires a plan-only replay source and fixed descent timing')
    connection = (args.replay_measured_connection,args.connection_descent,args.connection_nominal)
    if any(connection) and (not all(connection) or not args.replay_loaded_routes
                            or args.replay_loaded_descent or args.gentle_transfer):
        parser.error('measured connection requires all three evidence inputs in plan-only replay mode')
    if args.live_corrected_approach and (not args.observe_live_lease or args.observe_backoff_sim
            or args.displace_target_sim or args.pause_lease_world or args.interrupt_oblique_bridge):
        parser.error('live correction requires the nominal open-only live lease diagnostic')
    if ((args.closure_checker is None)!=(args.closure_parameters is None)
            or (args.closure_checker and not args.live_corrected_approach)):
        parser.error('closure check requires checker and model parameters in the live corrected diagnostic')
    if args.closure_interlock_shift and not args.closure_checker:
        parser.error('closure displacement requires online closure checking')
    if args.prepare_closure_checker and not args.closure_checker:
        parser.error('preloading requires an online closure checker')
    if args.gazebo_close_probe and (not args.prepare_closure_checker or args.closure_interlock_shift):
        parser.error('Gazebo closure requires a prepared checker and no injected displacement')
    if args.gazebo_lift_probe and not args.gazebo_close_probe:
        parser.error('Gazebo lift requires the conditional simulator close probe')
    if args.gentle_lift and not args.gazebo_lift_probe:
        parser.error('gentle lift requires the simulator lift probe')
    if args.trace_lift_contact and (not args.gazebo_lift_probe or
            args.gazebo_transfer_probe and not args.world_y_transfer_repeats):
        parser.error('lift contact tracing requires a lift without transfer')
    if args.gazebo_transfer_probe and not args.gazebo_lift_probe:
        parser.error('Gazebo transfer requires the verified physical lift probe')
    if args.gentle_transfer and not (args.gazebo_transfer_probe or args.replay_loaded_routes):
        parser.error('gentle timing is restricted to the loaded transfer diagnostics')
    if args.gazebo_lift_hold and (not args.gazebo_lift_probe or args.gazebo_transfer_probe):
        parser.error('stationary hold requires a verified lift and excludes transfer')
    raise SystemExit(run(args))
