"""One fresh negative-Y Gazebo transit. No approach, attachment, hand action or carry."""
import argparse
from math import dist
import os
from pathlib import Path
import re
import subprocess
import time

import rclpy
from geometry_msgs.msg import Pose,PoseStamped,TransformStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject,PlanningScene
from rclpy.action import ActionClient
from rclpy.action.graph import get_action_names_and_types
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import Trigger
import json
import yaml
from panda_manipulation.capture_log import NativeCaptureLog,readback_errors as log_errors
from panda_manipulation.controlled_target_snapshot import static_joint_input_skews
from panda_manipulation.geometry import PoseSpec,Quaternion,Vector3
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import replay_readback,joint_record,MAX_AGE_S
from panda_manipulation import sensor_runtime,regression_scene
from capture_controlled_rgbd_snapshot import source_initialization_complete,source_shutdown_errors
from check_ros_graph_smoke import shutdown_report
from run_gazebo_physics_benchmark import isolated_trial_environment,DEFAULT_WORLD_PATH
from run_mtc_gazebo_smoke import stop_gazebo_service,stop_owned_group
from approach_rgbd_observation import Observations,stamp,evaluate
from check_live_transit import ARM,await_future,build_goal,validated_path
from execute_live_transit import execute,scene_authority
from fresh_outside_source import screen_observation
from check_standoff import arm,digest,read
from audit_nominal_clearance_deadline import ROOT,require,serialize
from audit_fresh_outside_chain import load_cdr


def view(row,joint,now_ns,now,reference=None):
    detection=row['detection'];lineage=detection['input_lineage'];pub=row['publication_stamp_ns']
    skews=static_joint_input_skews(joint['stamp_ns'],dict(publication_header=dict(stamp_ns=pub),detection=detection))
    require(detection['state']=='DETECTED' and all(re.fullmatch('[a-f0-9]{64}',lineage[k]) for k in
            ('points_data_sha256','rgb_data_sha256')) and all(0<=now_ns-lineage[k]<=500_000_000 for k in skews)
            and 0<=now-row['receipt_monotonic_s']<=.5,'expired or unverifiable live RGB-D frame')
    if reference is not None:
        first=reference['detection']['input_lineage']
        require(all(lineage[k]>first[k] for k in ('rgb_stamp_ns','points_stamp_ns','pose_publication_stamp_ns'))
                and dist(row['position_m'],reference['position_m'])<=.002,'target moved or old visual input reused')
    return skews


def final_age_check(row,joint,reference,ros,now):
    require(0<=ros-joint['stamp_ns']<=round(MAX_AGE_S*1e9)
            and 0<=now-joint['received_monotonic_s']<=MAX_AGE_S,'joint receipt expired while recording dispatch gate')
    return view(row,joint,ros,now,reference)


def arrival_view(node,obs,latest,ref,final,*,raw_ready=None):
    floor=max(round(final['stamp_s']*1e9),node.get_clock().now().nanoseconds)
    until=time.monotonic()+2.;rows=[];used=set()
    while time.monotonic()<until:
        rclpy.spin_once(node,timeout_sec=.025)
        p=latest['pose'];row=obs.paired(stamp(p))
        if row is None or row['publication_stamp_ns'] in used:continue
        lineage=row['detection']['input_lineage']
        if min(lineage[k] for k in ('points_stamp_ns','rgb_stamp_ns'))<=floor:continue
        if raw_ready is not None and not raw_ready(lineage):continue
        msg,at=latest['joint_observation'];now=time.monotonic();ros=node.get_clock().now().nanoseconds
        try:
            joint=joint_record(msg,ros*1e-9,now-at,check_home=False,steady_now_s=now)
        except ValueError:
            continue
        require(max(abs(q-final['positions'][k]) for k,q in zip(joint['names'],joint['positions']))<.001,
                'robot moved during post-arrival observation')
        skews=static_joint_input_skews(joint['stamp_ns'],dict(publication_header=dict(stamp_ns=stamp(p)),detection=row['detection']))
        if not all(0<=ros-lineage[k]<=500_000_000 for k in skews) or not 0<=now-row['receipt_monotonic_s']<=.5:continue
        used.add(row['publication_stamp_ns']);rows.append(dict(row,joint=joint))
        if len(evaluate(ref,rows,floor)['samples'])>=3:break
    return evaluate(ref,rows,floor)


def open_endpoint_metrics(fk,final,goal):
    from scipy.spatial.transform import Rotation
    got=fk.pose([final['positions'][k] for k in ARM])
    return dict(hand_position_error_m=dist(got[:3],goal[:3]),
                hand_angle_error_rad=(Rotation.from_quat(got[3:]).inv()*Rotation.from_quat(goal[3:])).magnitude())


def run(out,enable,observe=False,plan_approach=False,vertical_checker=None,checker_sha=None,move_open=False,visibility=False,bisector=False,sensors=False,shift=False,shift_suite=False,jaw_side=False,recenter=False,recenter_checker=None,recenter_sha=None,close_after=False,lift_preview=False,lift_checker=None,lift_sha=None,carry_checker=None,carry_sha=None,direct=False,compact=False,placement_checker=None,placement_sha=None,share_posture=False,finish_workcell=False,installed_fk_sha=None):
    require(out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),'fresh local output required')
    if vertical_checker:
        vertical_checker=vertical_checker.resolve()
        require(vertical_checker.is_relative_to(ROOT/'artifacts/runs') and digest(vertical_checker)==checker_sha,
                'vertical geometry checker differs')
    require(bool(vertical_checker)==bool(checker_sha) and (not move_open or vertical_checker and enable and plan_approach),
            'open movement requires explicit vertical checks and arrival vision')
    require(not visibility or vertical_checker and observe,'visibility screen requires actual post-arrival reobservation')
    require(not bisector or vertical_checker and visibility,'bisector requires screened open-hand geometry')
    require(not sensors or move_open and bisector,'endpoint sensor contrast requires checked bisector approach')
    require(not shift or sensors,'post-stop shift requires paired raw observations')
    require(not shift_suite or shift,'cross-axis controls require the post-stop test fixture')
    require(not recenter or jaw_side and sensors and not shift,'recenter preview requires side view and unperturbed world')
    require(bool(recenter_checker)==bool(recenter_sha),'recenter checker identity required')
    require(not close_after or recenter_checker,'hand trial requires a verified executed recenter')
    require(not lift_preview or close_after,'lift prediction requires physical contact')
    require(bool(lift_checker)==bool(lift_sha),'missing loaded checker identity')
    require(bool(carry_checker)==bool(carry_sha),'missing transfer checker identity')
    require(not direct or carry_checker,'diagonal applies only to a verified carry')
    require(not compact or direct,'compact generation applies only to this audited workcell profile')
    require(bool(placement_checker)==bool(placement_sha),'missing placement checker identity')
    require(not share_posture or placement_checker,'posture allocation requires checked placement profile')
    require(not finish_workcell or share_posture and placement_checker,'full workcell requires checked shared-posture descent')
    if placement_checker:
        placement_checker=placement_checker.resolve()
        require(compact and placement_checker.is_relative_to(ROOT/'artifacts/runs') and digest(placement_checker)==placement_sha
                and lift_sha==carry_sha==placement_sha,'loaded placement requires the matched envelope checker')
    if carry_checker:
        carry_checker=carry_checker.resolve()
        require(lift_checker and carry_checker.is_relative_to(ROOT/'artifacts/runs') and digest(carry_checker)==carry_sha,
                'transfer requires checked lift and pinned carry checker')
    if lift_checker:
        lift_checker=lift_checker.resolve()
        require(lift_preview and lift_checker.is_relative_to(ROOT/'artifacts/runs') and digest(lift_checker)==lift_sha,'invalid loaded checker')
    if recenter_checker:
        recenter_checker=recenter_checker.resolve()
        require(recenter and recenter_checker.is_relative_to(ROOT/'artifacts/runs') and digest(recenter_checker)==recenter_sha,
                'recenter command requires pinned spline checker')
    require(not jaw_side or shift_suite or recenter,'side calibration study requires the registered displacement suite or a timing preview')
    git=['git','-c',f'safe.directory={ROOT}']
    require(not subprocess.check_output(git+['status','--porcelain'],cwd=ROOT).strip(),'clean committed source required')
    commit=subprocess.check_output(git+['rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    baseline=read(ROOT/'artifacts/baselines/center_peer_negative_y_20261119/evidence.json')['center']
    installed_model=None
    if finish_workcell:
        from ament_index_python.packages import get_package_share_directory
        from panda_manipulation.installed_model_identity import verify
        from replay_certified_carry_pair import configured_model_parameters
        share=Path(get_package_share_directory('panda_manipulation'))
        model=configured_model_parameters(dict(finger_contact_profile='flat_pad_v1'))
        identity_file='config/jazzy_flat_pad_identity.yaml'
        require(digest(share/identity_file)==digest(ROOT/'src/panda_manipulation'/identity_file),
                'installed identity profile differs from the frozen worktree')
        installed_model=verify(model['robot_description'],model['robot_description_semantic'],share,
                               yaml.safe_load((share/identity_file).read_text()))
    selection=sensor_runtime.select_sensor_library(ROOT,'serialized');runtime=sensor_runtime.freeze_sensor_runtime(selection)
    layout='obstacle.negative_y_barrier.01'
    sdf,_=regression_scene.prepare_world(DEFAULT_WORLD_PATH.read_bytes(),layout)
    data,_,_=sensor_runtime.prepare_sensor_world(sdf,selection,'absolute_sdf')
    out.mkdir();world=out/('base_world.sdf' if jaw_side else 'world.sdf');world.write_bytes(data)
    side=None
    if jaw_side:
        from side_rgbd_metric import derive_world
        world,side=derive_world(world,out,ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro',
            profile='jaw_side',filename='world.sdf',receipt_name='jaw_view_binding.json')
    env=sensor_runtime.sensor_environment(isolated_trial_environment(1),selection)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    for key in ('ROS_LOCALHOST_ONLY','ROS_STATIC_PEERS'):env.pop(key,None);os.environ.pop(key,None)
    os.environ.update({k:env[k] for k in ('ROS_DOMAIN_ID','GZ_PARTITION','ROS_AUTOMATIC_DISCOVERY_RANGE')})
    require(not observe or enable,'post-arrival observation requires one unloaded transit')
    require(not plan_approach or observe,'open approach planning requires verified post-arrival vision')
    command=['ros2','launch','--noninteractive','panda_manipulation','capture_controlled_rgbd.launch.py',
             f'world:={world}','enable_start_scene_admission:=true','enable_transit_execution_diagnostic:=true','finger_contact_profile:=flat_pad_v1']
    if move_open:command.append('observe_acquired_target_pose:=true')
    if jaw_side:command.append('observe_side_metric:=true')
    if lift_checker:command.append('pair_rgbd_acquisitions:=true')
    atomic(out/'plan.json',dict(commit=commit,command=command,execute=enable,scene=layout,world_sha256=digest(world),
        controller_limit=17 if finish_workcell else 13 if placement_checker else 6 if carry_checker else 5 if lift_checker else 4 if close_after else 3 if recenter_checker else 2 if move_open else 1,hand_goals=3 if finish_workcell else int(close_after),maximum_computation_s=40.,phase='loaded_placement' if placement_checker else 'loaded_transfer' if carry_checker else 'contact_lift' if lift_checker else 'unloaded_pregrasp',qualification=False,
        observe_arrival=observe,preview_open_approach=plan_approach,vertical_checker_sha256=checker_sha,
        execute_open_approach=move_open,visibility_screen=visibility,bisector=bisector,observe_endpoint_sensors=sensors,
        post_stop_shift=shift,cross_axis_control=shift_suite,jaw_side_observer=jaw_side,recenter_preview=recenter,
        execute_recenter=bool(recenter_checker),recenter_checker_sha256=recenter_sha,close_after_recenter=close_after,
        preview_contact_lift=lift_preview,lift_checker_sha256=lift_sha,carry_checker_sha256=carry_sha,direct_transfer=direct,compact_generation=compact,
        placement_checker_sha256=placement_sha,share_posture=share_posture,finish_workcell=finish_workcell,installed_model=installed_model,installed_fk_sha256=installed_fk_sha))
    rclpy.init();node=rclpy.create_node('live_outside_pregrasp',parameter_overrides=[Parameter('use_sim_time',value=True)])
    obs=Observations();latest={};execution=dict(sent=False,reached=False);errors=[]
    recorder=None
    hand=None
    if sensors:
        from endpoint_sensor_capture import EndpointSensors
        recorder=EndpointSensors(node,side)
    def on_pose(msg):latest.update(pose=msg);obs.pose(msg)
    from collections import deque
    latest['joint_window']=deque(maxlen=32)
    def on_joint(msg):
        pair=(msg,time.monotonic());latest['joint_window'].append(pair);latest.update(joint_observation=pair,joints=msg)
    node.create_subscription(PoseStamped,'/detected_object_pose',on_pose,10)
    node.create_subscription(String,'/rgbd_target_detection',obs.diagnostic,10)
    node.create_subscription(JointState,'/joint_states',on_joint,qos_profile_sensor_data)
    if move_open:
        from panda_manipulation.loaded_transfer_watch import AcquiredPoseReceipts,gazebo_world_binding
        from collections import deque
        receipts=AcquiredPoseReceipts(gazebo_world_binding(world));truth=deque(maxlen=16384 if finish_workcell else 4096)
        def target_motion(msg):
            receipts.push_transform(msg,node.get_clock().now().nanoseconds,time.monotonic())
            if receipts.rows and (not truth or receipts.rows[-1]['sequence']>truth[-1]['sequence']):
                truth.append(receipts.rows[-1])
                if finish_workcell:
                    sample=truth[-1];p=Pose();t=msg.transform.translation
                    p.position.x,p.position.y,p.position.z=t.x,t.y,t.z;p.orientation=msg.transform.rotation
                    latest['gazebo_pose']=(p,sample['steady_s'])
        node.create_subscription(TransformStamped,'/gazebo/target_pose_acquired',target_motion,qos_profile_sensor_data)
    admission=node.create_client(Trigger,'/shared_start_scene_admission')
    end=time.monotonic()+.6
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
    require(node.get_node_names()==[node.get_name()] and not get_action_names_and_types(node),'nonisolated ROS graph')
    planner=ActionClient(node,MoveGroup,'/move_action')
    if close_after:
        from gazebo_closure_probe import ClosureProbe
        hand=ClosureProbe(node,latest)
    result=dict(qualification=False,physical_grasp=False,execution=execution,errors=errors,plan_only=not enable)
    worker=None
    with NativeCaptureLog(out/'launch.log') as log:
        process=subprocess.Popen(command,cwd=ROOT,env=env,stdout=log.stream,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            startup=time.monotonic()+100.
            while time.monotonic()<startup and process.poll() is None:
                rclpy.spin_once(node,timeout_sec=.1)
                if ('joints' in latest and 'pose' in latest and admission.service_is_ready() and planner.server_is_ready()
                        and source_initialization_complete(log.path.read_text())):break
            else:
                startup_state=dict(joints='joints' in latest,pose='pose' in latest,admission=admission.service_is_ready(),
                    move_group=planner.server_is_ready(),controllers=source_initialization_complete(log.path.read_text()),
                    ros_ns=node.get_clock().now().nanoseconds,poses=len(obs.poses),detections=len(obs.status),
                    rgb=len(recorder.rgb) if recorder else None,cluster=len(recorder.cloud) if recorder else None,
                    side=len(recorder.side_clouds) if recorder else None,process_exit=process.poll())
                atomic(out/'startup_refusal.json',startup_state);raise RuntimeError('world not ready: '+str(startup_state))
            atomic(out/'sdk.json',sensor_runtime.read_owned_sdk_sensor(log.path,process.pid,env,runtime))
            require(all([p.node_name for p in node.get_publishers_info_by_topic(k)]==['rgbd_target_pose_estimator']
                        for k in ('/detected_object_pose','/rgbd_target_detection')),'unverified RGB-D publisher')
            started=time.monotonic()
            result['task_started_monotonic_s']=started
            def budget():
                elapsed=time.monotonic()-started
                if placement_checker:require(elapsed<240.,'240 s coordinator deadline reached')
                if 'terminal_monotonic_s' in execution:elapsed-=execution['terminal_monotonic_s']-execution['issued_monotonic_s']
                op=result.get('open_execution',{})
                if recenter and 'terminal_monotonic_s' in op:elapsed-=op['terminal_monotonic_s']-op['issued_monotonic_s']
                correction=result.get('recenter_execution',{})
                if 'terminal_monotonic_s' in correction:elapsed-=correction['terminal_monotonic_s']-correction['issued_monotonic_s']
                lift=result.get('physical_lift',{})
                if 'terminal_monotonic_s' in lift:elapsed-=lift['terminal_monotonic_s']-lift['issued_monotonic_s']
                carry=result.get('physical_transfer',{})
                if 'terminal_monotonic_s' in carry:elapsed-=carry['terminal_monotonic_s']-carry['issued_monotonic_s']
                for s in result.get('placement_stages',[]):
                    if 'terminal_monotonic_s' in s:elapsed-=s['terminal_monotonic_s']-s['issued_monotonic_s']
                for op in result.get('suffix',{}).values():
                    if 'terminal_monotonic_s' in op:elapsed-=op['terminal_monotonic_s']-op['wait_started_monotonic_s']
                require(elapsed<40.,'original 40 s computation budget exhausted')
                return elapsed
            def admitted():
                budget()
                ans=await_future(node,admission.call_async(Trigger.Request()),3.)
                require(ans.success,'start admission refused: '+ans.message[:180])
                state=replay_readback(json.loads(ans.message))
                expected=installed_model['raw_urdf'] if installed_model else baseline['model_sha256']
                if (state['robot_description_sha256']!=expected or installed_model and state['robot_description_semantic_sha256']!=installed_model['srdf']
                        or state['world_sha256']!=digest(world) or state['joint_publisher']['node_name']!='joint_state_broadcaster'):
                    atomic(out/'admission_difference.json',dict(expected_urdf=expected,actual_urdf=state['robot_description_sha256'],
                        expected_world=digest(world),actual_world=state['world_sha256'],actual_srdf=state['robot_description_semantic_sha256'],
                        joint_publisher=state['joint_publisher']['node_name']))
                    raise ValueError('model, world or joints differ')
                return state
            def paired(joint,reference=None):
                end=time.monotonic()+.4
                while time.monotonic()<end:
                    budget();p=latest['pose'];row=obs.paired(stamp(p))
                    if row is not None and (reference is None or row['publication_stamp_ns']>reference['publication_stamp_ns']):
                        view(row,joint,node.get_clock().now().nanoseconds,time.monotonic(),reference)
                        return row
                    rclpy.spin_once(node,timeout_sec=.005)
                raise ValueError('current live pose has no matched diagnostics')
            a=admitted();atomic(out/'initial.json',a);ref=paired(a['joint_state']);atomic(out/'reference.json',ref)
            sensor_ref=ref
            if recorder:
                if shift or recenter:
                    rows,_=recorder.collect(out,'source_sensors',obs,latest,dict(zip(a['joint_state']['names'],a['joint_state']['positions'])),1)
                    sensor_ref,=rows;atomic(out/'sensor_reference.json',sensor_ref)
                else:recorder.capture(out,'source_sensors',[ref])
            target=PoseSpec('panda_link0',Vector3(*ref['position_m']),Quaternion(0.,0.,0.,1.))
            local=out/'generated'
            def produce(dest):
                return screen_observation(a,target,ROOT/'artifacts/runs/panda_analytic_adapter_20261119',dest,
                    dict(live_observation_sha256=digest(out/'reference.json'),live_admission_sha256=digest(out/'initial.json')),
                    balance=True,vertical_checker=vertical_checker,visibility_world=world if visibility else None,bisector=bisector,
                    session_binary=placement_checker if finish_workcell else None,installed_fk_sha=installed_fk_sha)
            if compact:
                from native_generation import generate
                screened=generate(local,produce,compact=True)
            else:screened=produce(local)
            if finish_workcell:
                from panda_manipulation.model_check_session import GenerationSession
                current_session=GenerationSession(placement_checker,local/'matched_params.yaml',out)
                current_session.bind();worker=current_session
            budget();group=screened['cases']['45'];pick,_=group['local_pair']
            require(group['pick_sections'][pick]['approach']['passed'] and pick in group['pick']['passed'],'unchecked entry')
            # This file was generated above, in this world from this observation; never read a previous run.
            target_joints=arm(load_cdr(local/'outside_45'/('sections-'+pick)/'1-80.cdr')).tolist()
            live=admitted();atomic(out/'planning_start.json',live);second=paired(live['joint_state'],ref)
            atomic(out/'planning_observation.json',second)
            raw=lambda rec:serialize(PlanningScene,yaml.safe_load(rec['raw_scene_yaml']))[0]
            require(scene_authority(raw(a))==scene_authority(raw(live)),'world changed during branch generation')
            obj=CollisionObject(id='target_cube');obj.header.frame_id='panda_link0';obj.pose.orientation.w=1.
            for k,v in zip('xyz',ref['position_m'],strict=True):setattr(obj.pose.position,k,v)
            identity=Pose();identity.orientation.w=1.;obj.primitive_poses=[identity]
            obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.05,.05,.08])]
            goal=build_goal(live,target_joints,obj);atomic(out/'plan_request.json',message_to_ordereddict(goal))
            handle=await_future(node,planner.send_goal_async(goal),4.);require(handle.accepted,'plan-only goal refused')
            response=await_future(node,handle.get_result_async(),10.)
            result['plan']=validated_path(response,live['joint_state']['positions'][:7],target_joints)
            atomic(out/'plan_response.json',message_to_ordereddict(response))
            require(result['plan']['plan_passed'],'entry planning failed');budget()
            if enable:
                def gate(previous,planning_start,reference,record,filename,home):
                    msg,arrival=latest['joint_observation'];at=time.monotonic()
                    joint=joint_record(msg,node.get_clock().now().nanoseconds*1e-9,at-arrival,steady_now_s=at,check_home=home)
                    row=paired(joint,reference)
                    # The observation wait must not age the joint sample or hide subsequent motion.
                    msg,arrival=latest['joint_observation'];at=time.monotonic();ros=node.get_clock().now().nanoseconds
                    joint=joint_record(msg,ros*1e-9,at-arrival,steady_now_s=at,check_home=home)
                    require(max(abs(previous['positions'][k]-p) for k,p in zip(joint['names'],joint['positions']))<.001
                            and max(abs(p-q) for p,q in zip(joint['positions'][:7],planning_start,strict=True))<=.005,
                            'start changed during final observation')
                    skews=view(row,joint,ros,at,reference)
                    require(dist(row['position_m'],ref['position_m'])<=.002,'target no longer matches inserted box')
                    atomic(out/filename,dict(observation=row,joint=joint,skews=skews,elapsed_s=budget()))
                    # File I/O may stall; never send on the strength of freshness before that write.
                    ros=node.get_clock().now().nanoseconds;at=time.monotonic()
                    final_age_check(row,joint,reference,ros,at)
                    record['after_gate_write']=dict(ros_ns=ros,monotonic_s=at,elapsed_s=budget())
                execute(node,latest,obj,response.result.planned_trajectory,target_joints,out,log.path,execution,
                        planned_authority=scene_authority(raw(live)),before_send=lambda previous:gate(previous,
                            result['plan']['actual_start_rad'],second,execution,'dispatch_gate.json',True))
                if observe:
                    check=arrival_view(node,obs,latest,ref,execution['final'],
                                       raw_ready=recorder.ready if recorder and not shift else None)
                    atomic(out/'arrival_view.json',check)
                    if recorder and not shift:recorder.capture(out,'pregrasp_sensors',check['samples'])
                    result['arrival_visible']=check['compatible']
                    require(check['compatible'],'post-arrival RGB-D missing or incompatible; approach not admitted')
                    if plan_approach:
                        from preview_open_outside import preview
                        case=local/'outside_45'
                        fk=None
                        if vertical_checker:
                            from workcell_fk import module_for
                            endpoint_fk=module_for(screened)
                            fk=endpoint_fk.EndpointFk(yaml.safe_load((local/'matched_params.yaml').read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
                        def send_open(geometry,timed,world,scope,proof):
                            from execute_live_transit import dispatch
                            from panda_manipulation.shared_arm_timing import trajectory_digest
                            op=result['open_execution']=dict(sent=False,reached=False)
                            result['open_approach']=proof
                            atomic(out/'approved_vertical.json',proof)
                            def identical(path,_):
                                require(trajectory_digest(path)==proof['timed_sha256'],'changed approach after approval')
                            jt=timed.trajectory.joint_trajectory
                            dispatch(node,latest,obj,geometry,list(jt.points[-1].positions),out,op,world,scope,
                                prefix='vertical_',geometry_check=identical,
                                before_send=lambda prev:gate(prev,list(jt.points[0].positions),check['samples'][-1],op,'vertical_gate.json',False))
                            from check_standoff import hand_goal
                            from panda_manipulation.attachment_calibration import rotation_distance
                            wanted=hand_goal(load_cdr(case/(pick+'.cdr')))
                            op.update(open_endpoint_metrics(fk,op['final'],wanted))
                            require(op['hand_position_error_m']<=.001 and op['hand_angle_error_rad']<=.01,'approach did not reach measured hand target')
                            # Independent object scoring only. Never use truth for planning or correcting a command.
                            lo=op['after_gate_write']['ros_ns'];hi=round(op['final']['stamp_s']*1e9);end=time.monotonic()+1.
                            while time.monotonic()<end and (not truth or truth[-1]['ros_ns']<=hi):
                                rclpy.spin_once(node,timeout_sec=.02)
                            rows=list(truth);prev=[r for r in rows if r['ros_ns']<=lo];later=[r for r in rows if r['ros_ns']>hi]
                            require(prev and later and not receipts.fault and hi>lo,'missing target-motion coverage')
                            rows=[r for r in rows if prev[-1]['ros_ns']<=r['ros_ns']<=later[0]['ros_ns']]
                            atomic(out/'object_observations.json',dict(rows=rows,start_ros_ns=lo,end_ros_ns=hi))
                            require(max(b['ros_ns']-a['ros_ns'] for a,b in zip(rows,rows[1:]))<=150_000_000,'target-motion observations have a gap')
                            first=rows[0]['pose']
                            op['target_excursion_m']=max(dist(first['position'].values(),r['pose']['position'].values()) for r in rows)
                            op['target_excursion_rad']=max(rotation_distance(first,r['pose']) for r in rows)
                            require(op['target_excursion_m']<=.002 and op['target_excursion_rad']<=.017453292519943295,
                                    'target moved during unloaded approach')
                            if recenter:
                                rows,floor=recorder.collect(out,'open_sensors',obs,latest,op['final']['positions'],3)
                                require(floor>=round(op['final']['stamp_s']*1e9),'paired window precedes measured arrival')
                                contact_view=evaluate(ref,rows,floor)
                            else:contact_view=arrival_view(node,obs,latest,ref,op['final'])
                            atomic(out/'open_endpoint_view.json',contact_view)
                            op['observed_after_open']=contact_view['compatible']
                            if recorder:
                                saved=contact_view
                                if shift or recenter:
                                    if not recenter:rows,floor=recorder.collect(out,'open_sensors',obs,latest,op['final']['positions'],3)
                                    saved=evaluate(sensor_ref,rows,floor)
                                    atomic(out/'open_sensor_view.json',saved)
                                else:recorder.capture(out,'open_sensors',saved['samples'])
                            if recenter:
                                from preview_fused_recenter import preview as timing_preview
                                urdf=yaml.safe_load((local/'matched_params.yaml').read_text())['payload_prediction_server']['ros__parameters']['robot_description']
                                motion=result['recenter_execution']=dict(sent=False,reached=False)
                                result['recenter_timing']=timing_preview(node,latest,out,op,fk,urdf,scene_authority(world),budget,recorder,obs,
                                    checker=recenter_checker,execution=motion)
                                require(result['recenter_timing']['observation_passed'],'fresh dual-view or joint readback refused the timed proposal')
                                if motion['sent']:
                                    # Independent post-action score; never provides a pose for generating commands.
                                    lo,hi=motion['ros_ns'],round(motion['final']['stamp_s']*1e9)
                                    before=[r for r in truth if r['ros_ns']<=lo];after=[r for r in truth if r['ros_ns']>=hi]
                                    require(before and after and not receipts.fault,'missing recenter scoring coverage')
                                    track=[r for r in truth if before[-1]['ros_ns']<=r['ros_ns']<=after[0]['ros_ns']]
                                    require(len(track)>1 and max(b['ros_ns']-a['ros_ns'] for a,b in zip(track,track[1:]))<=150_000_000,
                                            'recenter scoring gap')
                                    first=track[0]['pose'];motion['target_excursion_m']=max(dist(first['position'].values(),r['pose']['position'].values()) for r in track)
                                    motion['target_excursion_rad']=max(rotation_distance(first,r['pose']) for r in track)
                                    require(motion['target_excursion_m']<=.002 and motion['target_excursion_rad']<=.017453292519943295,
                                            'object moved during open-hand recenter')
                                    if close_after:
                                        from fused_contact_trial import close
                                        result['hand_trial']=close(out,recenter_checker,motion,hand,node,recorder,obs,latest,scene_authority(world),budget)
                                        if lift_preview:
                                            from fused_lift_preview import preview as predict_lift
                                            result['contact_lift_preview']=predict_lift(out,node,hand,scene_authority(world),fk,budget)
                                            if lift_checker:
                                                from fused_lift_trial import run as test_lift
                                                lift=result['physical_lift']=dict(sent=False,reached=False)
                                                test_lift(out,lift_checker,node,hand,scene_authority(world),fk,truth,receipts,lift,budget)
                                                if carry_checker:
                                                    carry=result['physical_transfer']=dict(sent=False,reached=False)
                                                    test_lift(out,carry_checker,node,hand,scene_authority(world),fk,truth,receipts,carry,budget,carry=True)
                                                    if placement_checker:
                                                        from generate_fused_placement import generate as prepare_placement
                                                        budget()
                                                        from fused_lift_trial import payload_margins
                                                        closed=read(out/'contact_lift_preview.json')['measured_joints']
                                                        observed=next(p for p in truth if p['sequence']==carry['endpoint_sequence'])
                                                        lower,upper=payload_margins(carry['final_joints'],fk,observed['pose'],
                                                            a['expected_geometry']['base_translation_world'],fk.pose([closed[n] for n in ARM]),
                                                            read(out/'close_candidate.json')['checked'])
                                                        atomic(out/'pre_placement_fit.json',dict(sequence=observed['sequence'],
                                                            lower_margins_m=lower.tolist(),upper_margins_m=upper.tolist()))
                                                        require(min(lower)>=0 and min(upper)>=0,'carried object outside checked family before placement generation')
                                                        placement=prepare_placement(out,out/'placement_commands',placement_checker,live=True,fk=fk)
                                                        result['placement_ready_compute_s']=budget()
                                                        stages=result['placement_stages']=[];previous=carry
                                                        for stage in placement['stages']:
                                                            current=dict(sent=False,reached=False);stages.append(current)
                                                            test_lift(out,placement_checker,node,hand,scene_authority(world),fk,truth,receipts,current,
                                                                budget,placement=(stage,previous),task_deadline=started+240.)
                                                            previous=current
                                                        if finish_workcell:
                                                            from fused_finish import finish
                                                            result['suffix']={}
                                                            finish(out,placement_checker,node,hand,scene_authority(world),fk,truth,receipts,
                                                                   previous,result,budget,started+240.)
                            if shift:
                                from endpoint_shift_probe import inject
                                require(len(saved['samples'])==3,'static endpoint control samples missing')
                                origin=inject(node,latest,truth,receipts,out,op['final'])
                                rows,floor=recorder.collect(out,'shifted_sensors',obs,latest,op['final']['positions'],3)
                                shifted=evaluate(sensor_ref,rows,floor)
                                atomic(out/'shifted_endpoint_view.json',shifted)
                                require(len(shifted['samples'])==3,'displaced endpoint samples missing')
                                if shift_suite:
                                    for label in ('negative_x','positive_y','negative_y','restored'):
                                        extra=out/label;extra.mkdir()
                                        inject(node,latest,truth,receipts,extra,op['final'],case=label,origin=origin)
                                        rows,floor=recorder.collect(extra,'shifted_sensors',obs,latest,op['final']['positions'],3)
                                        atomic(extra/'shifted_endpoint_view.json',evaluate(sensor_ref,rows,floor))
                        result['open_approach']=preview(node,latest,obj,load_cdr(case/('sections-'+pick)/'1-80.cdr'),
                            load_cdr(case/(pick+'.cdr')),check,out,execution,started,vertical_fk=fk,approved=send_open if move_open else None,bisector=bisector)
        except Exception as exc:
            errors.append(type(exc).__name__+': '+str(exc))
        finally:
            if worker is not None:
                try:
                    worker.unbind(not errors);result['loaded_model_session_jobs']=worker.jobs
                    if not errors:result['complete_workcell']['compute_s']=budget()
                except Exception as exc:errors.append('model session shutdown: '+str(exc))
            stop=stop_gazebo_service(env,log.path,process.pid);cleanup=stop_owned_group(process,15)
            cleanup['gazebo_stop_service']=stop;log.confirm_writer_stopped(cleanup.get('residual_owned_group') is False)
            atomic(out/'cleanup.json',cleanup)
            planner.destroy();node.destroy_node();rclpy.try_shutdown()
    if move_open:
        atomic(out/'object_observer.json',dict(transport=receipts.transport_readback(),rows=list(truth),used_for_control=bool(lift_checker),
            usage=('stability veto, scoring and post-descent scene geometry; not grasp/loaded path generation' if finish_workcell
                   else 'lift stability veto and scoring; not command generation' if lift_checker else 'independent scoring')))
    data=log.read_path.read_bytes();errors.extend(log_errors(log.report,data));text=data.decode()
    health=shutdown_report(text,cleanup['graceful_launch_exit'])
    errors.extend(source_shutdown_errors(health,cleanup));errors.extend(sensor_runtime.runtime_file_errors(runtime))
    received=text.count('Received new action goal')
    hand_goals=sum('panda_hand_controller' in line and 'Received new action goal' in line for line in text.splitlines())
    if (received-hand_goals!=sum(int(e.get('sent',False)) for e in (execution,result.get('open_execution',{}),result.get('recenter_execution',{}),result.get('physical_lift',{}),result.get('physical_transfer',{}),*result.get('placement_stages',[]),*[result.get('suffix',{}).get(n,{}) for n in ('retreat','home')])) or
            hand_goals!=int(hand is not None and hand.floor is not None)+sum(int(result.get('suffix',{}).get(n,{}).get('sent',False)) for n in ('release','home_hand'))):errors.append('controller goal inventory differs')
    result['observed_hand_goals']=hand_goals
    if finish_workcell:
        result['physical_grasp']=bool(result.get('physical_lift',{}).get('reached'))
    if compact and (out/'generation_copy.json').exists():
        from native_generation import unpack
        began=time.monotonic()
        try:
            archive=read(out/'generation_copy.json');unpack(out/'generated',archive['files'])
            result['post_shutdown_archive_readback']=dict(files=len(archive['files']),elapsed_s=time.monotonic()-began)
        except Exception as exc:errors.append('post-shutdown generation evidence: '+str(exc))
    result.update(passed=not errors and (not enable or execution['reached']),controller_goals=received,shutdown=health,log=log.report)
    atomic(out/'result.json',result);print({k:result[k] for k in ('passed','execution','errors','controller_goals')},flush=True)
    return 0 if result['passed'] else 1


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);p.add_argument('--execute',action='store_true')
    p.add_argument('--observe-arrival',action='store_true',help='after the transit observe three independent new frames; never approach')
    p.add_argument('--preview-open-approach',action='store_true',help='plan but never execute the open approach after the arrival check')
    p.add_argument('--vertical-checker',type=Path);p.add_argument('--checker-sha256')
    p.add_argument('--execute-open-approach',action='store_true',help='second arm-only simulator goal; never closes the fingers')
    p.add_argument('--screen-visibility',action='store_true',help='reject predicted robot occlusion before transit; real RGB-D gate is still required')
    p.add_argument('--bisector',action='store_true',help='use the 80 mm bisector of upward and hand-backward instead of vertical')
    p.add_argument('--observe-endpoint-sensors',action='store_true',help='retain matched raw RGB and selected depth for offline diagnosis only')
    p.add_argument('--post-stop-shift',action='store_true',help='test injection: move only the simulated cube +4 mm in X after all arm actions; observe only')
    p.add_argument('--cross-axis-control',action='store_true',help='also test -X, +Y, -Y and return to origin with the arm stationary')
    p.add_argument('--observe-jaw-side',action='store_true',help='add a fixed observation-only RGB-D view of the jaw-axis face and a static fixture')
    p.add_argument('--preview-recenter',action='store_true',help='generate and retime a visual recenter from this world; never dispatch it')
    p.add_argument('--execute-open-recenter-with',type=Path,help='third arm goal, only after checking the exact stopped command and fresh observation')
    p.add_argument('--recenter-checker-sha256')
    p.add_argument('--close-after-recenter',action='store_true',help='one checked Gazebo hand goal and bilateral contact readback; no lift')
    p.add_argument('--preview-contact-lift',action='store_true',help='read-only 30 mm attached-lift prediction after physical closure')
    p.add_argument('--execute-contact-lift-with',type=Path,help='allow a single contact-monitored Gazebo lift after current-command spline audit')
    p.add_argument('--lift-checker-sha256')
    p.add_argument('--execute-transfer-with',type=Path,help='one high pre-place transfer after a verified physical lift; no descent or release')
    p.add_argument('--transfer-checker-sha256')
    p.add_argument('--direct-transfer',action='store_true',help='combine rise and lateral motion to the same high pre-place endpoint')
    p.add_argument('--compact-generation',action='store_true',help='verify full Linux-generated evidence bundle before use; restore all members at shutdown')
    p.add_argument('--execute-placement-with',type=Path,help='up to seven freshly checked loaded descents; no release or retreat')
    p.add_argument('--placement-checker-sha256')
    p.add_argument('--share-posture',action='store_true',help='allocate release-posture change during the same diagonal transfer')
    p.add_argument('--finish-workcell',action='store_true',help='rate-coordinate carry/descent and guarded release, retreat and measured Home')
    p.add_argument('--installed-fk-sha256',help='use only the hash-pinned FK extension from the active ROS installation')
    a=p.parse_args();raise SystemExit(run(a.output.resolve(),a.execute,a.observe_arrival,a.preview_open_approach,
        a.vertical_checker,a.checker_sha256,a.execute_open_approach,a.screen_visibility,a.bisector,a.observe_endpoint_sensors,a.post_stop_shift,a.cross_axis_control,a.observe_jaw_side,a.preview_recenter,a.execute_open_recenter_with,a.recenter_checker_sha256,a.close_after_recenter,a.preview_contact_lift,a.execute_contact_lift_with,a.lift_checker_sha256,a.execute_transfer_with,a.transfer_checker_sha256,a.direct_transfer,a.compact_generation,a.execute_placement_with,a.placement_checker_sha256,a.share_posture,a.finish_workcell,a.installed_fk_sha256))
