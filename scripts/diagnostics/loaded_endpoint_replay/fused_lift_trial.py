"""Single opt-in, contact-monitored lift in an isolated Gazebo world; no transfer."""
from math import dist
import time
import rclpy
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message
from hashlib import sha256
from audit_contact_lift_spline import run as screen
from check_live_transit import await_future
from execute_live_transit import scene,scene_authority
from gazebo_probe_lift import await_stopped,bilateral,measure_lift
from gazebo_closure_probe import contact_fingers,FINGERS
from lift_motion_trace import MAX_ATTITUDE_RAD,MAX_OBSERVATION_GAP_NS
from inspect_endpoint_sensors import read,require,atomic,digest
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.shared_arm_timing import trajectory_digest


def motion_guard(now,pose,latest_bilateral,reference):
    if not 0<=now-pose['ros_ns']<=MAX_OBSERVATION_GAP_NS:return 'object observation expired'
    if not 0<=now-latest_bilateral<=MAX_OBSERVATION_GAP_NS:return 'bilateral contact expired'
    if rotation_distance(reference,pose['pose'])>MAX_ATTITUDE_RAD:return 'payload tilt exceeded'
    return None


def xyz(row):return [row['pose']['position'][k] for k in 'xyz']


def current_acquisition(row,ros_ns,steady_s):
    return (0<=ros_ns-row['ros_ns']<=150_000_000 and
            0<=ros_ns-row['received_ros_ns']<=150_000_000 and 0<=steady_s-row['steady_s']<=.25)


def payload_margins(q,fk,pose,base,closed_pose,limits):
    """Check measured box vertices inside the translation-only family in closure coordinates."""
    import numpy as np
    from itertools import product
    from scipy.spatial.transform import Rotation
    hand=fk.pose([q[n] for n in ARM]);p=pose['position'];quat=pose['orientation']
    obj=Rotation.from_quat([quat[k] for k in 'xyzw']);center=np.array([p[k] for k in 'xyz'])-base
    half=np.array([.025,.025,.04]);corners=np.array(list(product((-1,1),repeat=3)))*half
    local=Rotation.from_quat(hand[3:]).inv().apply(obj.apply(corners)+center-hand[:3])
    original=Rotation.from_quat(closed_pose[3:]).apply(local)+closed_pose[:3]
    return np.min(original,axis=0)-(np.array(limits['lower_m'])-half),np.array(limits['upper_m'])+half-np.max(original,axis=0)


def payload_inside(q,fk,pose,base,closed_pose,limits):
    return all(m.min()>=0 for m in payload_margins(q,fk,pose,base,closed_pose,limits))


def monitor_pose(rows,now,previous,reference):
    usable=None
    for row in reversed(rows):
        # An observed tilt is a veto even when /clock has not caught up to its source stamp.
        if row['sequence']>previous and rotation_distance(reference,row['pose'])>MAX_ATTITUDE_RAD:
            return None,'payload tilt exceeded'
        if row['ros_ns']-now>40_000_000:return None,'object source clock leads by over 40 ms'
        if usable is None and row['ros_ns']<=now:usable=row
        if row['sequence']<=previous and usable is not None:break
    return usable,None if usable is not None else 'no object observation at or before ROS clock'


def run(root,binary,node,probe,authority,fk,poses,receipts,op,budget,*,carry=False,placement=None,task_deadline=None):
    plan=read(root/'plan.json');enclose=bool(plan.get('placement_checker_sha256'))
    if placement is not None:
        stage,previous_op=placement;idx=stage['stage'];folder=root/'placement_commands'
        approved=read(folder/'result.json')
        require(approved['checker_sha256']==plan['placement_checker_sha256']==digest(binary) and
                approved['stages'][idx]==stage and stage['clearance_m']>=.005 and previous_op['reached'],'unchecked placement stage')
        archive=folder/f'{idx}-spline.cdr';expected_hash=stage['sha256'];knots=stage['knots']
        before_close=next(p for p in poses if p['sequence']==previous_op['endpoint_sequence'])
        predicted=dict(measured_joints=previous_op['final_joints'],goal_m=stage['goal_m'])
        base=read(root/'initial.json')['expected_geometry']['base_translation_world']
        limits=read(root/'close_candidate.json')['checked']
        closed=read(root/'contact_lift_preview.json')['measured_joints'];closed_pose=fk.pose([closed[n] for n in ARM])
        transfer=read(root/'physical_transfer.json')
        held_reference=next(p['pose'] for p in poses if p['sequence']==transfer['endpoint_sequence'])
    elif carry:
        from fused_transfer_prediction import predict
        from audit_fused_transfer import run as carry_screen
        from gazebo_loaded_transfer import transfer_matches
        lift=read(root/'physical_lift.json');before_close=next(p for p in poses if p['sequence']==lift['endpoint_sequence'])
        direct=read(root/'plan.json')['direct_transfer']
        predicted=predict(root,node,probe,authority,fk,budget,direct=direct)
        folder=root/'before_transfer_sweep';checked=carry_screen(root,binary,folder,True,live=True,direct=direct,enclose=enclose,
                                                               midpoint=plan.get('share_posture',False))
        archive=folder/'command.cdr';expected_hash=checked['command_sha256'];knots=checked['knots']
    else:
        predicted=read(root/'contact_lift_preview.json');closed=read(root/'gazebo_close_dispatch.json')
        before_close=max((p for p in poses if p['ros_ns']<=closed['ros_ns']),key=lambda p:p['ros_ns'])
        folder=root/'before_lift_sweep';budget();checked=screen(root,binary,folder,True,before_send=True,enclose=enclose)
        archive=folder/'checked_trajectory.cdr';expected_hash=checked['spline_sha256'];knots=201
    budget();data=archive.read_bytes()
    if placement is None:
        require(checked['passes']==len(checked['cases'])==(1 if enclose else 27) and checked['enclosing']==enclose and
                checked['family_size']==27,'loaded geometry or dynamics refused')
    require(sha256(data).hexdigest()==expected_hash,'command archive differs')
    path=deserialize_message(data,JointTrajectory);trajectory=RobotTrajectory(joint_trajectory=path)
    require(list(path.joint_names)==list(ARM) and len(path.points)==knots,'unexpected loaded command')
    goal=ExecuteTrajectory.Goal(trajectory=trajectory,controller_names=['panda_arm_controller'])
    op.update(command_sha256=trajectory_digest(goal.trajectory),spline_sha256=expected_hash)
    if carry:require(op['command_sha256']==checked['command_fields'],'checked transfer fields differ')
    client=ActionClient(node,ExecuteTrajectory,'/execute_trajectory');contacts=set();witnesses=[]
    try:
        require(client.wait_for_server(timeout_sec=.25) and scene_authority(scene(node))==authority,'changed lift authority')
        floor=node.get_clock().now().nanoseconds;deadline=time.monotonic()+1.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.01)
            now=node.get_clock().now().nanoseconds
            if poses and poses[-1]['ros_ns']>floor and bilateral(probe,now,floor)>=3:break
        else:raise ValueError('no new paired object/contact after spline audit')
        _,q=await_stopped(node,probe.latest);ref=poses[-1];now=node.get_clock().now().nanoseconds
        require(not receipts.fault and current_acquisition(ref,now,time.monotonic())
                and bilateral(probe,now,floor)>=3 and dist(xyz(ref),xyz(before_close))<=.002 and
                rotation_distance(ref['pose'],before_close['pose'])<=.017453292519943295,'object moved or contact no longer fresh')
        require(max(abs(q[n]-v) for n,v in zip(ARM,path.points[0].positions,strict=True))<=.001 and
                all(abs(q[n]-v)<=.001 for n,v in predicted['measured_joints'].items()),'loaded start changed')
        if placement is not None:
            from panda_manipulation.start_scene_admission import joint_record
            from panda_manipulation.velocity_limited_descent import check_feedback
            msg,at=probe.latest['joint_observation'];wall=time.monotonic()
            check_feedback(joint_record(msg,now*1e-9,wall-at,check_home=False,steady_now_s=wall))
            require(max(abs(q[n]-v) for n,v in zip(ARM,path.points[0].positions,strict=True))<=.0001 and
                    payload_inside(q,fk,ref['pose'],base,closed_pose,limits),'placement start or payload outside checked family')
        contacts.update(r['stamp_ns'] for r in probe.recent_contacts(now) if r['stamp_ns']>floor and contact_fingers(r['contacts'])==FINGERS)
        hand0=fk.pose([q[n] for n in ARM])[:3]
        op.update(compute_at_send_s=budget(),issued_monotonic_s=time.monotonic(),start_ros_ns=now,start_joints=q,
                  reference_sequence=ref['sequence'],sent=True)
        handle=await_future(node,client.send_goal_async(goal),3.);require(handle.accepted,'owned lift action refused')
        future=handle.get_result_async();deadline=time.monotonic()+(75. if carry or placement is not None else 20.)
        if task_deadline is not None:deadline=min(deadline,task_deadline)
        last_contact=max(contacts);previous=ref['sequence']
        last_contact_wall=time.monotonic()
        while not future.done():
            rclpy.spin_once(node,timeout_sec=.015);ros=node.get_clock().now().nanoseconds
            fresh={r['stamp_ns'] for r in probe.recent_contacts(ros) if r['stamp_ns']>last_contact and contact_fingers(r['contacts'])==FINGERS}
            contacts.update(fresh);last_contact=max(fresh,default=last_contact)
            if fresh:last_contact_wall=time.monotonic()
            reference=held_reference if placement is not None else ref['pose']
            usable,error=monitor_pose(poses,ros,previous,reference);previous=poses[-1]['sequence']
            if carry and usable and (not witnesses or usable['sequence']>witnesses[-1]['sequence']):
                from approach_rgbd_observation import stamp
                from audit_lift_contact_distribution import contact_frame
                row=dict(sequence=usable['sequence'],source_ns=usable['ros_ns'],observed_ns=ros)
                window=probe.latest['joint_window']
                msg,_=min(window,key=lambda j:abs(stamp(j[0])-usable['ros_ns']))
                if abs(stamp(msg)-usable['ros_ns'])<=50_000_000:
                    qj=dict(zip(msg.name,msg.position,strict=True))
                    row.update(joint_ns=stamp(msg),joints=qj,hand=list(fk.pose([qj[n] for n in ARM])))
                recent=probe.recent_contacts(ros)
                if recent:
                    witness=min(recent,key=lambda r:abs(r['stamp_ns']-usable['ros_ns']))
                    if abs(witness['stamp_ns']-usable['ros_ns'])<=50_000_000:
                        row.update(contact_ns=witness['stamp_ns'],distribution=contact_frame(witness))
                witnesses.append(row)
            if not error:error=motion_guard(ros,usable,last_contact,reference)
            if (carry or placement is not None) and not error and (time.monotonic()-usable['steady_s']>.65 or time.monotonic()-last_contact_wall>.65):
                error='loaded receipt wall timeout'
            if error or receipts.fault or time.monotonic()>=deadline:
                op['stop_reason']=error or ('object transport fault' if receipts.fault else
                    'coordinator wall deadline' if task_deadline is not None and time.monotonic()>=task_deadline else 'controller wall deadline')
                op.update(stop_ros_ns=ros,last_object_stamp_ns=poses[-1]['ros_ns'],last_bilateral_ns=last_contact)
                ack=await_future(node,handle.cancel_goal_async(),3.);op['cancel_acknowledged']=bool(ack.goals_canceling)
                stopped=await_future(node,future,5.);op['terminal_status']=stopped.status
                raise ValueError(op['stop_reason'])
        reply=future.result();op.update(terminal_monotonic_s=time.monotonic(),terminal_status=reply.status,moveit_code=reply.result.error_code.val,
                                       terminal_ros_ns=node.get_clock().now().nanoseconds)
        require((reply.status,reply.result.error_code.val)==(4,1),'loaded controller failed')
    finally:
        client.destroy()
        stamp_file=f'placement_{idx}_contacts.json' if placement is not None else 'transfer_contact_stamps.json' if carry else 'lift_contact_stamps.json'
        if op['sent']:atomic(root/stamp_file,dict(bilateral_ns=sorted(contacts),command_sha256=op['command_sha256']))
        if carry and witnesses:atomic(root/'transfer_joint_witnesses.json',dict(rows=witnesses,command_sha256=op['command_sha256']))
    terminal=node.get_clock().now().nanoseconds;deadline=time.monotonic()+1.
    while time.monotonic()<deadline and poses[-1]['ros_ns']<=terminal:rclpy.spin_once(node,timeout_sec=.01)
    after=poses[-1];require(after['ros_ns']>terminal and not receipts.fault,'no post-lift object feedback')
    _,q1=await_stopped(node,probe.latest);hand1=fk.pose([q1[n] for n in ARM])[:3]
    travel=[b-a for a,b in zip(hand0,hand1)];carried=[b-a for a,b in zip(xyz(ref),xyz(after))]
    rows=[r for r in poses if ref['ros_ns']<=r['ros_ns']<=after['ros_ns']]
    require(len(rows)>=2,'missing load trace')
    peak=max(rotation_distance(r['pose'],ref['pose']) for r in rows)
    gap=max(b['ros_ns']-a['ros_ns'] for a,b in zip(rows,rows[1:]))
    count=bilateral(probe,node.get_clock().now().nanoseconds,now)
    if placement is not None:
        desired=[v+b for v,b in zip(stage['box_goal_m'],base,strict=True)]
        ee=dist(hand1,stage['goal_m']);oe=dist(xyz(after),desired)
        valid_motion=(ee<=.001 and oe<=.002 and dist(travel,carried)<=.002 and count>=3 and
                      payload_inside(q1,fk,after['pose'],base,closed_pose,limits))
        op.update(stage=idx,hand_endpoint_error_m=ee,object_endpoint_error_m=oe,desired_world_center=desired)
    elif carry:
        goal_error=dist(hand1,predicted['goal_m']);object_xy_error=dist(xyz(after)[:2],predicted['place_xy'])
        valid_motion=transfer_matches(travel,carried,goal_error,peak,count) and object_xy_error<=.002
        op.update(hand_endpoint_error_m=goal_error,object_xy_error_m=object_xy_error,desired_hand_m=predicted['goal_m'])
    else:valid_motion=measure_lift(travel,carried,count)
    passed=(valid_motion and peak<=MAX_ATTITUDE_RAD and gap<=MAX_OBSERVATION_GAP_NS and
            max(abs(q1[n]-v) for n,v in zip(ARM,path.points[-1].positions,strict=True))<=.005)
    require(scene_authority(scene(node))==authority,'lift changed global scene ownership')
    op.update(reached=passed,hand_delta_m=travel,object_delta_m=carried,peak_tilt_rad=peak,object_gap_ns=gap,
              final_bilateral_stamps=count,final_joints=q1,endpoint_sequence=after['sequence'],compute_s=budget())
    atomic(root/(f'physical_placement_{idx}.json' if placement is not None else 'physical_transfer.json' if carry else 'physical_lift.json'),op)
    require(passed,'loaded displacement, attitude, contact or endpoint refused')
