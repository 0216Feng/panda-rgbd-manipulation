"""Generate a timing-service candidate from this stopped workcell's images. No action client."""
from hashlib import sha256
from math import ceil
import time
import zlib

import numpy as np
from moveit_msgs.msg import RobotTrajectory
from rclpy.serialization import deserialize_message,serialize_message
from sensor_msgs.msg import PointCloud2
from trajectory_msgs.msg import JointTrajectoryPoint
from trajectory_msgs.msg import JointTrajectory
from absolute_endpoint_box import calibrated_frames
from approach_rgbd_observation import stamp
from check_table_center_closure import fused_bounds
from compare_center_pad_shift import local_step
from execute_live_transit import fresh_stationary,scene,scene_authority,service
from inspect_endpoint_sensors import read,digest,require,atomic
from jaw_face_study import face_from_cloud
from panda_manipulation.ik_consistency import source_position_domains,ARM
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_payload_contact import phase_errors
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.shared_arm_timing import POLICY,response_timing_errors,trajectory_digest
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from panda_manipulation.carry_time_law import set_time


def observed_boxes(out,label,calibrated):
    folder=out/label;frames=read(folder/'frames.json');sides=read(folder/'side_frames.json')
    mount=read(out/'jaw_view_binding.json');scope=read(out/'initial.json')
    require(mount['profile']=='jaw_side' and mount['derived_sha256']==scope['world_sha256']==digest(out/'world.sdf'),
            'unmatched sensor calibration')
    obstacle,=[b for b in scope['expected_geometry']['boxes'] if b['id']=='obstacle_block']
    seed=read(out/'sensor_reference.json')['position_m'];bounds,cal=calibrated
    tops=[];faces=[]
    for i,(f,b) in enumerate(zip(frames,sides,strict=True)):
        tops.append(bounds(folder,i,f))
        path=folder/f'{i}_side.cdr.zlib';data=zlib.decompress(path.read_bytes())
        require(digest(path)==b['compressed_sha256'] and sha256(data).hexdigest()==b['cdr_sha256'],'side transport differs')
        msg=deserialize_message(data,PointCloud2)
        require(msg.header.frame_id==mount['frame'] and stamp(msg)==b['stamp_ns'] and b['index']==i,'side frame differs')
        faces.append(dict(**face_from_cloud(msg,mount,seed,obstacle),sha256=b['cdr_sha256'],stamp_ns=stamp(msg)))
    return frames,sides,tops,faces


def estimate(out,calibrated=None):
    calibrated=calibrated or calibrated_frames(out);folder=out/'open_sensors'
    frames,sides,tops,faces=observed_boxes(out,'open_sensors',calibrated)
    capture=digest(folder/'frames.json')
    def report(rows):return dict(source_sha256=capture,cases=dict(static=rows))
    lo,hi=fused_bounds(report(tops),report(faces),frames,sides,capture)
    return dict(lower_m=lo.tolist(),upper_m=hi.tolist(),calibration_sha256=calibrated[1],frames_sha256=capture,
                sides_sha256=digest(folder/'side_frames.json'),last_sensor_ns=min(frames[-1]['rgb_stamp_ns'],
                frames[-1]['cloud_stamp_ns'],sides[-1]['stamp_ns']),receipt=frames[-1]['observation']['receipt_monotonic_s'])


def freshness(proof,ros_ns,now):
    sim=(ros_ns-proof['last_sensor_ns'])*1e-9;wall=now-proof['receipt']
    return dict(sensor_age_s=sim,receipt_age_s=wall,fresh=0<=sim<=.5 and 0<=wall<=.5)


def contained(lower,upper,approved):
    a,b=np.asarray(lower),np.asarray(upper)
    return bool(a.shape==b.shape==(3,) and np.all(a<b) and np.all(a>=approved['lower_m']) and np.all(b<=approved['upper_m']))


def stopped_proposal(start,end):
    a,b=np.asarray(start),np.asarray(end)
    if not (a.shape==b.shape==(7,) and np.isfinite([a,b]).all() and 0<max(abs(b-a))<.03):
        raise ValueError('not a bounded local correction')
    # Sample the same one-second quintic and its exact derivatives on the controller's 20 ms lattice.
    # The returned message still requires an independent dynamics and actual-scene audit.
    trajectory=RobotTrajectory();path=trajectory.joint_trajectory;path.joint_names=list(ARM)
    for i in range(51):
        t=i/50.;s=t**3*(10+t*(-15+6*t))
        point=JointTrajectoryPoint(positions=(a+(b-a)*s).tolist(),velocities=((b-a)*30*t*t*(1-t)**2).tolist(),
                                   accelerations=((b-a)*60*t*(1-t)*(1-2*t)).tolist())
        set_time(point,i*20_000_000);path.points.append(point)
    return trajectory


def checked_command(path,checked,proposed):
    # CDR alignment padding is not canonical. Bind the archived bytes once, then compare all ROS fields.
    data=path.read_bytes()
    require(sha256(data).hexdigest()==checked['spline_sha256'],'spline archive changed after verification')
    message=deserialize_message(data,JointTrajectory)
    require(message==proposed.joint_trajectory,'spline command fields differ from the checked archive')
    return RobotTrajectory(joint_trajectory=message)


def preview(node,latest,out,op,fk,urdf,authority,budget,recorder,observations,*,checker=None,execution=None):
    began=time.monotonic();spent=budget()
    calibrated=calibrated_frames(out);evidence=estimate(out,calibrated);observed=time.monotonic()
    nominal=np.array(read(out/'reference.json')['position_m']);center=(np.array(evidence['lower_m'])+evidence['upper_m'])/2
    delta=center-nominal;length=np.linalg.norm(delta)
    require(0<length<=.004,'visually proposed recenter outside local bound')
    start=fresh_stationary(node,latest,time.monotonic());q=np.array([start['positions'][n] for n in ARM])
    require(max(abs(start['positions'][n]-v) for n,v in op['final']['positions'].items())<=.001,'moved since approach')
    desired=np.array(fk.pose(q));desired[:3]+=delta;domains=source_position_domains(urdf)
    solved=local_step(fk,desired,q,np.array(domains['lower_bounds']),np.array(domains['upper_bounds']))
    end=np.array(solved['joints'])
    require(solved['kinematic'] and max(abs(end-q))<.03,'bounded IK refused')
    geom=RobotTrajectory();jt=geom.joint_trajectory;jt.joint_names=list(ARM)
    jt.points=[JointTrajectoryPoint(positions=(q+t*(end-q)).tolist()) for t in np.linspace(0,1,ceil(length/.001)+1)]
    world=scene(node);scope=scene_snapshot(world)
    require(not phase_errors(scope,'READY_WORLD') and scene_authority(world)==authority,'scene ownership changed')
    timing=RetimeArmTrajectory.Request(trajectory=geom,arm_timing_policy=POLICY,phase='READY_WORLD',
                                       command_clearance_policy='phase_world_clearance_v1')
    proof=dict(**evidence,offset_m=delta.tolist(),start=q.tolist(),goal=end.tolist(),geometry_sha256=trajectory_digest(geom),
               perception_wall_s=observed-began,compute_s_at_entry=spent,command_sent=False,qualification=False,
               pre_service=freshness(evidence,node.get_clock().now().nanoseconds,time.monotonic()))
    atomic(out/'recenter_proposal.json',proof);budget()
    timed=service(node,RetimeArmTrajectory,'/retime_arm_trajectory',timing,8.)
    errors=response_timing_errors(timing,timed)
    proof.update(timing_errors=errors,reason=timed.reason,clearance_m=timed.minimum_world_clearance_m,
                 clearance_pair=[timed.clearance_robot_body,timed.clearance_world_object],samples=timed.validated_samples)
    atomic(out/'recenter_reply.json',proof)
    require(not errors and not snapshot_errors(scope,scene_snapshot(timed.source_scope)) and
            timed.command_clearance_policy==timing.command_clearance_policy and timed.minimum_world_clearance_m>=.005 and
            0<=timed.clearance_sample_index<timed.clearance_samples==timed.validated_samples,'recenter timing rejected: '+timed.reason)
    path=timed.trajectory.joint_trajectory
    require(list(path.joint_names)==list(ARM) and 2<=len(path.points)<=1024 and
            max(abs(q-path.points[0].positions))<1e-9 and max(abs(end-path.points[-1].positions))<1e-6,
            'retimed endpoints differ')
    (out/'recenter_timed.cdr').write_bytes(serialize_message(path))
    require(scene_authority(scene(node))==authority,'scene changed during retiming')
    proof.update(timed_sha256=trajectory_digest(timed.trajectory),spline_cdr_sha256=digest(out/'recenter_timed.cdr'),
                 post_service=freshness(evidence,node.get_clock().now().nanoseconds,time.monotonic()),compute_s=budget())
    atomic(out/'recenter_preview.json',proof)
    stopped=stopped_proposal(q,end)
    (out/'recenter_stopped.cdr').write_bytes(serialize_message(stopped.joint_trajectory))
    atomic(out/'recenter_stopped.json',dict(timed_sha256=trajectory_digest(stopped),spline_cdr_sha256=digest(out/'recenter_stopped.cdr'),
        source_geometry_sha256=proof['geometry_sha256'],law='one_second_rest_to_rest_quintic',command_sent=False))
    if checker is not None:
        from audit_recenter_command import run as audit
        checked=audit(out,checker,out/'before_send_sweep',True,before_send=True)
        require(checked['spline_passes']==checked['closure_passes']==27,'unverified recenter path or closure endpoint')
        stopped=checked_command(out/'recenter_stopped.cdr',checked,stopped)
        budget()
    # This reconfirms only observation validity. No dispatch authority or simulator object truth is available here.
    label='recenter_refresh'
    if checker is not None:
        require(scene_authority(scene(node))==authority,'world changed during recenter checks')
    fresh,floor=recorder.collect(out,label,observations,latest,start['positions'],1,ingress_ns=150_000_000)
    frames,sides,tops,faces=observed_boxes(out,label,calibrated)
    f,=frames;b,=sides;t,=tops;s,=faces
    require(s['valid'] and t['state']=='bounded' and min(f['rgb_stamp_ns'],f['cloud_stamp_ns'],s['stamp_ns'])>floor
            and b['overhead_publication_ns']==f['publication_stamp_ns'] and abs(b['stamp_ns']-f['rgb_stamp_ns'])<=70_000_000
            and abs(b['stamp_ns']-f['cloud_stamp_ns'])<=50_000_000,'refresh missing or unpaired')
    lo=[t['lower_xy_m'][0],max(t['lower_xy_m'][1],s['lower_y_m']),t['z_center_m']-t['z_half_m']]
    hi=[t['upper_xy_m'][0],min(t['upper_xy_m'][1],s['upper_y_m']),t['z_center_m']+t['z_half_m']]
    row,=fresh
    current=dict(last_sensor_ns=min(f['rgb_stamp_ns'],f['cloud_stamp_ns'],b['stamp_ns']),receipt=row['receipt_monotonic_s'])
    joint=row['joint']
    refresh=dict(**current,lower_m=lo,upper_m=hi,floor_ns=floor,matched=contained(lo,hi,proof),compute_s=budget(),
                 timed_sha256=trajectory_digest(stopped),joints_ns=joint['stamp_ns'],command_sent=False)
    atomic(out/'recenter_refresh_inputs.json',refresh)
    ros=node.get_clock().now().nanoseconds;now=time.monotonic()
    from panda_manipulation.start_scene_admission import MAX_AGE_S
    age=freshness(current,ros,now)
    joint_fresh=0<=ros-joint['stamp_ns']<=MAX_AGE_S*1e9 and 0<=now-joint['received_monotonic_s']<=MAX_AGE_S
    refresh.update(**age,joints_fresh=joint_fresh,observation_passed=joint_fresh and age['fresh'] and refresh['matched'],compute_s=budget())
    atomic(out/'recenter_refresh_verdict.json',refresh)
    proof['observation_passed']=refresh['observation_passed']
    if checker is not None:
        require(proof['observation_passed'],'refresh refused the verified command')
        from rclpy.action import ActionClient
        from moveit_msgs.action import ExecuteTrajectory
        from check_live_transit import await_future
        import rclpy
        from scipy.spatial.transform import Rotation
        action=ActionClient(node,ExecuteTrajectory,'/execute_trajectory')
        try:
            require(action.wait_for_server(timeout_sec=.25) and scene_authority(scene(node))==authority,'execution authority changed')
            current_j=fresh_stationary(node,latest,time.monotonic())
            require(max(abs(current_j['positions'][n]-v) for n,v in zip(ARM,q,strict=True))<.0001,'start changed after geometry check')
            goal=ExecuteTrajectory.Goal(trajectory=stopped,controller_names=['panda_arm_controller'])
            require(trajectory_digest(goal.trajectory)==refresh['timed_sha256'],'dispatch bytes differ')
            ros=node.get_clock().now().nanoseconds;now=time.monotonic()
            require(freshness(current,ros,now)['fresh'] and 0<=ros-joint['stamp_ns']<=MAX_AGE_S*1e9 and
                    0<=now-joint['received_monotonic_s']<=MAX_AGE_S,'sensor or paired joint expired before dispatch')
            execution.update(compute_at_send_s=budget(),issued_monotonic_s=now,ros_ns=ros,start=current_j,
                             timed_sha256=trajectory_digest(stopped),sent=True)
            handle=await_future(node,action.send_goal_async(goal),4.);require(handle.accepted,'recenter rejected')
            future=handle.get_result_async();rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
            if not future.done():
                await_future(node,handle.cancel_goal_async(),3.);await_future(node,future,5.)
                raise ValueError('recenter timed out')
            response=future.result();execution.update(status=response.status,moveit_code=response.result.error_code.val,
                                                     terminal_monotonic_s=time.monotonic())
            require((response.status,response.result.error_code.val)==(4,1),'controller did not complete recenter')
        finally:action.destroy()
        final=fresh_stationary(node,latest,time.monotonic());actual=np.array([final['positions'][n] for n in ARM])
        hand=np.array(fk.pose(actual));err=float(np.linalg.norm(hand[:3]-desired[:3]))
        angle=float((Rotation.from_quat(hand[3:]).inv()*Rotation.from_quat(desired[3:])).magnitude())
        execution.update(final=final,hand_error_m=err,angle_rad=angle,max_joint_error_rad=float(max(abs(actual-end))))
        require(err<=.001 and angle<=.01 and max(abs(actual-end))<=.005 and scene_authority(scene(node))==authority,
                'measured recenter endpoint or scene differs')
        recorder.collect(out,'recenter_arrival',observations,latest,final['positions'],3)
        f,b,t,s=observed_boxes(out,'recenter_arrival',calibrated)
        def view(rows):return dict(source_sha256='arrival',cases=dict(static=rows))
        lower,upper=fused_bounds(view(t),view(s),f,b,'arrival')
        execution.update(reached=True,arrival_lower_m=lower.tolist(),arrival_upper_m=upper.tolist(),compute_s=budget(),
                         closure_authorized=False)
    return proof
