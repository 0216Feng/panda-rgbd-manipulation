"""Read-only straight approach from measured open fingers; no action client or dispatch."""
from math import dist
import time

from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetCartesianPath
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict
from panda_manipulation.shared_arm_timing import POLICY,response_timing_errors,trajectory_digest
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_payload_contact import phase_errors
from panda_manipulation.resumable_experiment import atomic
from check_live_transit import ARM
from execute_live_transit import fresh_stationary,scene,scene_authority,service
from plan_corrected_reference import corrected_waypoints,fk_pose,position
from audit_ranked_pregrasp_pair import require
import numpy as np
from scipy.spatial.transform import Rotation


def open_axis(goal,bisector=False):
    axis=np.array([0.,0.,1.])
    if bisector:
        axis+=Rotation.from_quat(goal[3:]).apply([0.,0.,-1.])
        require(np.linalg.norm(axis)>1.e-6,'undefined bisector')
        axis/=np.linalg.norm(axis)
    return axis


def vertical_line(poses,goal,*,bisector=False):
    a=np.asarray(poses);g=np.asarray(goal)
    require(a.ndim==2 and a.shape[1]==7 and 2<=len(a)<=4096 and np.isfinite(a).all(),'invalid vertical FK samples')
    axis=open_axis(g,bisector);remaining=(a[:,:3]-g[:3])@axis;progress=.08-remaining
    lateral=float(np.linalg.norm(a[:,:3]-g[:3]-np.outer(remaining,axis),axis=1).max())
    angle=float((Rotation.from_quat(g[3:]).inv()*Rotation.from_quat(a[:,3:])).magnitude().max())
    require(abs(progress[0])<=.0008 and abs(progress[-1]-.08)<=.0008 and
            progress.min()>=-.0008 and progress.max()<=.0808 and np.diff(progress).min()>=-.00016 and
            lateral<=.001 and angle<=.01,'timed approach leaves the checked vertical line')
    return dict(sampled_knots=len(a),max_lateral_m=lateral,max_angle_rad=angle)


def preview(node,latest,obj,pre,grasp,after,out,execution,started,*,vertical_fk=None,approved=None,bisector=False):
    def budget():
        spent=time.monotonic()-started-(execution['terminal_monotonic_s']-execution['issued_monotonic_s'])
        require(0<spent<40,'shared computation time exceeded during open approach preview')
        return spent
    budget();require(after['compatible'],'post-arrival vision refused')
    start=fresh_stationary(node,latest,time.monotonic())
    require(max(abs(start['positions'][k]-execution['final']['positions'][k]) for k in ARM)<.001,
            'arm moved after verified arrival')
    state=RobotState(is_diff=True);joint=state.joint_state;joint.name=list(start['positions'])
    joint.position=[start['positions'][k] for k in joint.name]
    # Keep the exact reported open fingers, not the 35 mm nominal diagnostic opening.
    before=scene(node);scope=scene_snapshot(before)
    require(not phase_errors(scope,'READY_WORLD') and not before.robot_state.attached_collision_objects,'hand not empty')
    objects=[v for v in before.world.collision_objects if v.id==obj.id]
    require(len(objects)==1 and objects[0].header.frame_id=='world' and objects[0].primitives==obj.primitives
            and objects[0].primitive_poses==obj.primitive_poses and rotation_distance(message_to_ordereddict(objects[0].pose),
                message_to_ordereddict(obj.pose))<1e-7 and dist(position(objects[0].pose),
                [obj.pose.position.x,obj.pose.position.y,obj.pose.position.z+.72])<1e-6,'installed box differs')
    current=fk_pose(node,state);expected=grasp.waypoints[0]
    require(dist(position(current),position(pre.waypoints[0]))<=.001 and .079<=dist(position(current),position(expected))<=.081,
            'measured approach origin differs')
    waypoints=corrected_waypoints(current,expected)
    req=GetCartesianPath.Request(start_state=state,group_name='panda_arm',link_name='panda_hand',waypoints=waypoints,
        max_step=.001,avoid_collisions=True,max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15)
    req.header.frame_id='panda_link0';atomic(out/'open_path_request.json',message_to_ordereddict(req))
    ans=service(node,GetCartesianPath,'/compute_cartesian_path',req,8.)
    atomic(out/'open_path_reply.json',message_to_ordereddict(ans))
    require(ans.error_code.val==1 and ans.fraction==1.,'open approach path incomplete')
    path=ans.solution.joint_trajectory
    require(list(path.joint_names)==list(ARM) and 2<=len(path.points)<=4096 and
            max(abs(start['positions'][k]-v) for k,v in zip(ARM,path.points[0].positions,strict=True))<=.005,
            'Cartesian start state or path shape differs')
    length=sum(dist(a.positions,b.positions) for a,b in zip(path.points,path.points[1:]))
    require(length<=.5,'Cartesian approach exceeds joint length limit')
    budget()
    retime=RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD',command_clearance_policy='phase_world_clearance_v1',
                                      trajectory=ans.solution)
    timed=service(node,RetimeArmTrajectory,'/retime_arm_trajectory',retime,8.)
    atomic(out/'open_retime.json',message_to_ordereddict(timed))
    require(not response_timing_errors(retime,timed) and not snapshot_errors(scope,scene_snapshot(timed.source_scope))
            and timed.command_clearance_policy==retime.command_clearance_policy and timed.minimum_world_clearance_m>=.005
            and timed.validated_samples==timed.clearance_samples and 0<=timed.clearance_sample_index<timed.clearance_samples,
            'actual open approach failed timing or clearance: '+timed.reason)
    require(scene_authority(scene(node))==scene_authority(before),'scene changed during open approach prediction')
    endpoint=timed.trajectory.joint_trajectory;values=dict(zip(endpoint.joint_names,endpoint.points[-1].positions,strict=True))
    joint.position=[values.get(k,start['positions'][k]) for k in joint.name]
    end=fk_pose(node,state);delta=dist(position(end),position(expected))
    rot=rotation_distance(message_to_ordereddict(end),message_to_ordereddict(expected))
    require(delta<=.001 and rot<=.01,'retimed open endpoint misses target')
    proof=dict(commanded=False,actual_start=start,observed_frames=len(after['samples']),fraction=ans.fraction,path_length_rad=length,
                timed_sha256=trajectory_digest(timed.trajectory),clearance_m=timed.minimum_world_clearance_m,
                clearance_pair=[timed.clearance_robot_body,timed.clearance_world_object],clearance_samples=timed.clearance_samples,
                end_error_m=delta,end_angle_rad=rot,elapsed_computation_s=budget())
    if vertical_fk is not None:
        from check_standoff import hand_goal
        points=endpoint.points
        require(list(endpoint.joint_names)==list(ARM) and
                sum(dist(a.positions,b.positions) for a,b in zip(points,points[1:]))<=.5 and
                all(dist(a.positions,b.positions)<=.03 for a,b in zip(points,points[1:])), 'timed vertical path length or joint jump differs')
        proof['vertical_geometry']=vertical_line([vertical_fk.pose(list(p.positions)) for p in points],hand_goal(grasp),bisector=bisector)
        proof['approach_frame']='bisector' if bisector else 'base_vertical'
    if approved is not None:
        require(vertical_fk is not None,'only a checked vertical approach may be dispatched')
        approved(ans.solution,timed,before,scope,proof)
    return proof
