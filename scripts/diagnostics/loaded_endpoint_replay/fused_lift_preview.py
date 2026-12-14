"""Plan a 30 mm lift from live bilateral contact and measured closed joints; no motion call."""
from copy import deepcopy

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.shared_payload_contact import phase_errors
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.carry_time_law import time_ns
from audit_fresh_outside_chain import load_cdr
from check_grasp_pitch import set_hand_preserving_box
from check_standoff import spec
from execute_live_transit import scene,scene_authority,service
from gazebo_probe_lift import await_stopped,bilateral,LIFT_M,GENTLE_LIFT_ACCELERATION
from inspect_endpoint_sensors import read,require,atomic,digest
from plan_corrected_reference import fk_pose,position


def preview(root,node,hand,authority,fk,budget):
    budget()
    require(read(root/'gazebo_close_result.json')['contact_verified'],'no physical contact')
    candidate=read(root/'close_candidate.json');center=(np.array(candidate['lower_m'])+candidate['upper_m'])/2
    world=scene(node);state,joints=await_stopped(node,hand.latest);now=node.get_clock().now().nanoseconds
    require(scene_authority(world)==authority and not phase_errors(scene_snapshot(world),'READY_WORLD')
            and bilateral(hand,now,hand.floor)>=3,'stale contact or world ownership changed')
    start=fk_pose(node,state);end=deepcopy(start);end.position.z+=LIFT_M
    box=PoseSpec('panda_link0',Vector3(*center.tolist()),Quaternion(0.,0.,0.,1.))
    gen=read(root/'generated/result.json');key=gen['cases']['45']['local_pair'][0]
    req=load_cdr(root/'generated/outside_45'/(key+'.cdr'))
    set_hand_preserving_box(req,spec(start),box)
    req.mode=Query.Request.CARTESIAN;req.source_phase='READY_WORLD';req.phase='ATTACHED_LIFT'
    req.waypoints=[end];req.start_state=state;req.max_step=.001;req.velocity_scaling=.03
    req.acceleration_scaling=GENTLE_LIFT_ACCELERATION
    atomic(root/'contact_lift_request.json',message_to_ordereddict(req))
    (root/'contact_lift_request.cdr').write_bytes(serialize_message(req));budget()
    ans=service(node,Query,'/evaluate_payload_prediction',req,8.)
    atomic(root/'contact_lift_reply.json',message_to_ordereddict(ans))
    require(scene_authority(scene(node))==authority,'lift preview changed live scene')
    require(ans.valid and ans.error_code.val==1 and ans.fraction==1. and
            not snapshot_errors(scene_snapshot(world),scene_snapshot(ans.source_scope)) and
            not phase_errors(scene_snapshot(ans.predicted_scope),'ATTACHED_LIFT'),'private lift refused: '+ans.reason)
    jt=ans.trajectory.joint_trajectory
    require(list(jt.joint_names)==list(ARM) and 2<=len(jt.points)<=256,'unexpected lift trajectory')
    qs=np.array([p.positions for p in jt.points]);times=[time_ns(p) for p in jt.points]
    require(qs.shape==(len(jt.points),7) and np.isfinite(qs).all() and times[0]>=0 and times[-1]<=10**10 and
            all(a<b for a,b in zip(times,times[1:])) and max(abs(qs[0]-[joints[n] for n in ARM]))<=.001,
            'prediction does not begin at measured joints or timing differs')
    jumps=np.linalg.norm(np.diff(qs,axis=0),axis=1)
    require(max(jumps)<=.03 and sum(jumps)<=.3,'lift exceeds original path length or step cap')
    poses=np.array([fk.pose(list(q)) for q in qs]);relative=poses[:,:3]-position(start)
    turn=(Rotation.from_quat(poses[0,3:]).inv()*Rotation.from_quat(poses[:,3:])).magnitude()
    require(np.linalg.norm(relative[:,:2],axis=1).max()<=.001 and abs(relative[-1,2]-LIFT_M)<=.001
            and min(np.diff(relative[:,2]))>=-.00016 and relative[:,2].min()>=-.001 and relative[:,2].max()<=LIFT_M+.001
            and max(turn)<=.01,'predicted knots leave the vertical lift corridor')
    (root/'contact_lift_trajectory.cdr').write_bytes(serialize_message(jt))
    report=dict(fraction=ans.fraction,knots=len(qs),geometry_sha256=trajectory_digest(ans.trajectory),
                spline_sha256=digest(root/'contact_lift_trajectory.cdr'),measured_joints=joints,
                hand_delta_m=relative[-1].tolist(),max_angle_rad=float(max(turn)),duration_s=times[-1]*1e-9,
                compute_s=budget(),physical_lift=False,command_sent=False,qualification=False)
    atomic(root/'contact_lift_preview.json',report);return report
