"""Generate the first high pre-place route from this world's measured lifted state."""
from rclpy.serialization import serialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.geometry import PoseSpec,Quaternion,Vector3
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_payload_contact import phase_errors
from audit_fresh_outside_chain import load_cdr
from check_grasp_pitch import assign_pose
from check_standoff import object_pose
from execute_live_transit import scene,scene_authority,service
from gazebo_loaded_transfer import route_options,transfer_duration,TRANSFER_MAX_DURATION_NS
from gazebo_probe_lift import await_stopped,bilateral
from inspect_endpoint_sensors import read,require


def predict(root,node,probe,authority,fk,budget,*,direct=False):
    budget();folder=root/'transfer_prediction';folder.mkdir()
    lift=read(root/'physical_lift.json');world=scene(node);state,q=await_stopped(node,probe.latest)
    require(lift['reached'] and max(abs(q[n]-p) for n,p in lift['final_joints'].items())<=.001 and
            bilateral(probe,node.get_clock().now().nanoseconds,probe.floor)>=3 and scene_authority(world)==authority,
            'transfer start or contact changed after lift')
    req=load_cdr(root/'contact_lift_request.cdr');req.start_state=state
    at=fk.pose([q[n] for n in ARM]);assign_pose(req.waypoints[0],PoseSpec('panda_link0',Vector3(*at[:3]),Quaternion(*at[3:])))
    body=object_pose(req).as_dict();place=read(root/'generated/result.json')['place']['position']
    route,waypoints=next(route_options(req.waypoints[0],body,[place[n] for n in 'xyz']))
    require(route=='straight','unverified path family')
    req.phase='ATTACHED_TRANSFER';req.acceleration_scaling=.02;req.waypoints=waypoints[-1:] if direct else waypoints
    (folder/'route_0_request.cdr').write_bytes(serialize_message(req))
    budget();ans=service(node,Query,'/evaluate_payload_prediction',req,8.)
    (folder/'route_0_response.cdr').write_bytes(serialize_message(ans));budget()
    duration=transfer_duration(ans.trajectory.joint_trajectory)
    require(ans.valid and ans.error_code.val==1 and ans.fraction==1. and duration is not None and duration<=TRANSFER_MAX_DURATION_NS and
            not snapshot_errors(scene_snapshot(world),scene_snapshot(ans.source_scope)) and
            not phase_errors(scene_snapshot(ans.predicted_scope),'ATTACHED_TRANSFER') and scene_authority(scene(node))==authority,
            'transfer prediction refused: '+ans.reason)
    p=req.waypoints[-1].position
    return dict(measured_joints=q,goal_m=[p.x,p.y,p.z],place_xy=[place['x'],place['y']],duration_ns=duration,compute_s=budget())
