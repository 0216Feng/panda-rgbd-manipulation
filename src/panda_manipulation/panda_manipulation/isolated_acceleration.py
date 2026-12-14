"""Narrow derivative reconstruction for rejected calibrated straight-line carry references."""
from copy import deepcopy
import json
from pathlib import Path

import numpy as np
import yaml
from . import transfer_spline_projection_worker as w
from .projection_refusal import PREFIX,decode
from .shared_arm_timing import trajectory_digest

POLICY='single_interior_acceleration_reconstruction_v1'


def require(ok,message):
    if not ok:raise ValueError(message)


def segment_bound(path,times):
    controls=w.reference_controls(path,times)
    # Each capsule about an original joint segment is convex and contains its Bezier hull.
    edge=controls[:,-1,:];square=np.einsum('ij,ij->i',edge,edge)
    require(np.all(square>0),'repeated knot')
    u=np.clip(np.einsum('ijk,ik->ij',controls,edge)/square[:,None],0.,1.)
    return float(np.linalg.norm(controls-edge[:,None,:]*u[:,:,None],axis=2).max())


def reconstruct(original,caps):
    path,t=w.trajectory_inputs(original,check_initial_velocity=False)
    q,v,a=[np.array([getattr(p,key) for p in path.points]) for key in ('positions','velocities','accelerations')]
    d=q[-1]-q[0];norm=float(d@d)
    require(norm>0 and np.shape(caps)==(7,3) and np.all(np.isfinite(caps)) and np.all(caps>0),'invalid span or limits')
    u=(q-q[0])@d/norm
    require(np.all(np.diff(u)>0) and np.linalg.norm(q-q[0]-np.outer(u,d),axis=1).max()<1e-9
            and np.linalg.norm(v-np.outer(v@d/norm,d),axis=1).max()<1e-9,
            'expected a strictly monotone collinear path and tangent velocities')
    abnormal=abs(a)>1000*caps[:,1]
    ids=np.flatnonzero(abnormal.any(axis=1))
    require(len(ids)==1 and 0<ids[0]<len(a)-1,'expected one extreme interior acceleration knot')
    i=int(ids[0])
    require(np.all(abs(v)<=caps[:,0]+1e-8) and np.all((abs(a)<=caps[:,1]+1e-8)|abnormal),
            'additional reference derivatives outside caps')
    dt=np.diff(t[i-1:i+2])*1e-9
    slopes=np.diff(v[i-1:i+2],axis=0)/dt[:,None]
    for j,h in zip((i-1,i),dt):
        require(np.linalg.norm(q[j+1]-q[j]-.5*h*(v[j]+v[j+1]))<=1e-5,'neighbor positions/velocities inconsistent')
    corrected=deepcopy(original)
    accel=np.where(abnormal[i],(v[i+1]-v[i-1])/sum(dt),a[i])
    require(np.all(abs(accel)<=caps[:,1]+1e-8),'reconstructed knot acceleration exceeds configured caps')
    corrected.joint_trajectory.points[i].accelerations=accel.tolist()
    bound=segment_bound(corrected.joint_trajectory,t)
    require(bound<=1e-5,'reconstructed reference leaves checked joint segments')
    first=w.initial_timing(w.calibrated_rest_seed(corrected)[0],w.STRETCH_PROFILES_MILLI[0]/1000.)
    first_path,first_times=w.trajectory_inputs(first)
    first_v=np.array([p.velocities for p in first_path.points[i-1:i+2]])
    first_dt=np.diff(first_times[i-1:i+2])*1e-9
    first_ratio=float(np.max(abs(np.diff(first_v,axis=0)/first_dt[:,None])/caps[:,1]))
    require(first_ratio<=1.,'neighbor velocity slopes exceed cap at the first declared schedule')
    return corrected,dict(knot=i,time_ns=t[i],old_acceleration=a[i].tolist(),new_acceleration=accel.tolist(),
                          original_neighbor_peak_ratio=float(np.max(abs(slopes)/caps[:,1])),
                          first_declared_schedule_neighbor_peak_ratio=first_ratio,
                          reference_segment_hull_bound_rad=bound)



def configured_caps():
    config=Path(w.get_package_share_directory('moveit_resources_panda_moveit_config'))/'config/joint_limits.yaml'
    limits=yaml.safe_load(config.read_text())['joint_limits']
    return np.array([[limits[n][k] for k in ('max_velocity','max_acceleration','max_jerk')] for n in w.ARM])*[.03,.03,1.]


def prepare(original,event):
    reason=event['projection_refused_reference']['reason']
    require(reason.startswith(PREFIX),'not a typed infeasibility')
    attempts=json.loads(reason[len(PREFIX):])
    require([r['stretch_milli'] for r in attempts]==list(w.STRETCH_PROFILES_MILLI) and
            all(r['infeasible_joint'] in w.ARM for r in attempts),'incomplete projection refusal')
    require(event['executed'] is False and event['controller_commanded'] is False and
            event['phase']=='ATTACHED_TRANSFER' and event['step']=='ompl_to_pre_place' and
            not event['errors'] and event['path_constraints_checked'] is True and
            'execution_trajectory_sha256' not in event and 'action_status' not in event and
            trajectory_digest(original)==event['retimed_trajectory_sha256'],'repair not bound to unsent reference')
    corrected,proof=reconstruct(original,configured_caps())
    return corrected,dict(policy=POLICY,refused_event=deepcopy(event),knot_repair=proof,
                          corrected_sha256=trajectory_digest(corrected))


def check_projected(corrected,command):
    require(w.geometry_digest(corrected)==w.geometry_digest(command),'corrected command changed knots')
    bound=segment_bound(*w.trajectory_inputs(command))
    require(bound<=1e-5,'projected spline leaves original joint segments')
    return bound


def verify_repair(task):
    from rclpy.serialization import deserialize_message
    from moveit_msgs.msg import RobotTrajectory
    from .calibrated_suffix import decode_projected_command
    events=task.get('arm_timing_events',[])
    repairs=[e for e in events if 'acceleration_repair' in e]
    admissions=[r for r in task.get('computation_budget',{}).get('events',[])
                if r['kind']=='admission' and r['label']=='isolated_acceleration_reconstruction']
    if not repairs:
        require(not admissions or (len(admissions)==1 and any('acceleration_repair_refusal' in e
                and e['controller_commanded'] is False for e in events)),'missing repair admission outcome')
        return
    event,=repairs
    require(len(admissions)==1 and task.get('enable_acceleration_repair') is True and not task.get('enable_projection_replan')
            and not task.get('enable_first_pass_reference'),
            'unrequested acceleration repair')
    rec=event['acceleration_repair'];old=rec['refused_event']
    original=deserialize_message(decode(old),RobotTrajectory)
    corrected,expected=prepare(original,old)
    require(all(rec[k]==v for k,v in expected.items()) and old['sequence']==event['sequence']
            and old['input_trajectory_sha256']==event['input_trajectory_sha256']
            and old['source_expected']==event['source_expected'] and old['phase']==event['phase']
            and old['step']==event['step'] and old['low_attitude_constraints']==event['low_attitude_constraints'],
            'repair evidence or source changed')
    if event['controller_commanded']:
        proj=event['spline_projection']
        command=decode_projected_command(task['calibrated_suffix_audit']['projected_transfer_command'])
        require(trajectory_digest(command)==event['execution_trajectory_sha256']==proj['command_sha256']
                and proj['source_sha256']==rec['corrected_sha256']==event['projection_reference_sha256']
                and rec['projected_segment_hull_bound_rad']==check_projected(corrected,command),
                'executed spline differs from independently reconstructed repair')
