"""Locate a rejected scene joint vector on the previously dispatched polynomial, without assigning it a timestamp."""
import argparse
import re
from math import comb
from pathlib import Path
import numpy as np
from scipy.optimize import minimize_scalar
from moveit_msgs.msg import RobotTrajectory
from rclpy.serialization import deserialize_message
from panda_manipulation.carry_time_law import ARM,time_ns
from panda_manipulation.outside_time_law import controls
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.outside_route import readback_errors
from panda_manipulation.resumable_experiment import atomic
from check_standoff import read,digest


def replay(folder,out):
    r=read(folder/'result.json');t=r['pipeline_result']
    if r['final_state']!='FAILED' or readback_errors(t,folder/'outside_timing'):raise ValueError('failed validated prefix required')
    reason=t['failure_reason'];e=t['private_prediction_events'][-1]
    pattern=r'outside segment joint start differs: first_offending_joint=(panda_joint[1-7]) request_stamp_ns=(\d+) scene_stamp_ns=(\d+) live=1 joints\(request,path,scene\)=(.*);'
    match=re.fullmatch(pattern,reason)
    if not match or e['errors']!=[reason] or e['source_acquisition_report']['failure_stage']!='path_validation':
        raise ValueError('wrong rejection')
    names=[];rows=[]
    for part in match[4].split(';'):
        name,xyz=part.split(':');names.append(name);rows.append(list(map(float,xyz.split(','))))
    request,path,scene=np.array(rows).T
    last=t['outside_live_events'][-1];fb=last['feedback']
    if (names!=ARM or not np.array_equal(request,path) or not np.array_equal(request,fb['positions'][:7]) or
            int(match[2])!=fb['stamp_ns'] or fb!=t['outside_handoffs'][-1]['accepted']):
        raise ValueError('captured request and measured start do not match')
    moves=[a for a in t['arm_timing_events'] if a.get('controller_commanded')]
    previous=moves[-1]
    if previous['step']!='cartesian_place_descent_stage_1_of_6' or last['step']!='cartesian_place_descent_stage_2_of_6':
        raise ValueError('unexpected transition')
    side=previous['outside_shape_time_law']['proposal']
    f=folder/'outside_timing'/side['file']
    if digest(f)!=side['raw_sha256']:raise ValueError('sidecar hash differs')
    traj=deserialize_message(f.read_bytes(),RobotTrajectory)
    if trajectory_digest(traj)!=previous['execution_trajectory_sha256']:raise ValueError('not the actual controller command')
    pts=traj.joint_trajectory.points;best=None
    for a,b in zip(pts[:-1],pts[1:],strict=True):
        begin=time_ns(a)*1e-9;dt=(time_ns(b)-time_ns(a))*1e-9;poly=controls(a,b,dt)[0]
        def diff(u):
            weights=[comb(5,k)*(1-u)**(5-k)*u**k for k in range(6)]
            return (np.asarray(a.positions)-scene)+np.array(weights)@poly
        mid=minimize_scalar(lambda u:np.linalg.norm(diff(u)),bounds=(0.,1.),method='bounded')
        for u in (0.,mid.x,1.):
            candidate=(float(np.linalg.norm(diff(u))),begin+dt*u,float(np.max(np.abs(diff(u)))))
            if best is None or candidate<best:best=candidate
    end=time_ns(pts[-1])*1e-9;delta=np.abs(scene-request)
    data=dict(original_state=r['final_state'],original_task_sha256=digest(folder/'result.json'),previous_step=previous['step'],
              previous_command_sha256=trajectory_digest(traj),request_stamp_ns=int(match[2]),scene_stamp_ns=int(match[3]),
              scene_request_max_rad=float(max(delta)),worst_joint=names[int(np.argmax(delta))],scene_request_abs_rad=delta.tolist(),
              request_first_point_error_rad=float(max(abs(request-path))),observed_feedback_age_s=fb['header_age_s'],
              measured_max_arm_speed_rad_s=max(map(abs,fb['velocities'][:7])),
              previous_endpoint_feedback_max_rad=float(max(abs(np.array(pts[-1].positions)-request))),
              nearest_previous_curve_norm_rad=best[0],nearest_previous_curve_max_rad=best[2],
              nearest_reference_time_s=best[1],reference_time_remaining_s=end-best[1],
              command_duration_s=end,scope='nearest point on command geometry, not a measurement of scene latency',
              commands=0,qualification=False)
    atomic(out,data);print(data)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();replay(a.trial,a.out)
