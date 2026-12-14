"""Compare two measured polyline references at equal fractions of joint arc length."""
import argparse
from pathlib import Path
import subprocess
import sys
import numpy as np
from panda_manipulation.first_pass_reference import checked_selection,unpacked
from panda_manipulation.carry_time_law import trajectory_inputs
from panda_manipulation.isolated_acceleration import segment_bound
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.transfer_spline_projection import MAX_WALL_S
from panda_manipulation.resumable_experiment import atomic
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import RobotTrajectory
from audit_ranked_pregrasp_pair import ROOT,read,sha,require


def polyline_gap(p,q):
    grids=[]
    for points in (p,q):
        require(points.ndim==2 and points.shape[1]==7 and len(points)>=2 and np.isfinite(points).all(),'invalid arm knots')
        lengths=np.linalg.norm(np.diff(points,axis=0),axis=1)
        require(np.all(lengths>0),'duplicate knots')
        s=np.r_[0.,np.cumsum(lengths)];grids.append(s/s[-1])
    require(max(np.linalg.norm(p[i]-q[i]) for i in (0,-1))<1e-9,'endpoint mismatch')
    u=np.union1d(*grids)
    # Both paths are affine between union knots; the norm of their difference is convex there.
    a,b=[np.column_stack([np.interp(u,s,points[:,j]) for j in range(7)]) for s,points in zip(grids,(p,q),strict=True)]
    delta=np.linalg.norm(a-b,axis=1);i=int(delta.argmax())
    def vertex_lower_bound(x,y):
        edges=y[1:]-y[:-1];square=np.einsum('ij,ij->i',edges,edges)
        errors=[]
        for point in x:
            diff=point-y[:-1];projection=np.clip(np.einsum('ij,ij->i',diff,edges)/square,0,1)
            errors.append(float(np.min(np.linalg.norm(diff-projection[:,None]*edges,axis=1))))
        worst=int(np.argmax(errors))
        return dict(knot=worst,distance_rad=errors[worst])
    return dict(maximum_gap_rad=float(delta[i]),at_arc_fraction=float(u[i]),union_knots=len(u),
                first_to_second_lower=vertex_lower_bound(p,q),second_to_first_lower=vertex_lower_bound(q,p))


def inspect(folder):
    t=read(folder/'result.json')['pipeline_result']
    e,=[e for e in t['arm_timing_events'] if 'first_pass_reference' in e]
    r=e['first_pass_reference'];a,b=[unpacked(r[k+'_cdr']) for k in ('first','second')]
    require(checked_selection(r,a,b)=='second' and e['controller_commanded'] is False,'expected unsent curved transfer')
    arrays=[np.array([p.positions for p in traj.joint_trajectory.points]) for traj in (a,b)]
    gap=polyline_gap(*arrays)
    report=dict(gap=gap,source_sha256=sha(folder/'result.json'),options={})
    for key,traj in [('first',a),('second',b)]:
        path,times=trajectory_inputs(traj,check_initial_velocity=False)
        acc=np.array([p.accelerations for p in path.points]);i,j=np.unravel_index(np.abs(acc).argmax(),acc.shape)
        proc=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
            input=serialize_message(traj),capture_output=True,timeout=MAX_WALL_S)
        row=dict(source_sha256=trajectory_digest(traj),knots=len(times),peak_accel_rad_s2=float(acc[i,j]),
                 peak_knot=int(i),peak_joint=path.joint_names[j],projected=proc.returncode==0)
        report['options'][key]=row
        if proc.returncode:
            row['reason']=proc.stderr.decode(errors='replace').splitlines()[-1];continue
        cmd=deserialize_message(proc.stdout,RobotTrajectory)
        require(all(x.positions==y.positions for x,y in zip(path.points,cmd.joint_trajectory.points,strict=True)),
                'projected waypoints differ')
        cp,ct=trajectory_inputs(cmd);hull=segment_bound(cp,ct)
        row.update(command_sha256=trajectory_digest(cmd),duration_ns=ct[-1],hull_bound_rad=hull,
                   conservative_bound_to_second_polyline_rad=hull+(gap['maximum_gap_rad'] if key=='first' else 0.))
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('pair',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args()
    if a.out.exists() or not a.out.resolve().is_relative_to(ROOT/'artifacts/runs'):p.error('new local output required')
    report=dict(cases={k:inspect(a.pair/k/'ranked') for k in ('original','centered')},physical_trials_added=0,qualification=False)
    atomic(a.out,report);print(report)
