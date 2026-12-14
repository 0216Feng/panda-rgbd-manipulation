"""Move elbow adjustment into the existing diagonal carry, keeping all task-space endpoints."""
import argparse
from pathlib import Path
from shutil import copyfile
import sys
import numpy as np
import yaml
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation
from rclpy.serialization import serialize_message
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker
from check_standoff import arm,hand_goal,save_request
from generate_fused_placement import continuation
from inspect_endpoint_sensors import ROOT,read,digest,atomic,require
from panda_manipulation.ik_consistency import ARM,source_position_domains
from panda_manipulation.placement_timing import make_stage


def run(root,out,binary,*,portion,rate=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,out,binary)) and not out.exists(),'fresh local replay required')
    require(portion in (1.,.5),'expected full or midpoint control')
    r=read(root/'result.json');g=root/'generated';gen=read(g/'result.json');carry=read(root/'physical_transfer.json')
    require(r['physical_transfer']==carry and carry['reached'] and read(root/'physical_lift.json')['reached'],'no measured lift/transfer')
    cfg=g/'matched_params.yaml';params=yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters']
    urdf=params['robot_description'];domain=source_position_domains(urdf)
    lo,hi=[np.asarray(domain[k]) for k in ('lower_bounds','upper_bounds')]
    sys.path.insert(0,str(ROOT/'artifacts/runs/coupled_clearance_fk_20261118'));import endpoint_fk
    require(digest(Path(endpoint_fk.__file__))==gen['fk_sha256'],'FK differs');fk=endpoint_fk.EndpointFk(urdf)
    key=gen['cases']['45']['local_pair'][1];candidate=load_cdr(g/'outside_45'/(key+'.cdr'))
    release=arm(candidate);at_release=np.array(fk.pose(release))
    req=load_cdr(root/'transfer_prediction/route_0_request.cdr');q=arm(req);origin=np.array(fk.pose(q));goal=np.array(hand_goal(req))
    require(len(req.waypoints)==1 and (Rotation.from_quat(goal[3:]).inv()*Rotation.from_quat(at_release[3:])).magnitude()<=1e-5,'not the same high orientation')
    _,reverse=continuation(fk,at_release,goal[:3]-at_release[:3],release,None,lo,hi)
    observed=np.array([carry['final_joints'][n] for n in ARM])
    guide=observed+portion*(reverse[-1]-observed)
    ts,qs=continuation(fk,origin,goal[:3]-origin[:3],q,guide,lo,hi,transfer=True)
    vlim=params['robot_description_planning']['joint_limits']
    caps=np.array([[vlim[n][k] for k in ('max_velocity','max_acceleration','max_jerk')] for n in ARM])
    report=dict(source_sha256=digest(root/'result.json'),portion=portion,nominal_elapsed_s=carry['compute_s'],
                measured_prior_posture=observed.tolist(),guide=guide.tolist(),proposed_high=qs[-1].tolist(),
                rate_coordinate=rate,controller_goals=0,qualification=False)
    out.mkdir()
    def gate(curve,a,b,scale,stage,mode,waypoint=None):
        from panda_manipulation.placement_timing import rate_stage
        try:cmd,dur=rate_stage(curve,a,b,caps*scale) if rate else make_stage(curve,a,b,caps*scale,True)
        except ValueError as exc:return dict(stage=stage,passed=False,reason=str(exc))
        d=out/str(stage);d.mkdir();copyfile(g/'outside_45/scene-1.cdr',d/'scene-0.cdr')
        # Rebuild all private attachment transforms from this same run's checked family.
        for i in range(27):
            f=root/'before_transfer_sweep'/f'{i}.cdr';copyfile(f,d/(('family-' if waypoint is not None else '')+str(i)+'.cdr'))
        item=load_cdr(root/'before_transfer_sweep/13.cdr')
        if waypoint is not None:
            item.mode=item.IK;item.phase='ATTACHED_DESCENT';item.velocity_scaling=item.acceleration_scaling=.01
            for k,v in zip('xyz',waypoint,strict=True):setattr(item.waypoints[0].position,k,v)
        arm(item,cmd.points[0].positions);save_request(d,'27',item)
        p=d/'27-spline.cdr';p.write_bytes(serialize_message(cmd))
        text=checker(binary,cfg,d,['27 0'],mode,'check')
        line,=[l for l in text.splitlines() if l.startswith('SPLINE 27 ')];f=line.split()
        e=[l.split()[2:] for l in text.splitlines() if l.startswith(('CARRY_FK 27 ','DESCENT_FK 27 '))]
        gap=float(f[5]) if f[2]=='SAMPLED' and f[5]!='NA' else None
        errors=list(map(float,e[0])) if len(e)==1 else []
        lim=(.001,.01,.002) if waypoint is None else (1e-5,1e-5)
        ok=(gap is not None and int(f[3])==2*len(cmd.points)-1 and f[4]=='0' and gap>=.005 and len(errors)==len(lim)
            and all(0<=v<=m for v,m in zip(errors,lim)))
        return dict(stage=stage,duration_s=dur,passed=ok,record=line,fk_errors=errors,command_sha256=digest(p))
    report['transfer']=gate(CubicSpline(ts,qs,axis=0),0.,1.,[.03,.02,1.],'transfer','--envelope-transfer-spline')
    # The physical endpoint differs by less than 2 mm. Use the real command goal relative to the archived high goal.
    descent=load_cdr(root/'placement_commands/6.cdr') if (root/'placement_commands/6.cdr').exists() else load_cdr(root/'placement_replay/descent_request.cdr')
    drop=np.array(hand_goal(descent))[:3]-goal[:3];high=np.array(fk.pose(qs[-1]))
    z,path=continuation(fk,high,drop,qs[-1],release,lo,hi)
    last=-drop[2];cut=np.r_[0.,last-np.arange(6,-1,-1)*.02];curve=CubicSpline(z*last,path,axis=0)
    report['suffix']=[gate(curve,a,b,[.01,.01,1.],i,'--envelope-descent-spline',high[:3]+drop*b/last)
                      for i,(a,b) in enumerate(zip(cut,cut[1:]))]
    report['suffix_duration_s']=sum(s.get('duration_s',0.) for s in report['suffix'])
    atomic(out/'result.json',report);print(report['transfer'],report['suffix_duration_s'],[(s['passed'],s.get('record',s.get('reason'))) for s in report['suffix']])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','output','checker'):p.add_argument(k,type=Path)
    p.add_argument('--portion',type=float,default=1.)
    p.add_argument('--rate-coordinate',action='store_true')
    a=p.parse_args();run(a.source.resolve(),a.output.resolve(),a.checker.resolve(),portion=a.portion,rate=a.rate_coordinate)
