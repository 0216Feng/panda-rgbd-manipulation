"""Time a connection and six 20 mm descents from a measured pre-place; no controller clients."""
import argparse
from copy import deepcopy
from pathlib import Path
import time
import numpy as np
from scipy.interpolate import CubicSpline
import yaml
from rclpy.serialization import serialize_message
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker
from check_standoff import arm,hand_goal,save_request
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.placement_timing import make_stage


def run(root,binary,out,cruise=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local timing replay only')
    geo=root/'refined_descent';g=read(geo/'result.json')
    require(g['geometry_pass'] and g['source_sha256']==digest(root/'result.json') and not g['upper_hold_steps'],
            'no measured compact geometry')
    order=read(geo/'ordered_nodes.json');nodes=[load_cdr(geo/(str(i)+'.cdr')) for i in order]
    xyz=np.array([hand_goal(n)[:3] for n in nodes]);qs=np.array([arm(n) for n in nodes])
    depth=xyz[0,2]-xyz[:,2];last=depth[-1];cut=np.r_[0,last-np.arange(6,-1,-1)*.02]
    measured=read(root/'physical_transfer.json')['final_joints']
    require(np.all(np.diff(depth)>0) and np.all(np.diff(cut)>0) and cut[1]<.12 and
            np.array_equal(qs[0],[measured[n] for n in ARM]),'invalid measured placement span')
    curve=CubicSpline(depth,qs,axis=0)
    cfg=root/'generated/matched_params.yaml';params=yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters']
    caps=np.array([[params['robot_description_planning']['joint_limits'][n][k] for k in ('max_velocity','max_acceleration','max_jerk')]
                   for n in ARM])*[.01,.01,1.]
    before=root/'before_lift_sweep'
    require(read(before/'result.json')['passes']==27 and read(root/'physical_lift.json')['reached'],'unverified closure hypotheses')
    bodies=[load_cdr(before/(str(i)+'.cdr')).payload for i in range(27)]
    src=(root/'generated/outside_45/scene-1.cdr').read_bytes()
    out.mkdir();stages=[];clock=time.monotonic();end=None
    for stage,(a,b) in enumerate(zip(cut,cut[1:])):
        dest=out/f'stage_{stage}';dest.mkdir();(dest/'scene-0.cdr').write_bytes(src)
        try:path,duration=make_stage(curve,a,b,caps,cruise)
        except ValueError as exc:
            atomic(out/'result.json',dict(source_sha256=digest(root/'result.json'),failed_stage=stage,reason=str(exc),
                all_checked=False,cruise=cruise,command_sent=False,qualification=False))
            print(stage,str(exc));return
        start=path.points[0].positions
        if end is not None:require(np.max(np.abs(np.array(start)-end))<=1e-9,'unjoined timed stages')
        end=np.array(path.points[-1].positions);raw=serialize_message(path)
        (dest/'command.cdr').write_bytes(raw);schedule=[]
        for i,body in enumerate(bodies):
            req=deepcopy(nodes[0]);arm(req,start);req.payload=deepcopy(body);req.start_state.attached_collision_objects=[]
            req.velocity_scaling=req.acceleration_scaling=.01
            target=xyz[0]+(xyz[-1]-xyz[0])*(b/last)
            for k,v in zip('xyz',target,strict=True):setattr(req.waypoints[0].position,k,v)
            save_request(dest,str(i),req);(dest/f'{i}-spline.cdr').write_bytes(raw);schedule.append(f'{i} 0')
        text=checker(binary,cfg,dest,schedule,'--descent-spline','timing',timeout=120)
        cases=[]
        for i in range(27):
            line,=[l for l in text.splitlines() if l.startswith(f'SPLINE {i} ')]
            f=line.split();require(f[2] in ('SAMPLED','REFUSED'),'unknown spline outcome')
            gap=float(f[5]) if f[2]=='SAMPLED' and f[5]!='NA' else None
            matches=[l for l in text.splitlines() if l.startswith(f'DESCENT_FK {i} ')]
            err=list(map(float,matches[0].split()[2:])) if len(matches)==1 else []
            ok=(gap is not None and int(f[3])==2*len(path.points)-1 and int(f[4])==0 and gap>=.005 and
                len(err)==2 and err[0]<=1e-5 and err[1]<=1e-5)
            cases.append(dict(record=line,passed=ok,gap_m=gap,fk_errors=err))
        stages.append(dict(stage=stage,drop_m=b-a,duration_s=duration,knots=len(path.points),passes=sum(c['passed'] for c in cases),
                           command_sha256=digest(dest/'command.cdr'),cases=cases))
        atomic(dest/'result.json',stages[-1]);print(stage,duration,stages[-1]['passes'],cases[0],flush=True)
    report=dict(geometry_sha256=digest(geo/'result.json'),source_sha256=digest(root/'result.json'),checker_sha256=digest(binary),
                stages=stages,total_duration_s=sum(s['duration_s'] for s in stages),all_checked=all(s['passes']==27 for s in stages),
                replay_wall_s=time.monotonic()-clock,cruise=cruise,command_sent=False,qualification=False)
    atomic(out/'result.json',report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','binary','output'):p.add_argument(k,type=Path)
    p.add_argument('--cruise',action='store_true',help='use C2 ramps around a constant progress-rate interval')
    a=p.parse_args();run(a.source.resolve(),a.binary.resolve(),a.output.resolve(),a.cruise)
