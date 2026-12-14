"""Compare observed settled views with a model-only branch-ordering proxy."""
import argparse
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from audit_live_outside_pregrasp import audit,ROOT,require,digest,read,load_cdr
from check_standoff import arm,hand_goal
from outside_camera_visibility import Visibility
from screen_approach_joint_travel import rank
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic


def setup(run,build):
    g=run/'generated';selection=read(g/'result.json');ref=read(run/'reference.json')
    params=yaml.safe_load((g/'matched_params.yaml').read_text())['payload_prediction_server']['ros__parameters']
    fk_dir=ROOT/'artifacts/runs/coupled_clearance_fk_20261118'
    fklib,=fk_dir.glob('endpoint_fk*.so');adapter,=build.glob('offline_panda_ik*.so')
    require(digest(fklib)==selection['fk_sha256'] and digest(adapter)==selection['adapter_sha256'],'solver changed')
    sys.path[:0]=[str(fk_dir),str(build)];import endpoint_fk,offline_panda_ik
    fk=endpoint_fk.EndpointFk(params['robot_description'])
    vis=Visibility(params['robot_description'],fk,run/'world.sdf',read(run/'initial.json'),ref['position_m'])
    return selection,vis,fk,offline_panda_ik,source_position_domains(params['robot_description'])


def run(control,blocked,build,out):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (control,blocked,build,out)) and not out.exists(),'fresh private output required')
    data=dict(physical_trials_added=0,qualification=False,proxy_only=True,observed={},alternatives={})
    for k,folder in [('hand_axis',control),('vertical',blocked)]:
        summary=audit(folder);result=read(folder/'result.json')
        require(summary['visible']==(k=='hand_axis') and summary['controller_goals']==1,'unexpected observed boundary')
        sel,vis,fk,ik,domain=setup(folder,build)
        starts=result['execution']['start']['positions'];final=result['execution']['final']['positions']
        baseline=vis.estimate([starts[n] for n in ARM],starts)
        endpoint=vis.estimate([final[n] for n in ARM],final)
        data['observed'][k]=dict(start=baseline,end=endpoint,observed_area_ratios=summary['area_ratios'],
            observed_center_errors_m=summary['center_errors_m'],capture_sha256=summary['capture_sha256'])
    base=blocked/'generated/outside_45';case=sel['cases']['45'];pick,_=case['local_pair']
    grasp=hand_goal(load_cdr(base/(pick+'.cdr')));axis=Rotation.from_quat(grasp[3:]).apply([0.,0.,-1.])
    upright=np.array([0.,0.,1.]);qmap={k:arm(load_cdr(base/(k+'.cdr'))) for k in case['pick']['passed']}
    lo,hi=(np.array(domain[k]) for k in ('lower_bounds','upper_bounds'))
    for key,direction in [('vertical',upright),('bisector',(axis+upright)/np.linalg.norm(axis+upright))]:
        pre=list(grasp);pre[:3]=(np.array(grasp[:3])+.08*direction).tolist()
        pairs,_=rank(fk,ik,[pre,grasp],lo,hi,qmap)
        chosen={}
        for p in pairs:
            if p['chord_rad']>.5 or p['grid'] in chosen:continue
            chosen[p['grid']]=dict(chord_rad=p['chord_rad'],start=vis.estimate(p['pre'],final),
                                    end=vis.estimate(qmap[p['grid']],final))
        data['alternatives'][key]=chosen
    atomic(out,data);print(data)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('control','blocked','build','out'):p.add_argument(n,type=Path)
    a=p.parse_args();run(*(v.resolve() for v in (a.control,a.blocked,a.build,a.out)))
