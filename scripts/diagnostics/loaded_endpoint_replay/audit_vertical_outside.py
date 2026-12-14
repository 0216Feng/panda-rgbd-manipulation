"""Replay the vertical-translation contrast: unchanged hand pose and no controller."""
import argparse
from math import dist
from pathlib import Path
import sys
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query,RetimeArmTrajectory
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.low_attitude_transfer import metrics
from panda_manipulation.payload_prediction import prediction_response_errors
from panda_manipulation.shared_arm_timing import response_timing_errors
from panda_manipulation.resumable_experiment import atomic
from audit_closure_sweep import grade
from check_standoff import arm,hand_goal
from audit_live_outside_pregrasp import ROOT,digest,read,require,load_cdr
from replay_certified_carry_pair import scene_snapshot
from moveit_msgs.msg import PlanningScene


def audit(source,run):
    r=read(run/'result.json');src=read(source/'result.json')
    require(r['source_sha256']==digest(source/'result.json') and r['approach_direction']=='base_vertical' and
            r['limit_rad']==.5 and r['commands']==0,'unexpected experiment')
    root=source/'generated';sc=read(root/'result.json');case=root/'outside_45'
    fk_dir=ROOT/'artifacts/runs/coupled_clearance_fk_20261118';lib,=fk_dir.glob('endpoint_fk*.so')
    require(digest(lib)==sc['fk_sha256'],'FK changed');sys.path.insert(0,str(fk_dir));import endpoint_fk
    fk=endpoint_fk.EndpointFk(yaml.safe_load((root/'matched_params.yaml').read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    scope=scene_snapshot(load_cdr(case/'scene-1.cdr',PlanningScene))
    complete=[]
    for i,row in enumerate(r['checks']):
        p=load_cdr(run/f'case_{i}_request.cdr');ans=load_cdr(run/f'case_{i}_response.cdr',Query.Response)
        grasp=load_cdr(case/(row['grid']+'.cdr'));goal=hand_goal(grasp)
        require(row['grid'] in sc['cases']['45']['pick']['passed'] and p.waypoints==grasp.waypoints and
                p.phase==p.source_phase=='READY_WORLD' and p.mode==1 and p.max_step==.001 and not p.start_state.attached_collision_objects,
                'contact or target changed')
        start=p.start_state.joint_state;initial=dict(zip(start.name,start.position,strict=True))
        for name in ('panda_finger_joint1','panda_finger_joint2'):
            require(initial[name]==src['execution']['final']['positions'][name],'not measured open width')
        if not row['accepted']:continue
        require(ans.valid and ans.fraction==1. and not prediction_response_errors(p,ans,scope),'unchecked accepted geometry')
        rr=load_cdr(run/f'retime_{i}_request.cdr',RetimeArmTrajectory.Request)
        rt=load_cdr(run/f'retime_{i}_response.cdr',RetimeArmTrajectory.Response)
        require(rr.trajectory==ans.trajectory and rr.command_clearance_policy==rt.command_clearance_policy=='phase_world_clearance_v1'
                and rr.phase=='READY_WORLD' and scene_snapshot(rt.source_scope)==scope and not response_timing_errors(rr,rt) and
                rt.validated_samples==rt.clearance_samples>0 and rt.minimum_world_clearance_m>=.005,
                'retimed trajectory not verified in source scene')
        timing=metrics(rt.trajectory);points=rt.trajectory.joint_trajectory.points
        require(timing['length_rad']==row['retimed_length_rad']<=.5 and list(rt.trajectory.joint_trajectory.joint_names)==ARM
                and max(abs(q-initial[n]) for n,q in zip(ARM,points[0].positions,strict=True))<=1e-6,'retimed start or length differs')
        xyz=np.asarray([fk.pose(list(sample.positions)) for sample in points])
        projected=goal[2]+.08-xyz[:,2]
        lateral=float(np.linalg.norm(xyz[:,:2]-np.asarray(goal[:2]),axis=1).max())
        rotation=float((Rotation.from_quat(goal[3:]).inv()*Rotation.from_quat(xyz[:,3:])).magnitude().max())
        require(abs(projected[0])<.0008 and abs(projected[-1]-.08)<.0008 and projected.min()>=-.0008 and
                projected.max()<=.0808 and np.diff(projected).min()>=-.00016 and lateral<=.001 and rotation<=.01,
                'retimed geometry deviates from the intended vertical segment')
        closed=load_cdr(run/f'endpoint_{i}/0.cdr')
        require(dist(arm(closed),points[-1].positions)<1e-8 and closed.payload==grasp.payload
                and grade((run/f'endpoint_{i}/closure.log').read_text())['passed'],'closure not bound to returned endpoint')
        complete.append(dict(candidate=row['grid'],length_rad=timing['length_rad'],clearance_m=rt.minimum_world_clearance_m,
                             max_lateral_error_m=lateral,max_hand_rotation_rad=rotation,sampled_knots=len(points)))
    require(len(complete)==sum(x['accepted'] for x in r['checks']),'missing branch')
    return dict(result_sha256=digest(run/'result.json'),checks=complete,physical_trials_added=0,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','run','out'):p.add_argument(k,type=Path)
    a=p.parse_args();base=a.run.resolve();out=a.out.resolve()
    require(base.is_relative_to(ROOT/'artifacts/runs') and a.source.resolve().is_relative_to(ROOT/'artifacts/runs')
            and out.is_relative_to(base) and not out.exists(),'fresh private output required')
    result=audit(a.source.resolve(),base);atomic(out,result);print(result)
