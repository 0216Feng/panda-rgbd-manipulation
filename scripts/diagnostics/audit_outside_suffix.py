"""Independent readback of the retained, unsent negative-Y suffix request/response CDRs."""
import argparse
from math import isfinite
from pathlib import Path
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.low_attitude_transfer import metrics,refusals
from panda_manipulation.home_feedback import HOME
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.loaded_path_precheck import advance_predicted_state
from panda_manipulation.payload_prediction import prediction_response_errors
from panda_manipulation.pick_plan_pipeline import joint_trajectory_quality_metrics,place_descent_trajectory_quality_error
from panda_manipulation.resumable_experiment import atomic
from replay_certified_carry_pair import ROOT,digest,read,require,scene_snapshot


def audit(folder):
    r=read(folder/'result.json')
    require(r['qualification'] is False and r['physical_trials_added']==0 and r['verified_descent_stages']==6
            and r['release_verified'] and r['nominal_home_planned'],'not a complete nominal suffix')
    names=['transfer',*(f'cartesian_place_descent_stage_{i}_of_6' for i in range(1,7)),'retreat','home']
    require([s['name'] for s in r['steps']]==names,'incorrect stage order')
    state=None;world=None;ids={};placed=None
    for name,step in zip(names,r['steps'],strict=True):
        paths=[folder/f'{name}_{k}.cdr' for k in ('request','response')]
        ids[name]=[digest(p) for p in paths]
        q,a=[deserialize_message(p.read_bytes(),kind) for p,kind in zip(paths,(Query.Request,Query.Response),strict=True)]
        scope=scene_snapshot(a.source_scope)
        world=scope if world is None else world
        require(world==scope and a.valid and a.fraction==1. and step['valid'] and not step['errors']
                and not prediction_response_errors(q,a,world) and q.source_phase=='APPROACH_WORLD','scope or outcome differs')
        phase=('ATTACHED_TRANSFER' if name=='transfer' else 'RELEASED_CLEARANCE' if name=='retreat'
               else 'FINISHED_WORLD' if name=='home' else 'ATTACHED_DESCENT')
        require(q.phase==phase and q.mode==(1 if phase=='ATTACHED_DESCENT' else 2),'incorrect service mode')
        joint=q.start_state.joint_state;start=dict(zip(joint.name,joint.position,strict=True))
        if state is not None:
            last=dict(zip(state.joint_state.name,state.joint_state.position,strict=True))
            if name=='retreat':
                require(all(start[n]==last[n] for n in ARM) and all(start[n]==.035 for n in ('panda_finger_joint1','panda_finger_joint2'))
                        and not q.start_state.attached_collision_objects,'release changed arm or retained attachment')
                placed=q.payload
            else:require(q.start_state==state,'disconnected request state')
        if phase.startswith('ATTACHED'):
            body,=q.start_state.attached_collision_objects
            require(body.link_name=='panda_hand' and body.object==q.payload,'loaded geometry differs')
        else:require(q.payload==placed and placed.header.frame_id=='world','released object not retained')
        jt=a.trajectory.joint_trajectory
        # Planning adapters may move the seed inside their own registered numerical tolerance.
        start_delta=max(abs(start[n]-v) for n,v in zip(ARM,jt.points[0].positions,strict=True))
        require(list(jt.joint_names)==ARM and start_delta<1e-6,'trajectory does not start at the given joints')
        if name=='transfer':
            timing=metrics(a.trajectory);require(timing==r['timing'] and not refusals(timing),'transfer guard differs')
        elif phase=='ATTACHED_DESCENT':
            quality=joint_trajectory_quality_metrics(list(jt.joint_names),list(jt.points))
            require(quality==step['quality'] and not place_descent_trajectory_quality_error(name,quality,15.,.5),'descent guard differs')
        elif name=='retreat':
            require(q.measure_release_start_clearance and a.release_start_clearance_available and
                    a.release_start_clearance_m==r['release_clearance']['distance_m']>=.005
                    and metrics(a.trajectory)==step['timing'] and step['timing']['length_rad']<=1.5,'release or retreat guard differs')
        else:
            goal,=q.motion_plan_request.goal_constraints
            require([j.joint_name for j in goal.joint_constraints]==ARM and [j.position for j in goal.joint_constraints]==list(HOME)
                    and all(j.tolerance_above==j.tolerance_below==.01 for j in goal.joint_constraints),'home goal changed')
            error=max(abs(v-h) for v,h in zip(jt.points[-1].positions,HOME,strict=True))
            require(isfinite(error) and error<=.01,'planned home endpoint outside goal')
        state=advance_predicted_state(q.start_state,a.trajectory)
    return dict(capture_sha256=digest(folder/'result.json'),steps=len(ids),planned_home_error_rad=error,
                joined_cdr_sha256=ids,qualification=False,physical_trials_added=0)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();folder=a.folder.resolve();out=a.out.resolve()
    require(folder.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(folder) and not out.exists(),'fresh private output required')
    result=audit(folder);atomic(out,result);print(result['steps'],result['planned_home_error_rad'])
