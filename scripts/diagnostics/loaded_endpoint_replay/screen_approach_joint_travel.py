"""Bound the open-approach branch search before sending anything to a controller."""
import argparse
from copy import deepcopy
from math import dist
import os
from pathlib import Path
import sys
import numpy as np
import yaml
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.low_attitude_transfer import metrics
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.payload_prediction import prediction_response_errors
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_arm_timing import POLICY,response_timing_errors
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from check_analytic_branches import matrix
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from audit_fresh_outside_chain import load_cdr
from audit_nominal_clearance_deadline import ROOT,read,digest,require,replay,scene_snapshot
from check_standoff import arm,hand_goal


def rank(fk,ik,goals,lo,hi,fixed_ends=None):
    hand_ee=np.eye(4);hand_ee[2,3]=.2104-.107
    transforms=[(matrix(g)@hand_ee).ravel(order='F').tolist() for g in goals]
    def solve(end,wrist):
        seed=[0.,-.785,0.,-2.356,0.,1.571,float(wrist)]
        for slot,q in enumerate(np.asarray(ik.solutions(transforms[end],float(wrist),seed))):
            if not np.isfinite(q).all() or np.any(q<=lo) or np.any(q>=hi):continue
            residual=fk.residual(q,goals[end])
            require(max(np.linalg.norm(residual[:3]),np.linalg.norm(residual[3:]))<=1e-5,'unbound analytic pose')
            yield slot,q
    pairs=[];queries=0
    grid=list(enumerate(np.linspace(lo[-1],hi[-1],33)[1:-1])) if fixed_ends is None else [
        (key,float(q[-1])) for key,q in fixed_ends.items()]
    for k,wg in grid:
        ends=list(solve(1,wg)) if fixed_ends is None else [(k,fixed_ends[k])]
        if not ends:continue
        for wp in np.linspace(max(lo[-1],wg-.5),min(hi[-1],wg+.5),17):
            starts=list(solve(0,wp));queries+=1
            for sg,qg in ends:
                for sp,qp in starts:
                    pairs.append(dict(chord_rad=dist(qg,qp),grid=k,slots=[sp,sg],pre=qp.tolist(),grasp=qg.tolist()))
    return sorted(pairs,key=lambda r:r['chord_rad']),queries


def run(source,build,out,higher=False,vertical=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (source,build,out)) and not out.exists(),'fresh offline directory required')
    witness=read(source/'audit.json')
    require(witness['capture_sha256']==digest(source/'result.json') and witness['approach_chord_rad']>.5
            and witness['visible'] and witness['controller_goals']==1,'expected observed approach refusal')
    ctrl=read(ROOT/'artifacts/baselines/negative_y_fresh_entry_20261119/offline_tools.json')
    fk_dir=ROOT/'artifacts/runs/coupled_clearance_fk_20261118'
    so,=build.glob('offline_panda_ik*.so');kl,=fk_dir.glob('endpoint_fk*.so')
    require(digest(so)==ctrl['adapter_sha256'] and digest(kl)==ctrl['fk_sha256'],'solver identity differs')
    sys.path[:0]=[str(build),str(fk_dir)]
    import offline_panda_ik as ik
    import endpoint_fk
    root=source/'generated';info=read(root/'result.json');case=root/'outside_45';pick,_=info['cases']['45']['local_pair']
    params=yaml.safe_load((root/'matched_params.yaml').read_text())
    urdf=params['payload_prediction_server']['ros__parameters']['robot_description']
    limits=source_position_domains(urdf);lo,hi=(np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds'));fk=endpoint_fk.EndpointFk(urdf)
    pre=load_cdr(case/('sections-'+pick)/'1-80.cdr');grasp=load_cdr(case/(pick+'.cdr'))
    goals=[hand_goal(pre),hand_goal(grasp)];out.mkdir()
    if higher:
        from fresh_outside_source import screen_observation
        from outside_face_grasp import outside_hand
        from panda_manipulation.geometry import pose_from_dict,rotate_vector,Vector3
        from panda_manipulation.shared_grasp_candidates import PALM_OFFSET_M
        from panda_manipulation.grasp_standoff import OFFSET_M
        from panda_manipulation.start_scene_admission import replay_readback
        target=pose_from_dict(info['observed_target'])
        hand=outside_hand(target,[0.,0.,PALM_OFFSET_M+OFFSET_M],60)
        back=rotate_vector(Vector3(0.,0.,-.08),hand.orientation)
        goals=[[*(getattr(p.position,k) for k in 'xyz'),*(getattr(p.orientation,k) for k in 'xyzw')]
               for p in (hand.translated(back.x,back.y,back.z),hand)]
        alt=screen_observation(replay_readback(read(source/'initial.json')),target,build,out/'geometry',
            dict(capture_sha256=witness['capture_sha256']),elevation=60,require_short_approach=True,balance=True)
        generated=out/'geometry/outside_60'
        selected=alt['cases']['60'].get('local_pair')
        if selected:
            pre=load_cdr(generated/('sections-'+selected[0])/'1-80.cdr')
            grasp=load_cdr(generated/(selected[0]+'.cdr'))
    fixed=None
    if vertical:
        goals[0]=list(goals[1]);goals[0][2]+=.08
        pre.waypoints=deepcopy(grasp.waypoints);pre.waypoints[0].position.z+=.08
        fixed={k:arm(load_cdr(case/(k+'.cdr'))) for k in info['cases']['45']['pick']['passed']}
    pairs,count=rank(fk,ik,goals,lo,hi,fixed)
    require(pairs,'no valid FK pair')
    eligible=[p for p in pairs if p['chord_rad']<=.5]
    report=dict(source_sha256=witness['capture_sha256'],limit_rad=.5,wrist_query_pairs=count,ik_pairs=len(pairs),
                below_necessary_bound=len(eligible),shortest_chord_rad=pairs[0]['chord_rad'],checks=[],
                elevation=60 if higher else 45,approach_direction='base_vertical' if vertical else 'hand_axis',
                physical_trials_added=0,commands=0,qualification=False)
    if higher:report.update(local_pair=selected,geometry_sha256=digest(out/'geometry/result.json'))
    if (eligible and not higher) or (higher and selected):
        # One representative per wrist bin; the eight-query cap is independent of solver outcomes.
        seen=set();choices=[]
        for pair in eligible:
            key=(pair['grid'],*pair['slots'])
            if key in seen:continue
            seen.add(key);choices.append(pair)
            if len(choices)==8:break
        if higher:
            choices=[dict(grid=None,slots=selected,chord_rad=dist(arm(pre),arm(grasp)),pre=arm(pre).tolist())]
        scene=deserialize_message((case/'scene-1.cdr').read_bytes(),PlanningScene);source_scope=scene_snapshot(scene)
        obj,=[c for c in scene.world.collision_objects if c.id=='target_cube']
        result=read(source/'result.json');final=result['execution']['final']['positions']
        binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
        os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
        def compare(call):
            for i,c in enumerate(choices):
                req=deepcopy(pre);req.mode=1;req.phase=req.source_phase='READY_WORLD';req.payload=deepcopy(obj)
                arm(req,c['pre']);js=req.start_state.joint_state
                for n in ('panda_finger_joint1','panda_finger_joint2'):js.position[js.name.index(n)]=final[n]
                req.max_step=.001;req.acceleration_scaling=req.velocity_scaling=.15
                # The private interpolator takes a bounded waypoint list and samples at max_step.
                req.waypoints=deepcopy(grasp.waypoints)
                a=call(req,f'case_{i}',prediction='ik');errors=prediction_response_errors(req,a,source_scope)
                require(scene_snapshot(a.source_scope)==source_scope,'wrong source')
                row=dict(grid=c['grid'],slots=c['slots'],chord_rad=c['chord_rad'],valid=a.valid,reason=a.reason,fraction=a.fraction,
                         accepted=False)
                if a.valid and not errors and a.fraction==1.:
                    m=metrics(a.trajectory);row.update(length_rad=m['length_rad'],accepted=m['length_rad']<=.5)
                    if row['accepted'] and vertical:
                        from audit_closure_sweep import grade
                        from check_corrected_contact import checker
                        from check_standoff import save_request
                        review=out/f'endpoint_{i}';review.mkdir();(review/'scene-1.cdr').write_bytes((case/'scene-1.cdr').read_bytes())
                        sample=deepcopy(grasp);arm(sample,a.trajectory.joint_trajectory.points[-1].positions)
                        save_request(review,'0',sample)
                        binary_checker=ROOT/'artifacts/runs/transfer_spline_offline_build_20261115/check_loaded_endpoint'
                        require(digest(binary_checker)==ctrl['checker_sha256'],'closure checker differs')
                        receipt=grade(checker(binary_checker,(root/'matched_params.yaml').resolve(),review,['0 1'],'--closure-sweep','closure'))
                        row.update(closure_passed=receipt['passed'],closure_reasons=receipt['reasons'],accepted=receipt['passed'])
                        rr=RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD',
                            command_clearance_policy='phase_world_clearance_v1',trajectory=a.trajectory)
                        rt=call(rr,f'retime_{i}',retime=True,allow_no_scene=True)
                        err=response_timing_errors(rr,rt)
                        row.update(retime_errors=err,minimum_m=rt.minimum_world_clearance_m,
                                   retimed_samples=rt.validated_samples)
                        if not err:
                            require(scene_snapshot(rt.source_scope)==source_scope and rt.clearance_samples==rt.validated_samples
                                    and rt.command_clearance_policy==rr.command_clearance_policy,'unbound retiming')
                            row['retimed_length_rad']=metrics(rt.trajectory)['length_rad']
                        row['accepted']=bool(row['accepted'] and not err and row['minimum_m']>=.005 and row['retimed_length_rad']<=.5)
                report['checks'].append(row)
        replay(out,binary,root/'matched_params.yaml',scene,None,None,projection_probe=compare)
    atomic(out/'result.json',report);print(report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','build','out'):p.add_argument(name,type=Path)
    g=p.add_mutually_exclusive_group()
    g.add_argument('--higher-elevation',action='store_true',help='test 60-degree geometry at both fixed object poses')
    g.add_argument('--vertical-approach',action='store_true',help='keep the 45-degree hand at both ends and translate the open hand vertically')
    a=p.parse_args();run(*(v.resolve() for v in (a.source,a.build,a.out)),higher=a.higher_elevation,vertical=a.vertical_approach)
