"""Replay unsent nominal transfer RPCs with and without the optional clearance search."""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import re
import sys
import time
from xml.etree import ElementTree as ET
import yaml
import numpy as np
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.low_attitude_transfer import metrics,refusals
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.isolated_acceleration import configured_caps
from panda_manipulation.rest_to_rest_bound import minimum_duration, reach
from panda_manipulation.loaded_transfer_duration import MAXIMUM_DURATION_NS
from replay_certified_carry_pair import (ROOT,digest,read,require,verify_source,frozen_benchmark_files,model_parameters,
                                        replay,scene_snapshot)
sys.path.insert(0,str(Path(__file__).resolve().parent/'loaded_endpoint_replay'))
from loaded_endpoint_replay.run import endpoint_scene,serialize


def trace(text):
    lines=text.splitlines()
    def one(tag,subset):
        rows=[(i,l) for i,l in subset if tag in l]
        require(len(rows)==1,'ambiguous or missing '+tag)
        i,l=rows[0]
        stamp=re.search(r'\[(\d+)\.(\d{9})\]',l)
        require(stamp is not None,'ROS log clock missing')
        return i,int(stamp[1])*10**9+int(stamp[2]),l
    i,a,_=one('PANDA_PRIVATE_SPARSE_TRANSFER ',enumerate(lines))
    j,b,_=one('PANDA_PRIVATE_BOUNDED_JOINT ',enumerate(lines))
    require(j>i and b>=a,'invalid private planner event order')
    post=[(k,l) for k,l in enumerate(lines) if k>j and "Calling PlanningResponseAdapter 'DisplayMotionPath'" in l]
    row=dict(sparse_routing_to_search_return_s=(b-a)*1e-9)
    if post:
        _,c,_=one('DisplayMotionPath',post[:1])
        row['search_return_to_display_adapter_s']=(c-b)*1e-9
    groups=[json.loads(l.split('PANDA_PRIVATE_BOUNDED_CLEARANCE ',1)[1]) for l in lines if 'PANDA_PRIVATE_BOUNDED_CLEARANCE ' in l]
    portfolios=[json.loads(l.split('PANDA_PRIVATE_BOUNDED_PORTFOLIO ',1)[1]) for l in lines if 'PANDA_PRIVATE_BOUNDED_PORTFOLIO ' in l]
    require(len(groups)==len(portfolios)<=1,'ambiguous search counts')
    if groups:row.update(clearance=groups[0],portfolio=portfolios[0])
    return row


def minimum_time(request):
    js=request.start_state.joint_state;start=dict(zip(js.name,js.position,strict=True))
    goal,=request.motion_plan_request.goal_constraints
    require([j.joint_name for j in goal.joint_constraints]==ARM,'joint goal order differs')
    v,a,_=configured_caps().T
    return max(minimum_duration(start[j.joint_name], j.position, j.tolerance_below, j.tolerance_above, vi, ai)
               for j,vi,ai in zip(goal.joint_constraints,v,a,strict=True))


def contact_proposal(fk, urdf, geometry, target, seed, bounds):
    from check_clearance_guided_pick import mesh_samples, clearance_solve
    link='panda_link3'
    collision,=ET.fromstring(urdf).findall(f"link[@name='{link}']/collision")
    mesh=collision.find('geometry/mesh')
    require(mesh is not None and collision.find('origin') is None and 'scale' not in mesh.attrib
            and mesh.attrib['filename'].startswith('file:///') and geometry['frame_id']=='panda_link0',
            'unsupported frame or mesh transform')
    path=Path(mesh.attrib['filename'].removeprefix('file://'))
    block,=[b for b in geometry['boxes'] if b['id']=='obstacle_block']
    start=time.monotonic()
    result=clearance_solve(fk,target,seed,bounds,{link:mesh_samples(path)},
                           [(np.asarray(block['pose_xyz']),np.asarray(block['size'])/2)],True)
    return dict(**result,wall_s=time.monotonic()-start,mesh_sha256=digest(path),pair=[link,block['id']])


def run(root,out,lift_seed=False,fk_build=None,wrist_control=False,contact_control=False,native_server=None,source_server=None):
    require(not (wrist_control or contact_control) or fk_build is not None,'collision control requires the bounded FK model')
    require(not out.exists() and root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(ROOT/'artifacts/runs'),'fresh local output required')
    pair=read(root/'summary.json');require(not pair['qualification'],'development pair required')
    out.mkdir()
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(key,None)
    report=dict(physical_trials_added=0,qualification=False,cases={})
    for row in pair['cases']:
        name=row['case'];folder=root/name/'ranked';cfg=read(folder/'experiment_config.json')
        require(digest(folder/'result.json')==row['result_sha256'],'capture changed')
        t=read(folder/'result.json')['pipeline_result'];entry=t['private_prediction_events'][-1]
        require(t['final_state']=='FAILED' and t['failure_reason']=='private prediction source RPC: service response timed out'
                and not t['gripper_command_history'] and entry['errors']==['service response timed out']
                and entry['service']=='/evaluate_low_attitude_transfer' and entry['source_phase']=='APPROACH_WORLD'
                and entry['phase']=='ATTACHED_TRANSFER' and cfg['private_bounded_joint_clearance_screen'] is True,'wrong timeout scope')
        verify_source(read(folder/'source_manifest.json'),cfg,cfg['source_commit'],required_files=frozen_benchmark_files(cfg['source_commit']))
        admission=t['start_scene_admission'];require(admission['world_sha256']==digest(folder/'world.sdf'),'world differs')
        scene=deserialize_message(endpoint_scene(admission,entry['source_expected']),PlanningScene)
        require(scene_snapshot(scene)==entry['source_expected'],'source ownership differs')
        req,raw=serialize(Query.Request,deepcopy(entry['request']))
        binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
        if source_server:
            require(source_server.resolve().is_relative_to(ROOT/'artifacts/runs'),'expected a private archived source binary')
            binary=source_server.resolve()
        require(digest(binary)==cfg['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],'binary differs')
        if native_server:
            require(native_server.resolve().is_relative_to(ROOT/'artifacts/runs') and native_server.is_file(),
                    'use a separate diagnostic build')
            report['original_server_sha256']=digest(binary)
            binary=native_server.resolve()
            report['candidate_server_sha256']=digest(binary)
        case=out/name;case.mkdir();(case/'query.cdr').write_bytes(raw)
        result=dict(capture_sha256=row['result_sha256'],query_sequence=entry['sequence'],original_log=trace((folder/'trial_001.log').read_text()),modes={})
        report['cases'][name]=result
        for key,enabled in ([('native_reachable_ik',True)] if native_server else [('reachable_seed_clearance',True)] if fk_build else [('lift_seed_clearance',True)] if lift_seed else [('observed_clearance',True),('ordinary_bounded',False)]):
            dest=case/key;dest.mkdir()
            params=model_parameters(admission,cfg)
            params.update(private_sparse_transfer_response=True,private_bounded_joint_search=True,private_bounded_joint_clearance_screen=enabled)
            file=dest/'params.yaml';file.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
            def predict(call):
                meta=dict(original_rest_to_rest_lower_s=minimum_time(req))
                if lift_seed or fk_build or native_server:
                    ik_event=t['private_prediction_events'][entry['sequence']-2]
                    require(ik_event['sequence']==entry['sequence']-1 and ik_event['mode']==0 and
                            ik_event['phase']=='ATTACHED_DESCENT' and ik_event['source_expected']==entry['source_expected']
                            and ik_event['fraction']==1. and not ik_event['errors'],'missing original neutral IK')
                    ik,_=serialize(Query.Request,deepcopy(ik_event['request']))
                    js=req.start_state.joint_state;values=dict(zip(js.name,js.position,strict=True))
                    before=list(ik.start_state.joint_state.position)
                    ik.start_state.joint_state.position=[values[n] for n in ik.start_state.joint_state.name]
                    if fk_build:
                        from loaded_endpoint_replay.run import solve
                        from panda_manipulation.ik_consistency import source_position_domains
                        sys.path.insert(0,str(fk_build.resolve()))
                        import endpoint_fk
                        urdf=params['robot_description']
                        require(ik.header.frame_id=='panda_link0' and len(ik.waypoints)==1,
                                'FK seed requires a single base-frame hand goal')
                        goalpose=ik.waypoints[0]
                        target=[*(getattr(goalpose.position,k) for k in 'xyz'),*(getattr(goalpose.orientation,k) for k in 'xyzw')]
                        q=np.array([values[n] for n in ARM]);domain=source_position_domains(urdf)
                        horizon=MAXIMUM_DURATION_NS/1e9
                        radii=np.array([reach(horizon,v,a) for v,a,_ in configured_caps()])
                        started=time.monotonic()
                        fk=endpoint_fk.EndpointFk(urdf)
                        low,high=np.maximum(domain['lower_bounds'],q-radii),np.minimum(domain['upper_bounds'],q+radii)
                        proposal=solve(fk,target,q,low,high)
                        meta.update(proposal=proposal,fk_sha256=digest(Path(endpoint_fk.__file__)),
                                    proposal_wall_s=time.monotonic()-started)
                        if not proposal['kinematic']:
                            return dict(**meta,transfer_sent=False,reason='no bounded FK seed')
                        proposed=dict(zip(ARM,proposal['joints'],strict=True))
                        ik.start_state.joint_state.position=[proposed.get(n,values[n]) for n in ik.start_state.joint_state.name]
                    require(ik.payload==req.payload and before!=list(ik.start_state.joint_state.position),
                            'source seed or payload did not match contrast')
                    ik_reply=call(ik,'ik_from_lift',prediction='reachable_ik' if native_server else 'ik',allow_no_scene=True)
                    if native_server and ik_reply.valid:
                        require(ik_reply.reason=='bounded pre-place IK validated; not executed','wrong IK route')
                    if (wrist_control or contact_control) and not ik_reply.valid and ik_reply.reason=='predicted start is in collision':
                        meta['first_ik_reason']=ik_reply.reason
                        if contact_control:
                            alternate=contact_proposal(fk,urdf,admission['expected_geometry'],target,
                                                       np.asarray(proposal['joints']),(low,high))
                        else:
                            alternate=solve(fk,target,q,low,high,fixed_wrist=float(q[6]))
                        label='contact_guided' if contact_control else 'held_wrist'
                        meta[label+'_proposal']=alternate
                        if alternate['kinematic']:
                            proposed=dict(zip(ARM,alternate['joints'],strict=True))
                            ik.start_state.joint_state.position=[proposed.get(n,values[n]) for n in ik.start_state.joint_state.name]
                            ik_reply=call(ik,'ik_'+label,prediction='ik',allow_no_scene=True)
                    meta.update(ik_valid=ik_reply.valid,ik_reason=ik_reply.reason)
                    if not ik_reply.valid:return dict(**meta,transfer_sent=False)
                    require(ik_reply.fraction==1. and scene_snapshot(ik_reply.source_scope)==entry['source_expected'],'IK scope differs')
                    joint=ik_reply.solution.joint_state;answer=dict(zip(joint.name,joint.position,strict=True))
                    for finger in ('panda_finger_joint1','panda_finger_joint2'):
                        require(answer[finger]==values[finger],'IK changed the loaded fingers')
                    for j in req.motion_plan_request.goal_constraints[0].joint_constraints:j.position=answer[j.joint_name]
                    meta.update(lift_seed_rest_to_rest_lower_s=minimum_time(req),new_arm_goal=[answer[n] for n in ARM])
                    if (fk_build or native_server) and minimum_time(req)>MAXIMUM_DURATION_NS/1e9:
                        return dict(**meta,transfer_sent=False,reason='validated IK exceeds transfer duration lower bound')
                start=time.monotonic()
                ans=call(req,'nominal',prediction=True,allow_no_scene=True)
                elapsed=time.monotonic()-start
                # Includes the read-only harness' CDR recording, not a simulated live timer.
                obs=dict(**meta,transfer_sent=True,valid=ans.valid,reason=ans.reason,server_wall_s=ans.wall_time_s,observer_wall_s=elapsed,
                         source_wall_s=ans.source_acquisition_wall_s,planning_budget_s=ans.planning_budget_s)
                if ans.valid:
                    require(scene_snapshot(ans.source_scope)==entry['source_expected'] and ans.fraction==1.,'unbound plan')
                    timing=metrics(ans.trajectory);obs.update(timing=timing,path_refusals=refusals(timing))
                return obs
            obs=replay(dest,binary,file,scene,None,None,projection_probe=predict)
            if native_server:
                obs['native_seed_observations']=[s.split('PANDA_REACHABLE_PRE_PLACE ',1)[1]
                    for s in (dest/'server.log').read_text().splitlines() if 'PANDA_REACHABLE_PRE_PLACE ' in s]
            if obs.get('transfer_sent',False):
                obs['log']=trace((dest/'server.log').read_text())
                require(('clearance' in obs['log'])==enabled,'actual search scope differs')
            result['modes'][key]=obs
            print(name,key,obs,flush=True)
    atomic(out/'result.json',report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    g=p.add_mutually_exclusive_group()
    g.add_argument('--lift-seed',action='store_true',help='seed the nominal pre-place IK from lift')
    g.add_argument('--bounded-fk-build',type=Path,help='derive one time-bounded kinematic seed and independently recheck in MoveIt')
    g.add_argument('--native-server',type=Path,help='use a separate build serving contact-aware pre-place IK from the lift state')
    p.add_argument('--source-server',type=Path,help='verify archived source binary by its original digest after rebuilding the installed server')
    control=p.add_mutually_exclusive_group()
    control.add_argument('--held-wrist-control',action='store_true',help='on seed collision only, try one bounded solution preserving lift joint 7')
    control.add_argument('--contact-control',action='store_true',help='on seed collision only, use the audited link3/barrier pair for one geometric correction')
    a=p.parse_args();run(a.root.resolve(),a.output.resolve(),a.lift_seed,a.bounded_fk_build,a.held_wrist_control,a.contact_control,a.native_server,a.source_server)
