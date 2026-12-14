"""Finish one isolated Panda placement using this run's held and settled readbacks."""
from math import dist
import time
from types import SimpleNamespace

import numpy as np
import rclpy
from scipy.interpolate import CubicSpline
import yaml
from rclpy.serialization import serialize_message
from panda_manipulation.ik_consistency import ARM,source_position_domains
from panda_manipulation.placement_timing import rate_stage
from panda_manipulation.start_scene_admission import HOME
from panda_manipulation.shared_hand_execution import JOINTS
from audit_fresh_outside_chain import load_cdr
from check_bounded_connection import parse
from check_corrected_contact import checker
from check_measured_release import OPEN,object_models
from check_standoff import save_request
from execute_live_transit import scene,scene_authority
from execute_loaded_release import open_and_settle,placement,world_request
from execute_loaded_reorientation import hand_pose,deviation
from execute_loaded_retreat import guarded_clearance_motion,open_start_admission
from execute_home_hand import restore
from fused_lift_trial import current_acquisition
from gazebo_probe_lift import await_stopped
from generate_fused_placement import continuation
from inspect_endpoint_sensors import read,require,atomic,digest
from preview_fused_release import prepare


def checked_motion(root,probe,installed,observe,final,stage,binary,fk,args,budget):
    budget();req=load_cdr(root/'placement_commands/6.cdr')
    ref=final['object']['pose']
    sample,q,_,_,_=open_start_admission(root,probe,observe,ref,final['joints'],stage='prepare_'+stage,tolerance=.001)
    state=req.start_state;state.joint_state.position=[q[n] for n in state.joint_state.name]
    q0=np.array([q[n] for n in ARM]);at=np.array(fk.pose(q0));hand=hand_pose(fk,q0)
    current=world_request(req,state,hand,object_models(sample['pose'])['held'])
    params=yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']
    lim=params['robot_description_planning']['joint_limits']
    caps=np.array([[lim[n][k] for k in ('max_velocity','max_acceleration','max_jerk')] for n in ARM])*[.05,.05,1.]
    if stage=='retreat':
        domain=source_position_domains(params['robot_description'])
        t,qs=continuation(fk,at,np.array([0.,0.,.12]),q0,None,np.array(domain['lower_bounds']),np.array(domain['upper_bounds']),retreat=True)
    else:
        require(stage=='home','unknown supported motion')
        t,qs=[0.,1.],[q0,HOME[:7]]
    path,length=rate_stage(CubicSpline(t,qs,axis=0),0.,1.,caps)
    if stage=='retreat':
        require(dist(fk.pose(path.points[-1].positions)[:3],at[:3]+[0,0,.12])<=1e-5,'retreat misses goal')
    else:require(max(abs(x-y) for x,y in zip(path.points[-1].positions,HOME[:7],strict=True))<=.0005,'Home goal differs')
    dest=root/f'live_{stage}_preview';dest.mkdir();(dest/'scene-1.cdr').write_bytes(serialize_message(installed))
    save_request(dest,'0',current)
    p=dest/'0-spline.cdr';p.write_bytes(serialize_message(path))
    row=dict(submitted_points=len(path.points),spline_sha256=digest(p),duration_s=length,verified_world=sample)
    text=checker(binary,args.parameters,dest,['0 1'],'--release-spline','strict')
    parse(text,{'0':row});row['passed']=row['passed'] and row['sampled_clearance_m']>=.005
    atomic(dest/'result.json',row);require(row['passed'],'strict post-release '+stage+' clearance refused')
    budget();return dest


def finish(root,binary,node,probe,authority,fk,poses,receipts,last,result,budget,deadline):
    require(last['stage']==6 and last['reached'] and read(root/'plan.json')['finish_workcell'] and
            not (root/'result.json').exists(),'expected current held endpoint')
    def observe(floor):
        end=min(time.monotonic()+.6,deadline)
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
            ros=node.get_clock().now().nanoseconds;now=time.monotonic()
            if receipts.fault:raise ValueError('settling pose transport fault')
            if poses and poses[-1]['steady_s']>floor and current_acquisition(poses[-1],ros,now):
                return dict(poses[-1],received_monotonic_s=poses[-1]['steady_s'])
        raise ValueError('missing fresh settled object pose')
    initial=observe(time.monotonic());_,q=await_stopped(node,probe.latest);installed=scene(node)
    prior=next(r for r in poses if r['sequence']==last['endpoint_sequence'])
    require(scene_authority(installed)==authority and max(deviation(prior['pose'],initial['pose']))<=.001 and
            max(abs(q[n]-v) for n,v in last['final_joints'].items())<=.0005,'release source changed after descent')
    folder=root/'release_preflight';cfg=root/'generated/matched_params.yaml';budget()
    report=prepare(root,binary,folder,initial['pose'],q,digest(root/'physical_placement_6.json'),installed,rate=True,include_home=False)
    require(report['opening_passed'] and report['timings']['retreat']['passed'] and scene_authority(scene(node))==authority,
            'current-state opening or post-open retreat preflight refused')
    args=SimpleNamespace(checker=binary,parameters=cfg)
    def start(label):
        op=dict(sent=False,verified=False);result['suffix'][label]=op;budget();return op
    op=start('release')
    final=open_and_settle(root,probe,installed,observe,initial,q,folder/'live_release_check',folder/'result.json',
                          op=op,budget=budget,wall_deadline=deadline)
    require(final is not None and op['verified'],'part did not settle on the table with fingers clear')
    settled=final['object'];ref=settled['pose'];require(placement(ref)['settled_geometry_passed'],'object not upright at the target')
    for label in ('retreat','home'):
        op=start(label);timing=checked_motion(root,probe,installed,observe,final,label,binary,fk,args,budget)
        final=guarded_clearance_motion(root,probe,installed,observe,dict(final,object=settled),label,timing,op=op,budget=budget,wall_deadline=deadline)
        require(final and final['verified'] and op['verified'],'supported object or '+label+' endpoint failed')
    op=start('home_hand');ok=restore(root,probe,installed,observe,final,ref,fk,args,op=op,budget=budget,wall_deadline=deadline)
    require(ok,'canonical Home joints/fingers or settled object refused')
    result['complete_workcell']=dict(released=True,retreated=True,home_verified=True,compute_s=budget(),wall_s=time.monotonic()-(deadline-240.))
