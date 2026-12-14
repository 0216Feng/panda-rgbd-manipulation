"""Replay a refused TOTG transfer and test curve equivalence, never replacing the trial verdict."""
import argparse
from pathlib import Path
import subprocess
from types import SimpleNamespace
import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix
from moveit_msgs.msg import RobotTrajectory
from rclpy.serialization import serialize_message,deserialize_message
from panda_manipulation.outside_route import Model,path_hash
from panda_manipulation.outside_connection import section,time_section
from panda_manipulation.outside_time_law import shape_bound
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.resumable_experiment import atomic
from replay_certified_carry_pair import ROOT,model_parameters,require
from check_standoff import read,digest


def replay(trial,out,*,screen_half_rate=False):
    require(not out.exists() and out.is_relative_to(ROOT/'artifacts/runs'),'fresh local output required')
    result=read(trial/'result.json');t=result['pipeline_result'];a=t['arm_timing_events'][-1]
    ev=t['private_prediction_events'];check=ev[a['outside_final_check']['private_prediction_sequence']-1]
    step,=t['outside_live_events'];e=ev[step['private_prediction_sequence']-1]
    require(result['final_state']=='FAILED' and not a['controller_commanded'] and
            check['errors']==['transfer spline requires stationary boundaries'] and not e['errors'] and
            check['source_expected']==e['source_expected'] and e['phase']==check['phase']=='ATTACHED_TRANSFER',
            'not the captured uncommanded stationary-boundary refusal')
    params=model_parameters(t['start_scene_admission'],{'finger_contact_profile':'stock'})
    node=SimpleNamespace(get_parameter=lambda _:SimpleNamespace(value=params['robot_description']),
                         start_scene_admission=t['start_scene_admission'],outside_release_midpoints=True)
    m=Model(node);w,=e['request']['waypoints'];p=w['position'];o=w['orientation']
    goal=np.array([p[k] for k in 'xyz']+[o[k] for k in 'xyzw'])
    q=step['feedback']['positions'][:7];end_wrist=e['outside_reference']['last'][6]
    sec=section(m.fk,q,goal,end_wrist,m.lo,m.hi,calibrated=True)
    (path,_,duration,length),=time_section(m.fk,sec,goal,m.limits,descent=False,single=True,calibrated=True)
    msg=RobotTrajectory(joint_trajectory=path)
    require(path_hash(path)==e['outside_reference']['returned_sha256'] and
            trajectory_digest(msg)==a['input_trajectory_sha256'],'original trajectory not reproduced')
    out.mkdir();source=out/'input.cdr';source.write_bytes(serialize_message(msg))
    settings=out/'model.yaml';settings.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    exe=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    proc=subprocess.run([str(exe),'--replay-transfer-timing',str(source),'--ros-args','--params-file',str(settings)],
                        capture_output=True,text=True,check=True,timeout=20)
    line,=[s for s in proc.stdout.splitlines() if s.startswith('RETIME_CDR ')]
    raw=bytes.fromhex(line.split()[1]);canon=deserialize_message(raw,RobotTrajectory)
    require(trajectory_digest(canon)==a['outside_canonical_sha256'] and
            path_hash(canon.joint_trajectory)==check['outside_reference']['fields_sha256'],'canonical timing hash differs')
    (out/'canonical.cdr').write_bytes(raw)
    starts=list(canon.joint_trajectory.points[0].velocities)
    require(starts==a['timing']['timing_raw_start_velocities'] and max(map(abs,starts))>1e-4 and
            max(map(abs,path.points[0].velocities))<=1e-4 and max(map(abs,path.points[-1].velocities))<=1e-8,
            'boundary derivatives differ')
    try:proof=shape_bound(canon,msg);refusal=None
    except ValueError as err:proof=None;refusal=str(err)
    summary=dict(input_hash=trajectory_digest(msg),canonical_hash=trajectory_digest(canon),source_sha256=digest(trial/'result.json'),
        canonical_start_rad_s=starts,proposal_start_rad_s=list(path.points[0].velocities),proposal_duration_s=duration,
        proposal_length_rad=length,equivalence=proof,refusal=refusal,scene_rechecked=False,commands=0,
        original_verdict=result['final_state'],qualification=False)
    if screen_half_rate:
        from panda_manipulation.outside_time_law import half_rate_boundary
        from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
        from run import endpoint_scene,serialize
        slower,proof=half_rate_boundary(canon,30.)
        (out/'scene-0.cdr').write_bytes(endpoint_scene(t['start_scene_admission'],check['source']))
        _,req=serialize(Query.Request,check['request'])
        for i,motion in enumerate([canon,slower]):
            (out/f'{i}.cdr').write_bytes(req)
            (out/f'{i}-spline.cdr').write_bytes(serialize_message(motion.joint_trajectory))
        schedule=out/'cases.txt';schedule.write_text('0 0\n1 0\n')
        run=subprocess.run([str(exe),str(out),str(schedule),'--outside-calibrated-transfer','--ros-args','--params-file',str(settings)],
                           check=True,capture_output=True,text=True,timeout=30)
        (out/'geometry.log').write_text(run.stdout+run.stderr)
        rows=[s for s in run.stdout.splitlines() if s.startswith('SPLINE ')]
        require(len(rows)==2 and rows[0]=='SPLINE 0 REFUSED transfer spline requires stationary boundaries','canonical refusal differs')
        label,case,kind,n,coll,gap,body,obstacle=rows[1].split()
        fkrow,=[s for s in run.stdout.splitlines() if s.startswith('CARRY_FK 1 ')]
        progress,=[s for s in run.stdout.splitlines() if s.startswith('OUTSIDE_PROGRESS 1 ')]
        residuals=list(map(float,fkrow.split()[2:]+progress.split()[2:]))
        require((label,case,kind)==('SPLINE','1','SAMPLED') and int(n)==2*proof['knots']-1 and int(coll)==0
                and float(gap)>=.005 and all(0<=v<=1e-5 for v in residuals),'half-rate geometry or coverage differs')
        summary['half_rate_replay']=dict(proof=proof,fields_sha256=trajectory_digest(slower),collision_samples=0,
            checked_samples=int(n),minimum_clearance_m=float(gap),closest_pair=[body,obstacle],residuals=residuals,
            scope='archived phase scene and request state; no live state or physical outcome')
    atomic(out/'result.json',summary);print(summary)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--screen-half-rate',action='store_true')
    a=p.parse_args();replay(a.trial.resolve(),a.out.resolve(),screen_half_rate=a.screen_half_rate)
