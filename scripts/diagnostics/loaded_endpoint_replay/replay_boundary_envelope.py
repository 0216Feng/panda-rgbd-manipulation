"""Compare the refused dyadic command with one derivative-bounded proposal on the captured scene."""
import argparse
from pathlib import Path
import subprocess
import yaml
from ament_index_python.packages import get_package_prefix
from moveit_msgs.msg import RobotTrajectory
from rclpy.serialization import deserialize_message,serialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.outside_time_law import bounded_boundary,half_rate_boundary
from panda_manipulation.outside_route import joint_limits,path_hash
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.resumable_experiment import atomic
from replay_certified_carry_pair import ROOT,model_parameters,require
from run import endpoint_scene,serialize
from check_standoff import read,digest


def replay(trial,out):
    require(out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),'new local output required')
    r=read(trial/'result.json');t=r['pipeline_result'];a=t['arm_timing_events'][-1];original=a['outside_half_rate']
    events=t['private_prediction_events'];e=events[a['outside_final_check']['private_prediction_sequence']-1]
    reason,=e['errors']
    require(r['final_state']=='FAILED' and not a['controller_commanded'] and reason.startswith('transfer spline jerk bound not proved')
            and e['source_acquisition_report']['failure_stage']=='path_validation' and e['phase']==e['source_phase']=='ATTACHED_TRANSFER',
            'expected held, uncommanded transfer jerk refusal')
    msgs=[]
    for label in ('canonical','half'):
        receipt=original[label];file=trial/'outside_timing'/receipt['file']
        msg=deserialize_message(file.read_bytes(),RobotTrajectory)
        require(digest(file)==receipt['raw_sha256'] and trajectory_digest(msg)==receipt['fields_sha256'],'timing sidecar identity differs')
        msgs.append(msg)
    prior=events[original['original_check']['private_prediction_sequence']-1]
    left=30.-sum(v['outside_final_duration_s'] for v in t['arm_timing_events'] if v['controller_commanded'] and
                 v['step'].startswith('cartesian_pre_place_transfer_stage_'))
    half,old=half_rate_boundary(msgs[0],left)
    require(half==msgs[1] and all(original[k]==v for k,v in old.items()) and
            path_hash(half.joint_trajectory)==e['outside_reference']['fields_sha256'] and
            path_hash(msgs[0].joint_trajectory)==prior['outside_reference']['fields_sha256'],'refused commands or budget differ')
    final,proof=bounded_boundary(msgs[0],joint_limits()*[.03,.02,1.],left)
    out.mkdir();params=model_parameters(t['start_scene_admission'],{'finger_contact_profile':'stock'})
    settings=out/'model.yaml';settings.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    (out/'scene-0.cdr').write_bytes(endpoint_scene(t['start_scene_admission'],e['source']))
    _,req=serialize(Query.Request,e['request'])
    for i,m in enumerate([half,final]):
        (out/f'{i}.cdr').write_bytes(req);(out/f'{i}-spline.cdr').write_bytes(serialize_message(m.joint_trajectory))
    schedule=out/'cases.txt';schedule.write_text('0 0\n1 0\n')
    exe=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    proc=subprocess.run([str(exe),str(out),str(schedule),'--outside-calibrated-transfer','--ros-args','--params-file',str(settings)],
                        capture_output=True,text=True,check=True,timeout=30)
    (out/'geometry.log').write_text(proc.stdout+proc.stderr)
    rows=[s for s in proc.stdout.splitlines() if s.startswith('SPLINE ')]
    require(len(rows)==2 and rows[0]=='SPLINE 0 REFUSED '+reason,'old dynamics refusal differs')
    _,case,kind,n,coll,gap,body,obj=rows[1].split()
    residuals=[float(v) for line in proc.stdout.splitlines() if line.startswith(('CARRY_FK 1 ','OUTSIDE_PROGRESS 1 ')) for v in line.split()[2:]]
    require((case,kind)==('1','SAMPLED') and int(n)==2*proof['knots']-1 and int(coll)==0 and float(gap)>=.005 and
            len(residuals)==6 and all(0<=v<=1e-5 for v in residuals),'final command coverage or FK differs')
    data=dict(original_task_sha256=digest(trial/'result.json'),prior_reason=reason,stage=a['step'],proof=proof,
        final_hash=trajectory_digest(final),checked_samples=int(n),minimum_m=float(gap),closest_pair=[body,obj],
        geometry_residuals=residuals,collision_samples=0,remaining_s=left,original_state='FAILED',commands=0,qualification=False)
    atomic(out/'result.json',data);print(proof['final_ns'],n,gap,proof['final_ratios'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();replay(a.trial.resolve(),a.out.resolve())
