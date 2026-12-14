"""Verify the saved projection outcomes and sampled-spline responses, without replanning."""
import argparse
from pathlib import Path
import subprocess
import sys

from moveit_msgs.msg import RobotTrajectory
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rclpy.serialization import deserialize_message
from panda_manipulation import calibrated_suffix
from panda_manipulation.transfer_spline_projection import MAX_WALL_S
from panda_manipulation.transfer_spline_guard import response_evidence
from panda_manipulation.resumable_experiment import atomic
from replay_certified_carry_pair import ROOT,digest,read,require,trajectory_digest


def audit(capture,probe):
    task=read(capture/'result.json')['pipeline_result'];prior=task['calibrated_suffix_audit']
    result=read(probe/'result.json')
    require(digest(capture/'result.json')==result['source_capture_sha256'] and result['qualification'] is False
            and result['physical_trials_added']==0 and calibrated_suffix.verified(prior,task['private_prediction_events']),
            'historical complete suffix or source capture differs')
    records=[]
    for row in result['attempts']:
        if 'projection' not in row:continue
        i=row['attempt']-1;blob=(probe/f'solver-{i}.cdr').read_bytes()
        reference=deserialize_message(blob,RobotTrajectory)
        require(trajectory_digest(reference)==row['retimed_sha256'],'solver input changed')
        outcome=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
                               input=blob,capture_output=True,timeout=MAX_WALL_S)
        rec=dict(attempt=i+1,cdr_sha256=digest(probe/f'solver-{i}.cdr'),guard_verified=False)
        if outcome.returncode:
            reason='transfer spline worker refused: '+outcome.stderr.decode().splitlines()[-1]
            require(not outcome.stdout and row['projection']==reason,'solver refusal changed')
            rec['refusal']=reason
        else:
            projected=deserialize_message(outcome.stdout,RobotTrajectory)
            require(not row['projection'].startswith('transfer spline worker refused:'),'refusal disappeared')
            require(reference.joint_trajectory.joint_names==projected.joint_trajectory.joint_names and
                    all(p.positions==q.positions for p,q in zip(reference.joint_trajectory.points,
                        projected.joint_trajectory.points,strict=True)),'changed joint waypoints')
            rec['command_sha256']=trajectory_digest(projected)
            if 'guard' in row:
                req=deserialize_message((probe/f'guard-{i}_request.cdr').read_bytes(),RetimeArmTrajectory.Request)
                ans=deserialize_message((probe/f'guard-{i}_response.cdr').read_bytes(),RetimeArmTrajectory.Response)
                require(trajectory_digest(req.trajectory)==rec['command_sha256'] and
                        response_evidence(req,ans,prior['confirmed_anchor']['source_expected'])==row['guard'],
                        'independent spline request/response differs')
                delta=max(abs(x-y) for x,y in zip(projected.joint_trajectory.points[-1].positions,
                                                  prior['transfer_endpoint'],strict=True))
                require(delta==row['historical_suffix_entry_delta_rad'],'endpoint difference changed')
                rec.update(guard_verified=True,nominal_handoff_delta_rad=delta)
        records.append(rec)
    return dict(probe_result_sha256=digest(probe/'result.json'),rows=records,physical_trials_added=0,
                qualification=False,live_start_verified=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('capture','probe','output'):p.add_argument('--'+key,type=Path,required=True)
    args=p.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT/'artifacts/runs'):
        p.error('fresh local output required')
    result=audit(args.capture,args.probe)
    atomic(args.output,result);print(result)
