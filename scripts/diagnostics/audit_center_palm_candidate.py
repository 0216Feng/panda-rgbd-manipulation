"""Bind the prospective geometry, the failed live task, and its nominal connected-route replay."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory
from panda_manipulation.admission_model import verify_terminal
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.outside_grasp import branch_queue,CLEAR_PALM
from panda_manipulation.admission_model import installed_descriptions
from panda_manipulation.start_scene_admission import replay_readback


def read(path):return json.loads(path.read_text())
def digest(data):return sha256(data).hexdigest()
def require(ok,msg):
    if not ok:raise ValueError(msg)


def audit(run,geometry,connected,peer):
    path=run/'python/result.json';r=read(path);t=r['pipeline_result'];snapshot=load_snapshot(run/'source/snapshot.json')
    require(r['final_state']==t['final_state']=='FAILED' and r['strict_shutdown_verified'] and
            t['model_palm_clearance'] and t['controlled_target_snapshot']==snapshot and
            not t['arm_action_deadline_events'] and not t['gripper_command_history'],'live task identity differs')
    require(verify_terminal(t,run/'python/world.sdf','stock')==r['fk_replay'],'initial FK differs')
    a=replay_readback(t['start_scene_admission'])
    _,receipt=branch_queue(t['shared_grasp_contract'],a,installed_descriptions('stock')[0],center_stock=True,clear_palm=True)
    require(json.loads(json.dumps(receipt))==t['outside_branch_receipt'],'geometry proposal inventory differs')
    g=read(geometry/'audit.json');c=read(connected/'result.json');old=read(peer/'result.json')
    require(peer.resolve()!=connected.resolve() and g['geometry_policy']==CLEAR_PALM and g['model_sha256']==a['robot_description_sha256'] and
            g['palm_support']==receipt['palm_clearance'] and g['actions']==0 and
            c['source_sha256']==digest(path.read_bytes())==old['source_sha256'] and c['snapshot_id']==snapshot['snapshot_id']
            and c['commands']==0 and not c['qualification'],'offline model or task mismatch')
    keys=[k for k,v in c['cases'].items() if v['passed']]
    require(len(keys)==1 and [k for k,v in old['cases'].items() if v['passed']]==keys,'connected branch verdict differs')
    k=keys[0];case=c['cases'][k];names=[f'transfer_{i}' for i in range(1,5)]+[f'descent_{i}' for i in range(1,7)]
    require([s['stage'] for s in case['stages']]==names and case['open_gap_m']>=.005 and case['transfer_duration_s']<=30.
            and case['transfer_length_rad']<=4.5,'incomplete transfer and descent')
    last=None;different=0
    for i,s in enumerate(case['stages']):
        raw,original=[(v/k/f'{i}-spline.cdr').read_bytes() for v in (connected,peer)]
        msg,ref=(deserialize_message(v,JointTrajectory) for v in (raw,original))
        data=message_to_ordereddict(msg);different+=raw!=original
        require(data==message_to_ordereddict(ref) and s['path_sha256']==digest(raw) and
                s['fields_sha256']==digest(json.dumps(data,sort_keys=True,separators=(',',':'),allow_nan=False).encode()) and
                len(msg.points)==s['knots'] and s['passed'] and s['samples']==2*len(msg.points)-1 and
                s['collisions']==0 and s['clearance_m']>=.005 and
                max(*s['fk_errors'],s['backtrack_m'],s['segment_error_m'],s['endpoint_error_m'])<=1e-5 and
                (i<4 or s['duration_s']<=15 and s['length_rad']<=.5),'independent timed stage readback differs')
        if last is not None:require(max(abs(x-y) for x,y in zip(last,msg.points[0].positions,strict=True))<=1e-8,'stage joint discontinuity')
        last=msg.points[-1].positions
    return dict(source_commit=snapshot['body']['source_commit'],snapshot_id=snapshot['snapshot_id'],world_sha256=a['world_sha256'],
        raw_task_sha256=digest(path.read_bytes()),model_sha256=a['robot_description_sha256'],live_task=t['final_state'],
        reason=t['failure_reason'],refusals=[dict(candidate=v['candidate_id'],reason=v['reason'])
            for v in t['grasp_candidate_prevalidation_results']],computation_s=t['computation_budget']['consumed_s'],
        clean_exit=r['strict_shutdown_verified'],controller_commands=0,qualified=False,semantic_replay_stages=len(names),
        raw_replay_buffers_differ=different,connected_branch=k)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('run','geometry','connected','peer','out'):p.add_argument(key,type=Path)
    a=p.parse_args();report=audit(a.run,a.geometry,a.connected,a.peer)
    with a.out.open('x') as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print(report['live_task'],report['semantic_replay_stages'],report['connected_branch'])
