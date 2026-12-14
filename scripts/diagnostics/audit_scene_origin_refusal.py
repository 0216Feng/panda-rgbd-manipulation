"""Replay a fail-closed handoff, preserving all independent full-scene observations."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import numpy as np
from panda_manipulation.outside_handoff import replay_handoffs
from panda_manipulation.resumable_experiment import atomic


def read(p):return json.loads(p.read_text())


def audit(root):
    q=read(root/'independent_replay.json')
    slot,=[v for v in q['tasks'] if not v['passed']]
    base=root/'tasks'/slot['slot']/'attempt_001';path=base/'result.json';result=read(path)
    if (q['state']!='COMPLETED' or len(q['tasks'])!=6 or not slot['integrity_verified'] or q['six_of_six'] or
            sha256(path.read_bytes()).hexdigest()!=slot['result_sha256'] or result['final_state']!='FAILED'):
        raise ValueError('qualification evidence differs')
    t=result['pipeline_result'];replay_handoffs(t);event=t['outside_handoffs'][-1]
    if event['status']!='REFUSED' or event['step'] in {v['step'] for v in t['arm_timing_events'] if v['controller_commanded']}:
        raise ValueError('expected an uncommanded handoff refusal')
    rows=[];states=[]
    for r in event['scene_reads']:
        if r['status']!='DISAGREED':raise ValueError('expected completed, mismatched reads only')
        q_scene=np.array(r['observed']['positions']);states.append(q_scene)
        after=r['after'];delta=np.abs(q_scene-after['positions']);worst=int(np.argmax(delta[:7]))
        rows.append(dict(sequence=r['sequence'],requested_ms=(r['sent']-event['started'])*1000,
            checked_ms=(r['checked']-event['started'])*1000,scene_stamp_ns=r['observed']['stamp_ns'],
            feedback_stamp_ns=after['stamp_ns'],feedback_age_s=after['header_age_s'],
            max_arm_delta_rad=float(delta[worst]),worst_joint=r['observed']['names'][worst],
            max_finger_delta_m=float(max(delta[7:])),max_measured_arm_speed_rad_s=max(map(abs,after['velocities'][:7]))))
    if not rows or any(a['feedback_stamp_ns']>=b['feedback_stamp_ns'] for a,b in zip(rows,rows[1:])):
        raise ValueError('no advancing feedback evidence')
    return dict(commit=q['source_commit'],result_sha256=slot['result_sha256'],step=event['step'],
        elapsed_s=event['elapsed_s'],reads=rows,scene_positions_identical=all(np.array_equal(states[0],v) for v in states),
        service_name=event['scene_endpoint'],admission_rpc_identity_verified=t['start_scene_admission']['source_rpc_identity_verified'],
        joint_publisher=t['start_scene_admission']['joint_publisher']['node_name'],controller_commands_in_failed_stage=0,
        reason=t['failure_reason'],qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('out',type=Path)
    args=p.parse_args();atomic(args.out,audit(args.root));print(args.out)
