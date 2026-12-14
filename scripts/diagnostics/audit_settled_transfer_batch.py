"""Cross-check physical qualification slots and the actual transfer command policies."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from panda_manipulation import settled_obstacle_qualification as protocol
from panda_manipulation.resumable_experiment import atomic


def read(p):return json.loads(p.read_text())


def audit(root):
    report=read(root/'independent_replay.json');proof=read(root/'previous_curve.json')
    if report['state']!='COMPLETED' or len(report['tasks'])!=6 or report['source_passes']!=3:
        raise ValueError('missing completed cohort')
    entries=[]
    for slot in report['tasks']:
        b=slot['slot'].rsplit('.',1)[-1];folder=root/'tasks'/slot['slot']/'attempt_001'
        path=folder/'result.json';r=read(path);cfg=read(folder/'experiment_config.json')
        t=r['native_result' if b=='native' else 'pipeline_result']
        if (sha256(path.read_bytes()).hexdigest()!=slot['result_sha256'] or cfg['source_commit']!=report['source_commit']
                or not slot['integrity_verified'] or slot['passed']!=(r['final_state']=='SUCCESS')
                or protocol.capture_errors(b,cfg,t,directory=folder)):
            raise ValueError('raw identity, profile or verdict differs: '+slot['slot'])
        row=dict(slot=slot['slot'],physical_pass=slot['passed'],snapshot_id=t['controlled_target_snapshot']['snapshot_id'],
                 result_sha256=slot['result_sha256'])
        if b=='python':
            row.update(handoffs=len(t['outside_handoffs']),handoffs_with_moving_sample=sum(bool(e['moving']) for e in t['outside_handoffs']),
                       half_rate_dispatched=[dict(stage=a['step'],start_rad_s=a['outside_half_rate']['final_entry_rad_s'],
                       duration_s=a['outside_final_duration_s'],hash=a['execution_trajectory_sha256']) for a in t['arm_timing_events']
                       if a.get('controller_commanded') and 'outside_half_rate' in a])
        entries.append(row)
    if proof['original_task_sha256'] not in [v['result_sha256'] for v in entries if not v['physical_pass']]:
        raise ValueError('unbound failed handoff')
    return dict(source_commit=report['source_commit'],plan_id=report['plan_id'],tasks=entries,
                six_of_six=report['six_of_six'],qualified_for_full_matrix=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();atomic(a.out,audit(a.root));print(a.out)
