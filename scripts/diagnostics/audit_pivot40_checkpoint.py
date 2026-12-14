"""Reconcile the offline pivot screen, paired development tasks and separately halted qualification."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from audit_native_outside_run import pair
from audit_online_connected_tasks import audit as python_replay
from panda_manipulation.resumable_experiment import atomic


def read(p):return json.loads(p.read_text())
def require(condition,msg):
    if not condition:raise ValueError(msg)


def audit(root):
    evidence={}
    for kind,face,grid in [('square','270','square_face_calibration_screen_43973d56'),('pitch','0','pitch_calibration_screen_43973d56')]:
        path=root/f'{kind}_face_motion_screen_43973d56' if kind=='square' else root/'pitch_motion_screen_43973d56'
        raw=read(path/'result.json');rows={}
        for k,cases in raw['cases'].items():
            for yaw,c in cases.items():
                source=root/grid/f'{k}_{yaw}'/'result.json'
                require(sha256(source.read_bytes()).hexdigest()==c['grid_sha256'] and read(source)['admitted']==c['endpoints'],'endpoint identity differs')
            c=cases[face];motion=c['motions']
            rows[k]=dict(endpoint_counts={y:v['endpoints'] for y,v in cases.items()},closures=len(c['closure']),
                closure_passes=sum(v['passed'] for v in c['closure'].values()),motion={
                    key:{stage:dict(passed=value[stage]['passed'],clearance_m=value[stage]['minimum']['gap_m'],
                                    samples=value[stage]['samples'],collisions=value[stage]['collision_samples'])
                         for stage in ('loaded_descent','open_retreat')} for key,value in motion.items() if 'loaded_descent' in value})
        evidence[kind]=dict(cases=rows,shared_release_routes=raw['shared_release_routes'],physical=False,
                             motion_source_sha256=sha256((path/'result.json').read_bytes()).hexdigest())
    d=root/'pivot40_pair_1fab13af';paired=pair(d);py=python_replay(d)
    require(paired==read(d/'paired_replay.json') and py['verdict']=='SUCCESS' and not py['replay_errors'],'independent task audit differs')
    native=paired['native'];p=paired['python']
    evidence['development']=dict(source_commit=native['source_commit'],snapshot_id=native['snapshot_id'],world_sha256=native['world_sha256'],
        native={**{k:native['physical_validation'][k] for k in ('lift_delta_m','place_error_m','final_tilt_deg')},
                'result_sha256':native['raw_sha256']['result.json'],'home':paired['nine_joint_feedback'],'compute_s':native['computation_s'],
                'wall_s':native['wall_s'],'controller_commands':native['controller_commands']},
        python={k:p[k] for k in ('lift_delta_m','place_error_m','final_tilt_deg','home_max_error_rad','released_finger_max_error_m',
                                'source_sha256','post_terminal_samples','computation_s','wall_s')},qualification=False)
    d=root/'pivot40_qualification_1fab13af';q=read(d/'independent_replay.json');r=q['tasks'][0]
    require(q['state']=='HALTED' and q['source_passes']==3 and q['six_of_six'] is False and r['passed'] is False
            and 'readiness budget' in r['reason'] and r['return_code']==-9 and not r['integrity_verified']
            and len(q['tasks'])==6 and all(v['status']=='UNRUN' for v in q['tasks'][1:]),'qualification ledger differs')
    err,=r['errors'];require('shutdown_health.json' in err,'unexpected missing evidence')
    log=root/'pivot40_readiness_forensics_1fab13af/owned_launch_after_shutdown.log'
    evidence['qualification']=dict(source_commit=q['source_commit'],source_passes=3,passed=0,failed=1,unrun=5,state=q['state'],
        plan_id=q['plan_id'],corpus_id=q['corpus_id'],head_event_id=q['head_event_id'],reason=r['reason'],return_code=-9,
        integrity=False,shutdown_health_file_present=False,saved_launch_hash=sha256(log.read_bytes()).hexdigest(),
        independent_replay_sha256=sha256((d/'independent_replay.json').read_bytes()).hexdigest())
    return evidence


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('runs',type=Path);a.add_argument('out',type=Path)
    args=a.parse_args();atomic(args.out,audit(args.runs));print(args.out)
