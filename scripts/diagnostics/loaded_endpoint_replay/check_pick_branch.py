"""Hold the release-admitted shared grasp fixed and check the pickup IK branch."""
import argparse
from collections import defaultdict
from copy import deepcopy
from pathlib import Path
import sys

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_grasp_pitch import check_sections
from check_standoff import arm, checked_rows, digest, hand_goal, read, save_request
from posture_branch import trace


def run(args):
    root=args.shared
    bound=read(args.manifest)
    out=args.output.resolve()
    if (digest(root/'result.json')!=bound['result_sha256'] or
            not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve())):
        raise ValueError('source or output differs')
    rows=read(root/'result.json')['rows']
    (i,row),=[(i,r) for i,r in enumerate(rows) if all(a['kinematic'] for a in r['exact'])
              and (r.get('release',{}).get('clearance_m') or 0)>=MIN_SUFFIX_CLEARANCE]
    folder=root/str(i)
    for n in (0,1):
        if digest(folder/f'{n}.cdr')!=row[f'request_{n}_sha256']:raise ValueError('shared request differs')
    params=yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']
    domains=source_position_domains(params['robot_description'])
    bounds=[np.array(domains[k]) for k in ('lower_bounds','upper_bounds')]
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    fk=endpoint_fk.EndpointFk(params['robot_description'])
    out.mkdir()
    for name in ('scene-1.cdr','0.cdr','1.cdr'):
        (out/name).write_bytes((folder/name).read_bytes())
    req=deserialize_message((out/'0.cdr').read_bytes(),Query.Request)
    load=checked_rows(args.binary,args.parameters,out,[('1',1)],'loaded')['1']
    release=checked_rows(args.binary,args.parameters,out,[('1',1)],'released',True)['1']
    if load!=row['loaded'] or release!=row['release']:raise ValueError('release endpoint replay differs')
    seed=np.array(arm(req))
    goal=np.array(hand_goal(req))
    states={'0':seed.tolist()}; ends={}
    for prefix,direction in enumerate((-1,1),2):
        branch,reason=trace(fk,goal,seed,*bounds,direction)
        ends[str(direction)]=dict(count=len(branch),stop=reason)
        for j,q in enumerate(branch):
            key=f'{prefix}-{j}'
            sample=deepcopy(req);arm(sample,q);save_request(out,key,sample)
            states[key]=q
    lines=defaultdict(list)
    log=checker(args.binary,args.parameters.resolve(),out,[f'{k} 1' for k in states],'--closure-sweep','closure')
    for line in log.splitlines():
        if line.startswith('GRASP '):lines[line.split()[1]].append(line)
    if lines.keys()!=states.keys():raise ValueError('closure coverage differs')
    grades={k:grade('\n'.join(lines[k]),k) for k in states}
    if grades['0']!=row['closure']:raise ValueError('original pickup replay differs')
    feasible=[k for k,v in grades.items() if v['passed']]
    selected=min(feasible,key=lambda k:np.linalg.norm(states[k]-seed)) if feasible else None
    sections={}
    if selected:
        task=out/'sections';task.mkdir()
        (task/'scene-1.cdr').write_bytes((out/'scene-1.cdr').read_bytes())
        sample=deepcopy(req);arm(sample,states[selected])
        sections=check_sections(sample,fk,*bounds,task,args.binary,args.parameters.resolve())
    atomic(out/'result.json',dict(source_sha256=bound['result_sha256'],scene_sha256=digest(out/'scene-1.cdr'),
          checker_sha256=digest(args.binary),parameters_sha256=digest(args.parameters),fk_sha256=digest(Path(endpoint_fk.__file__)),
          release=release,seed_sample_included=True,ends=ends,states=states,closure_passed=feasible,
          closure_reasons={k:v['reasons'] for k,v in grades.items()},closure_log_sha256=digest(out/'closure.log'),
          selected=selected,sections=sections,physical_trials_added=0,qualification=False))
    print('branch',ends,'closure passed',len(feasible),'of',len(states),'selected',selected,
          'sections',{k:v['passed'] for k,v in sections.items()})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('shared','manifest','output','binary','parameters','fk-build'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
