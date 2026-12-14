"""Falsify (not certify) release margin at small joint offsets from a timed descent endpoint."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.loaded_path_precheck import advance_predicted_state
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from panda_manipulation.resumable_experiment import atomic
from check_standoff import arm,save_request,checked_rows,read,digest


def run(local,tail,out,corners=False):
    if out.exists() or not all(p.is_relative_to((Path.cwd()/'artifacts/runs').resolve()) for p in (local,tail,out)):
        raise ValueError('fresh private output required')
    r=read(tail/'result.json');c=read(local/'result.json')['cases']['45'];folder=local/'outside_45'
    if r['local_sha256']!=digest(local/'result.json') or r['verified_descent_stages']!=6:
        raise ValueError('requires six checked forward descent stages')
    prefix='cartesian_place_descent_stage_6_of_6_'
    q,a=[deserialize_message((tail/(prefix+s+'.cdr')).read_bytes(),k) for s,k in [('request',Query.Request),('response',Query.Response)]]
    if not a.valid or a.fraction!=1. or q.mode!=1 or q.phase!='ATTACHED_DESCENT':
        raise ValueError('missing final prediction')
    base=deserialize_message((folder/(c['local_pair'][1]+'.cdr')).read_bytes(),Query.Request)
    base.start_state=advance_predicted_state(q.start_state,a.trajectory);base.payload=deepcopy(q.payload)
    out.mkdir();(out/'scene-1.cdr').write_bytes((folder/'scene-1.cdr').read_bytes())
    nominal=arm(base);labels={};schedule=[]
    perturbations=[(None,0.,None)]+[(k,d,None) for k in range(7) for d in (-.001,.001)]
    if corners:perturbations.extend((None,0.,d) for d in product((-.001,.001),repeat=7))
    for i,(axis,delta,vector) in enumerate(perturbations):
        sample=deepcopy(base);joints=nominal.copy()
        if axis is not None:joints[axis]+=delta
        if vector is not None:joints+=vector
        arm(sample,joints);key=str(i);save_request(out,key,sample);schedule.append((key,1))
        labels[key]=dict(joint=ARM[axis] if axis is not None else None,delta_rad=delta)
        if vector is not None:labels[key]['joint_offsets_rad']=list(vector)
    checker=Path('artifacts/runs/transfer_spline_offline_build_20261115/check_loaded_endpoint').resolve()
    bound=read(Path('artifacts/baselines/negative_y_fresh_entry_20261119/offline_tools.json'))
    if digest(checker)!=bound['checker_sha256']:raise ValueError('checker identity differs')
    measures=checked_rows(checker,local/'matched_params.yaml',out,schedule,'release',True)
    if measures['0']['collision'] or abs(measures['0']['clearance_m']-r['release_clearance']['distance_m'])>1e-8:
        raise ValueError('nominal release disagrees with the service measurement')
    cases=[dict(**labels[k],**v,passed=not v['collision'] and v['clearance_m']>=MIN_SUFFIX_CLEARANCE) for k,v in measures.items()]
    report=dict(source_sha256=digest(tail/'result.json'),checker_sha256=digest(checker),threshold_m=MIN_SUFFIX_CLEARANCE,
                cases=cases,offset_failures=sum(not row['passed'] for row in cases[1:]),
                single_axis_only=not corners,physical_trials_added=0,qualification=False)
    if corners:report.update(single_axis_failures=sum(not v['passed'] for v in cases[1:15]),corner_failures=sum(not v['passed'] for v in cases[15:]))
    atomic(out/'result.json',report)
    print([(v['joint'],v['delta_rad'],v['clearance_m']) for v in cases if not v['passed']],flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('local','tail','output'):p.add_argument(k,type=Path)
    p.add_argument('--corners',action='store_true',help='also evaluate all 128 simultaneous signed joint offsets; not an interval proof')
    a=p.parse_args();run(*(d.resolve() for d in (a.local,a.tail,a.output)),corners=a.corners)
