"""At the already studied wrist values, test distinct analytic IK cases on the same two grasps."""
import argparse
from collections import Counter,defaultdict
from copy import deepcopy
from pathlib import Path
from hashlib import sha256
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_standoff import arm,checked_rows,digest,hand_goal,object_pose,read,save_request

R=Path('artifacts/runs')
PIN='ab45e21e02aef71a3055d96ade7f96f00f7ec2dc'
HEADER='7bab69f0c43bfb3bb640a52b244585368d10c8dd0f251d683b3be4f03f94e3a1'
LICENSE='c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4'


def require(ok,msg):
    if not ok:raise ValueError(msg)


def matrix(pose):
    frame=np.eye(4);frame[:3,:3]=Rotation.from_quat(pose[3:]).as_matrix();frame[:3,3]=pose[:3]
    return frame


def run(build,out,outside=False,trace_release=False,standoff=False,peer_review=None):
    require(not (trace_release or standoff or peer_review) or outside,'continuation and model changes apply only to the outer-face control')
    require(out.is_relative_to(R.resolve()) and build.is_relative_to(R.resolve()) and not out.exists(),'fresh offline output required')
    dep=R/'panda_analytical_ik_ab45e21'
    require(digest(dep/'franka_ik_He.hpp')==HEADER and digest(dep/'LICENSE')==LICENSE,'unregistered solver')
    sys.path[:0]=[str(build),str((R/'coupled_clearance_fk_20261118').resolve())]
    import offline_panda_ik as ik
    import endpoint_fk
    hist=R/'negative_y_historical_branch_replay_20261118'
    shared=R/'negative_y_pick_branch_20261118'
    bound=read(Path('artifacts/baselines/negative_y_posture_branches_20261118/cohort.json'))
    h,p=[read(x/'result.json') for x in (hist,shared)]
    require(digest(hist/'result.json')==bound['historical_branch_result_sha256'] and
            digest(shared/'result.json')==bound['shared_pick_branch_result_sha256'],'baseline changed')
    binary=(R/'transfer_spline_offline_build_20261115/check_loaded_endpoint').resolve()
    params=(R/'preplace_transfer_counterfactual_20261105/parameters.yaml').resolve()
    require(all(digest(binary)==a['checker_sha256'] and digest(params)==a['parameters_sha256']
                and digest(Path(endpoint_fk.__file__))==a['fk_sha256'] for a in (h,p)),'checker, model or FK differs')
    settings=yaml.safe_load(params.read_text());parameters=settings['payload_prediction_server']['ros__parameters']
    urdf=parameters['robot_description']
    out.mkdir()
    if peer_review:
        from panda_manipulation.finger_contact_geometry import matched_peer_xml
        peer=read(peer_review)
        require(peer['qualification'] is False and peer['python']['place_error_m']>=0 and peer['native']['place_error_m']>=0 and
                sha256(parameters['robot_description_semantic'].encode()).hexdigest()==peer['srdf_sha256'],'different peer SRDF')
        urdf=matched_peer_xml(urdf,peer['urdf_sha256']);parameters['robot_description']=urdf
        params=out/'matched_params.yaml';params.write_text(yaml.safe_dump(settings))
    fk=endpoint_fk.EndpointFk(urdf)
    domain=source_position_domains(urdf);lo,hi=map(np.array,(domain['lower_bounds'],domain['upper_bounds']))
    prior_rows=R/'negative_y_exact_redundancy_control_20261114/solver_rows.json'
    require(digest(prior_rows)==read(Path('artifacts/baselines/negative_y_exact_endpoint_20261114/independent_audit.json'))['solver_rows_sha256'],
            'prior scene manifest changed')
    src=read(prior_rows)
    ident=next(r['id'] for r in src['rows'] if r['candidate']=='shared_palm_v1_pitch-20_yaw00' and r['kinematic'])
    original=read(R/'shared_grasp_search_20261118/result.json')
    require(digest(R/'shared_grasp_search_20261118/result.json')==p['source_sha256'],'shared source changed')
    dual,=[r for r in original['rows'] if all(a['kinematic'] for a in r['exact']) and
           (r.get('release',{}).get('clearance_m') or 0)>=MIN_SUFFIX_CLEARANCE]
    require(digest(hist/'2.cdr')==h['place'][-1]['request_sha256'] and h['place'][-1]['yaw_deg']==0
            and h['pick']['closure']['passed'] and digest(shared/'0.cdr')==dual['request_0_sha256']
            and digest(hist/'scene-1.cdr')==src['collision_inputs_sha256']['scene-'+ident.split('-')[0]+'.cdr']
            and digest(shared/'scene-1.cdr')==p['scene_sha256'],'goal, pickup closure or scene differs')
    hand_ee=np.eye(4);hand_ee[2,3]=.2104-.107
    def inverse(pose,known):
        transform=matrix(pose)@hand_ee
        return np.asarray(ik.solutions(transform.ravel(order='F').tolist(),float(known[6]),list(known)))
    report=dict(upstream=PIN,header_sha256=HEADER,license_sha256=LICENSE,adapter_binary_sha256=digest(Path(ik.__file__)),
                checker_sha256=digest(binary),parameters_sha256=digest(params),fk_sha256=digest(Path(endpoint_fk.__file__)),
                robot_description_sha256=sha256(urdf.encode()).hexdigest(),matched_peer_review_sha256=digest(peer_review) if peer_review else None,
                physical_trials_added=0,qualification=False,frame_controls=[],cases={})
    for q in ([0.,-.785,0.,-2.356,0.,1.571,.785],h['place'][-1]['proposal']['joints'],p['states']['0']):
        solutions=inverse(fk.pose(q),q);finite=solutions[np.isfinite(solutions).all(axis=1)]
        error=min((np.linalg.norm(a-q,np.inf) for a in finite),default=float('inf'))
        require(error<1e-5,'hand/EE frame failed independent known-joint round trip: '+str(error))
        report['frame_controls'].append(dict(solutions=len(finite),nearest_error_rad=float(error)))
    if outside:
        from outside_face_grasp import screen
        report['cases']=screen(hist,h,inverse,fk,lo,hi,binary,params,out,trace_release=trace_release,standoff=standoff)
        atomic(out/'result.json',report)
        return
    for name,folder,file,prior in [('place',hist,'2.cdr',[h['place'][-1]['proposal']['joints'],*h['fixed_goal_branch']['states'].values()]),
                                   ('pick',shared,'0.cdr',list(p['states'].values()))]:
        case=out/name;case.mkdir();(case/'scene-1.cdr').write_bytes((folder/'scene-1.cdr').read_bytes())
        req=deserialize_message((folder/file).read_bytes(),Query.Request)
        goal=hand_goal(req);rows={};stats=Counter()
        for i,known in enumerate(prior):
            for slot,q in enumerate(inverse(goal,known)):
                if not np.isfinite(q).all():stats['unavailable']+=1;continue
                if not (np.all(q>=lo) and np.all(q<=hi)):stats['outside_model_limits']+=1;continue
                residual=fk.residual(q,goal)
                require(max(np.linalg.norm(residual[:3]),np.linalg.norm(residual[3:]))<=1e-5,'analytic solution failed independent FK')
                key=f'{i}-{slot}';candidate=deepcopy(req);arm(candidate,q);save_request(case,key,candidate)
                diff=float(np.linalg.norm(q-known,np.inf))
                t0=np.array(fk.link_matrix(known,'panda_link5')).reshape(3,4)
                t1=np.array(fk.link_matrix(q,'panda_link5')).reshape(3,4)
                rows[key]=dict(q=q.tolist(),slot=slot,max_delta_rad=diff,
                    link5_origin_delta_m=float(np.linalg.norm(t0[:,3]-t1[:,3])),
                    link5_angle_rad=float(Rotation.from_matrix(t0[:,:3].T@t1[:,:3]).magnitude()))
        keys=[(k,1) for k in rows];require(bool(keys),'no in-bounds analytic solution')
        if name=='place':
            loaded=checked_rows(binary,params,case,keys,'loaded')
            clear=[(k,1) for k,v in loaded.items() if not v['collision']]
            release=checked_rows(binary,params,case,clear,'release',True)
            goal_center=list(object_pose(req).as_dict()['position'].values())
            require(all(np.linalg.norm(np.array(v['center_m'])-goal_center)<2e-5 for v in release.values()),'release goal changed')
            passed=[k for k,v in release.items() if not v['collision'] and v['clearance_m']>=MIN_SUFFIX_CLEARANCE]
            stats.update(loaded_clear=len(clear),release_clearance_pass=len(passed))
        else:
            log=checker(binary,params,case,[f'{k} 1' for k in rows],'--closure-sweep','closure')
            lines=defaultdict(list)
            for line in log.splitlines():
                if line.startswith('GRASP '):lines[line.split()[1]].append(line)
            require(lines.keys()==rows.keys(),'incomplete closure sweep')
            passes={k:grade('\n'.join(lines[k]),k) for k in rows}
            passed=[k for k,v in passes.items() if v['passed']]
            stats.update(closure_pass=len(passed))
        atomic(case/'solutions.json',rows)
        result=dict(previous_samples=len(prior),slots=4*len(prior),checked=len(rows),counts=dict(stats),passed=passed,
                    distinct_posture_samples=sum(v['max_delta_rad']>.05 for v in rows.values()),
                    different_link5_samples=sum(v['link5_origin_delta_m']>.001 or v['link5_angle_rad']>.01 for v in rows.values()),
                    source_sha256=digest(folder/file),scene_sha256=digest(case/'scene-1.cdr'),solutions_sha256=digest(case/'solutions.json'))
        report['cases'][name]=result;print(name,result,flush=True)
    atomic(out/'result.json',report)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--outside-face',action='store_true',help='use one outer-face approach direction at two elevations')
    parser.add_argument('--trace-release',action='store_true',help='continue only near-clear released endpoints at unchanged hand pose')
    parser.add_argument('--registered-standoff',action='store_true',help='apply the existing 4 mm depth shift at both endpoints')
    parser.add_argument('--matched-peer-review',type=Path,help='require the exact flat-pad URDF and SRDF of the audited center peer')
    a=parser.parse_args();run(a.build.resolve(),a.output.resolve(),a.outside_face,a.trace_release,a.registered_standoff,a.matched_peer_review)
