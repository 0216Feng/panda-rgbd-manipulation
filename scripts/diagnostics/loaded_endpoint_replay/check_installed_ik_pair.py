"""Offline only: replay the registered negative-Y scene through installed IK and collision checks."""
import argparse
import json
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_prefix
from panda_manipulation.controlled_target_snapshot import load_snapshot, target_pose
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3
from panda_manipulation.goal_scene_regression import PLACEMENT_XY
from panda_manipulation.grasp_standoff import OFFSET_M
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.object_placement_goal import center
from panda_manipulation.shared_grasp_candidates import center_pose, PALM_OFFSET_M
from panda_manipulation.start_scene_admission import paired_admission_errors, replay_readback
from panda_manipulation.resumable_experiment import atomic
from check_analytic_branches import matrix
from check_standoff import digest, read
from fresh_outside_source import screen_observation
from outside_face_grasp import outside_hand
from replay_certified_carry_pair import ROOT, model_parameters, require
from workcell_fk import installed


def audit(pair, out, legacy=None):
    snapshot=load_snapshot(pair/'source/snapshot.json')
    target=center_pose(target_pose(snapshot))
    ext=installed(); fingerprint=digest(Path(ext.__file__))
    checker=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    admissions={}
    for name,key in [('python','pipeline_result'),('native','native_result')]:
        config=read(pair/name/'experiment_config.json')
        require(config['regression_scene']['scene_id']=='obstacle.negative_y_barrier.01' and
                config['source_commit']==snapshot['body']['source_commit'] and
                config['explicit_object_placement_goal']['object_center']==center(PLACEMENT_XY),
                'registered scene, source or release center differs')
        terminal=read(pair/name/'result.json')[key]
        require(terminal['controlled_target_snapshot']==snapshot,'terminal RGB-D snapshot differs')
        admissions[name]=replay_readback(terminal['start_scene_admission'])
    errors=paired_admission_errors(*admissions.values())
    require(not errors,str(errors))
    require(snapshot['body']['world_sha256']==admissions['python']['world_sha256'],'snapshot world differs')
    require(out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),'fresh local output required')
    out.mkdir(parents=True)
    model=model_parameters(admissions['python'],dict(finger_contact_profile='stock'))['robot_description']
    limits=source_position_domains(model)
    meta=dict(snapshot_id=snapshot['snapshot_id'],world_sha256=admissions['python']['world_sha256'],
              historical_terminal_hashes={n:digest(pair/n/'result.json') for n in admissions})
    if legacy is not None:
        from importlib.util import module_from_spec,spec_from_file_location
        pin=read(ROOT/'artifacts/baselines/negative_y_fresh_entry_20261119/offline_tools.json')
        require(digest(legacy)==pin['adapter_sha256'],'unexpected reference IK binary')
        spec=spec_from_file_location('offline_panda_ik',legacy);ref=module_from_spec(spec);spec.loader.exec_module(ref)
        place=PoseSpec('panda_link0',Vector3(*center(PLACEMENT_XY)),Quaternion(0.,0.,0.,1.))
        off=np.eye(4);off[2,3]=.2104-.107
        n=valid=0;maximum=0.
        lo,hi=(limits[k][6] for k in ('lower_bounds','upper_bounds'))
        for box in (target,place):
            hand=outside_hand(box,np.array([0.,0.,PALM_OFFSET_M+OFFSET_M]),45)
            p=[getattr(hand.position,k) for k in 'xyz']+[getattr(hand.orientation,k) for k in 'xyzw']
            rows={(r.wrist_index,r.branch):r.joints for r in ext.propose_hand_branches(
                p,limits['lower_bounds'],limits['upper_bounds'])}
            for i,wrist in enumerate(np.linspace(lo+.1*(hi-lo),hi-.1*(hi-lo),9)):
                seed=[0.,-.785,0.,-2.356,0.,1.571,wrist]
                a=np.asarray(ext.hand_solutions(p,wrist,seed))
                b=np.asarray(ref.solutions((matrix(p)@off).ravel(order='F'),wrist,seed))
                require(a.shape==b.shape==(4,7) and np.array_equal(np.isnan(a),np.isnan(b)) and
                        np.allclose(a,b,rtol=0.,atol=1e-10,equal_nan=True),'IK slot parity failed')
                for slot,q in enumerate(b):
                    if np.all(q>=limits['lower_bounds']) and np.all(q<=limits['upper_bounds']):
                        require(np.allclose(rows.pop((i,slot)),q,rtol=0.,atol=1e-10),'installed candidate differs')
                n+=len(a);valid+=int(np.all(np.isfinite(a),axis=1).sum())
                maximum=max(maximum,float(np.max(np.abs(a-b)[np.isfinite(a)],initial=0.)))
            require(not rows,'unexpected installed candidate')
        meta['historical_ik_comparison']=dict(branch_slots=n,finite_branches=valid,max_joint_delta_rad=maximum)
    summaries={}
    for name,admission in admissions.items():
        data=screen_observation(admission,target,None,out/name,meta.copy(),balance=True,bisector=True,
            fast_sections=True,vertical_checker=checker,session_binary=checker,installed_fk_sha=fingerprint,
            finger_contact_profile='stock')
        case=data['cases']['45']
        selected=case.get('local_pair')
        sections={}
        if selected:
            pick,place=selected
            for stage,row in {**case['pick_sections'][pick],
                              'reverse_descent':case['reverse_descent_sections'][place]}.items():
                require(row['passed'] and row['checked_edges']==row['required_edges'] and not row['collision_samples'],
                        'selected section has incomplete checks or a collision')
                sections[stage]={k:row[k] for k in ('checked_edges','minimum_world_clearance_m','minimum_clearance_pair')}
        summaries[name]=dict(eligible_pick=len(case['pick']['passed']),eligible_place=len(case['place']['passed']),
            local_pair=selected,sections=sections,result_sha256=digest(out/name/'result.json'))
    meta.update(summaries,physical_trials_added=0,controller_commands_sent=0,qualification=False,
                solver_binary_sha256=fingerprint,robot_description_sha256=admissions['python']['robot_description_sha256'])
    atomic(out/'audit.json',meta);print(json.dumps(meta))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pair',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--reference-adapter',type=Path,help='optional frozen binary for numerical comparison only')
    args=parser.parse_args();audit(args.pair.resolve(),args.output.resolve(),args.reference_adapter)
