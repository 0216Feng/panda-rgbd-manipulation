"""Regenerate outside-face geometry from a no-motion RGB-D and scene capture."""
import argparse
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
import sys
import numpy as np
import yaml
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene,CollisionObject,AttachedCollisionObject
from shape_msgs.msg import SolidPrimitive
from rclpy.serialization import serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.geometry import PoseSpec,Quaternion,Vector3
from panda_manipulation.controlled_target_snapshot import load_snapshot,target_pose,static_joint_input_skews
from panda_manipulation.shared_grasp_candidates import center_pose,PALM_OFFSET_M
from panda_manipulation.grasp_standoff import OFFSET_M
from panda_manipulation.goal_scene_regression import PLACEMENT_XY
from panda_manipulation.object_placement_goal import center
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.shared_payload_contact import phase_acm,phase_errors
from panda_manipulation.resumable_experiment import atomic
from check_analytic_branches import HEADER,LICENSE,PIN,matrix
from outside_face_grasp import screen_inputs
from run import serialize
from check_standoff import read,digest
from replay_certified_carry_pair import ROOT,require,scene_snapshot,model_parameters,verify_source,frozen_benchmark_files


def screen(capture,peer,build,out,balance=False,contrast=None):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (capture,peer,build,out)) and not out.exists(),'fresh local output required')
    review=read(peer/'review.json');r=read(capture/'result.json');cfg=read(capture/'experiment_config.json')
    verify_source(read(capture/'source_manifest.json'),cfg,r['source_commit'],required_files=frozen_benchmark_files(r['source_commit']))
    a=replay_readback(read(capture/'start_admission.json'));snap=load_snapshot(capture/'snapshot.json')
    require(r['final_state']=='SUCCESS' and not r['errors'] and r['strict_shutdown_verified'] and r['manipulation_action_commanded'] is False
            and r['source_snapshot']==snap and r['source_commit']==cfg['source_commit']==snap['body']['source_commit']
            and cfg['development_start_model']==a['robot_description_sha256']==review['urdf_sha256']
            and digest(capture/'world.sdf')==a['world_sha256']==cfg['world_sha256']==snap['body']['world_sha256']
            and a['robot_description_semantic_sha256']==review['srdf_sha256'],'wrong source, model or world')
    measured=a['joint_state'];skews=static_joint_input_skews(measured['stamp_ns'],snap['body']['samples'][-1])
    skew=skews['pose_publication_stamp_ns']
    require(abs(skew)<=500_000_000 and cfg['regression_scene']['scene_id']=='obstacle.negative_y_barrier.01'
            and a['joint_publisher']['node_name']=='joint_state_broadcaster','scene, joint source or observation time differs')
    meta=dict(source_sha256=digest(capture/'result.json'),admission_sha256=digest(capture/'start_admission.json'),
              snapshot_id=snap['snapshot_id'],timestamp_delta_ns=skew,joint_clock_differences_ns=skews,
              matched_peer_review_sha256=digest(peer/'review.json'))
    return screen_observation(a,center_pose(target_pose(snap)),build,out,meta,balance=balance,contrast=contrast)


def screen_observation(a,target,build,out,meta,*,balance=False,contrast=None,elevation=45,require_short_approach=False,vertical_checker=None,visibility_world=None,bisector=False,fast_sections=False,session_binary=None,installed_fk_sha=None,finger_contact_profile='flat_pad_v1'):
    require(elevation in (45,60),'unregistered outside elevation')
    measured=a['joint_state']
    params=model_parameters(a,dict(finger_contact_profile=finger_contact_profile));urdf=params['robot_description']
    place=PoseSpec('panda_link0',Vector3(*center(PLACEMENT_XY)),Quaternion(0.,0.,0.,1.))
    geom=a['expected_geometry'];by_id={b['id']:b for b in geom['boxes']}
    require(all(by_id[n]['pose_xyz'][0]+by_id[n]['size'][0]/2 < min(target.position.x,place.position.x) for n in
            ('obstacle_block','static_auxiliary_obstacle')) and by_id['target_cube']['size']==[.05,.05,.08],'outside face or box dimensions differ')
    # Start admission intentionally contains no target. Add the RGB-D estimate in the private copy only.
    raw,_=serialize(PlanningScene,yaml.safe_load(a['raw_scene_yaml']))
    require(not any(b.id=='target_cube' for b in raw.world.collision_objects) and not raw.robot_state.attached_collision_objects,'unexpected initial ownership')
    obj=CollisionObject(id='target_cube');obj.header.frame_id='world';obj.pose.orientation.w=1.
    for axis,v in zip('xyz',geom['base_translation_world'],strict=True):setattr(obj.pose.position,axis,v)
    shape=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=by_id['target_cube']['size'])
    obs=Pose();set_message_fields(obs,dict(position=target.position.as_dict(),orientation=target.orientation.as_dict()))
    obj.primitives=[shape];obj.primitive_poses=[obs]
    raw.world.collision_objects.append(obj)
    scope=scene_snapshot(raw);set_message_fields(raw.allowed_collision_matrix,phase_acm(scope['allowed_collision_matrix'],'READY_WORLD'))
    require(not phase_errors(scene_snapshot(raw),'READY_WORLD'),'private ready-world reconstruction failed')
    req=Query.Request();req.mode=0;req.header.frame_id='panda_link0';req.source_phase='READY_WORLD';req.phase='ATTACHED_DESCENT'
    req.velocity_scaling=req.acceleration_scaling=.1;req.waypoints=[Pose()]
    req.start_state.is_diff=True;js=req.start_state.joint_state;js.name=list(measured['names'])
    js.position=[.024 if n.startswith('panda_finger_joint') else pos for n,pos in zip(js.name,measured['positions'],strict=True)]
    req.payload=deepcopy(obj);req.payload.header.frame_id='panda_hand'
    req.start_state.attached_collision_objects=[AttachedCollisionObject(link_name='panda_hand',object=deepcopy(req.payload))]
    from workcell_fk import module_for
    if installed_fk_sha:
        from ament_index_python.packages import get_package_prefix
        endpoint_fk=module_for(dict(fk_provider='installed',fk_sha256=installed_fk_sha))
        adapter=Path(endpoint_fk.__file__)
        binary=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
        require(binary.is_file(),'installed workcell model checker missing')
        def inverse(p,q):return np.asarray(endpoint_fk.hand_solutions(p,float(q[6]),q))
    else:
        original=ROOT/'artifacts/runs'
        ctrl=read(ROOT/'artifacts/baselines/negative_y_fresh_entry_20261119/offline_tools.json')
        dep=original/'panda_analytical_ik_ab45e21';require(digest(dep/'franka_ik_He.hpp')==HEADER and digest(dep/'LICENSE')==LICENSE,'solver source changed')
        endpoint_fk=module_for(dict(fk_sha256=ctrl['fk_sha256']))
        adapter,=build.glob('offline_panda_ik*.so')
        require(digest(adapter)==ctrl['adapter_sha256'],'offline inverse solver build differs')
        sys.path.insert(0,str(build))
        import offline_panda_ik as ik
        require(Path(ik.__file__).resolve()==adapter.resolve(),'loaded inverse solver differs')
        binary=original/'transfer_spline_offline_build_20261115/check_loaded_endpoint'
        require(digest(binary)==ctrl['checker_sha256'],'binary identity differs')
        off=np.eye(4);off[2,3]=.2104-.107
        def inverse(p,q):return np.asarray(ik.solutions((matrix(p)@off).ravel(order='F').tolist(),float(q[6]),list(q)))
    fk=endpoint_fk.EndpointFk(urdf);domain=source_position_domains(urdf)
    low,high=(np.asarray(domain[k]) for k in ('lower_bounds','upper_bounds'))
    q0=measured['positions'][:7];solutions=inverse(fk.pose(q0),q0)
    error=min((np.linalg.norm(q-q0,np.inf) for q in solutions if np.isfinite(q).all()),default=float('inf'))
    require(error<1e-5,'analytic frame round trip failed on actual start joints')
    visibility=None
    if visibility_world is not None:
        from outside_camera_visibility import Visibility
        require(vertical_checker and digest(visibility_world)==a['world_sha256'],'visibility needs verified vertical scene')
        visibility=Visibility(urdf,fk,visibility_world,a,[getattr(target.position,k) for k in 'xyz'])
    out.mkdir();settings=out/'matched_params.yaml';settings.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    opposite=None
    if contrast:
        loc,tail,witness=(v.resolve() for v in contrast)
        require(all(v.is_relative_to(ROOT/'artifacts/runs') for v in (loc,tail,witness)) and balance,'invalid contrast scope')
        ref=read(loc);prior=read(tail);audit=read(witness)
        require(ref['snapshot_id']==meta['snapshot_id'] and ref['admission_sha256']==meta['admission_sha256'] and
                prior['local_sha256']==digest(loc) and prior['verified_descent_stages']==6 and prior['release_verified']
                and audit['source_sha256']==digest(tail) and audit['single_axis_only'] and audit['threshold_m']==.005,'counterexample input differs')
        first,*other=audit['cases'];opposite=first['pair']
        require(first['passed'] and first['joint'] is None and len(other)==14 and
                any(not v['passed'] and v['pair']==opposite and abs(v['delta_rad'])==.001 for v in other)
                and opposite==[prior['release_clearance']['robot_body'],prior['release_clearance']['world_object']],
                'no matched release counterexample')
    section_kwargs={}
    if installed_fk_sha:section_kwargs['branch_provider']=endpoint_fk.propose_hand_branches
    if fast_sections:
        from generate_fused_placement import fast_local_step
        section_kwargs['section_solver']=fast_local_step
    def generate_with(check,vertical):
        return screen_inputs([deepcopy(req),deepcopy(req)],[target,place],np.array([0.,0.,PALM_OFFSET_M+OFFSET_M]),
                       bytes(serialize_message(raw)),inverse,fk,low,high,check,settings,out,trace_release=True,elevations=(elevation,),
                       balance_release=balance,avoid_pair=opposite,require_short_approach=require_short_approach or vertical_checker is not None,
                       vertical_checker=vertical,visibility=visibility,bisector=bisector,**section_kwargs)
    if session_binary is not None:
        from panda_manipulation.model_check_session import GenerationSession
        require(vertical_checker and bisector,'model session limited to checked bisector geometry')
        with GenerationSession(session_binary,settings,out) as session:data=generate_with(session,session)
        binary=vertical_checker=session_binary
        meta=dict(meta,model_session_jobs=session.jobs)
    else:data=generate_with(binary,vertical_checker)
    result=dict(**meta,cases=data,upstream=PIN,balance_release=balance,previous_limiting_pair=opposite,
        counterexample_sha256=digest(contrast[-1]) if contrast else None,
        observed_start=q0,start_frame_control_rad=float(error),observed_target=target.as_dict(),place=place.as_dict(),
        robot_description_sha256=sha256(urdf.encode()).hexdigest(),fk_sha256=digest(Path(endpoint_fk.__file__)),
        adapter_sha256=digest(adapter),checker_sha256=digest(binary),
        approach_frame='bisector' if bisector else 'base_vertical' if vertical_checker else 'hand_axis',
        vertical_checker_sha256=digest(vertical_checker) if vertical_checker else None,visibility_screen=visibility is not None,
        qualification=False,physical_trials_added=0)
    if installed_fk_sha:result.update(fk_provider='installed',ik_provider='installed',ik_header_sha256=HEADER)
    atomic(out/'result.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('capture','peer','build','output'):p.add_argument(k,type=Path)
    p.add_argument('--balance-release',action='store_true',help='test interior postures at a change of limiting release body pair')
    p.add_argument('--counterexample',type=Path,nargs=3,metavar=('LOCAL_RESULT','TAIL_RESULT','OFFSETS_RESULT'))
    a=p.parse_args();screen(*(d.resolve() for d in (a.capture,a.peer,a.build,a.output)),balance=a.balance_release,contrast=a.counterexample)
