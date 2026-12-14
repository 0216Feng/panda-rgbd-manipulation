"""Compare two development outcomes on one frozen scene/input; do not award qualification."""
import argparse
from pathlib import Path
from xml.etree import ElementTree as ET
from replay_certified_carry_pair import ROOT,digest,read,require,model_parameters
from audit_ranked_pregrasp_pair import frozen_benchmark_files
from run_fixed_regression import grade_capture,verify_source
from run_random_regression import grade_source_capture
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation import execution_profiles as profiles,goal_scene_regression as protocol
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.finger_contact_geometry import pad_receipts


def pad_delta(flat_xml,stock_xml):
    flat,stock=map(ET.fromstring,(flat_xml,stock_xml))
    removed=[]
    for side in ('left','right'):
        name=f'panda_{side}finger'
        f,s=[obj.find(f'link[@name="{name}"]') for obj in (flat,stock)]
        selector=f'collision[@name="{name}_diagnostic_flat_pad"]'
        pads=f.findall(selector)
        require(len(pads)==1 and not s.findall(selector),'expected only the declared additional finger box')
        pad,=pads
        removed.append(dict(link=name,size_m=list(map(float,pad.find('geometry/box').get('size').split()))))
        f.remove(pad)
    canonical=lambda obj:ET.canonicalize(ET.tostring(obj,encoding='unicode'),strip_text=True)
    require(canonical(flat)==canonical(stock),'URDF differs beyond the two pads')
    return removed


def audit(root,peer,key,review_dir):
    py=root/'ranked';native=peer/key
    declaration=read(root/'candidate.json');runtime=declaration['runtime'];commit=runtime['source_commit']
    selected=read(root/'audit.json');review=read(review_dir/'result.json')
    binding,=[row for row in read(peer/'plan.json')['cases'] if row['key']==key]
    snap=load_snapshot(root/'input/snapshot.json')
    require(declaration['qualification'] is False and declaration['policy']=='ranked_geometry_selected_reference_v1'
            and selected['source_commit']==review['commit']==commit==binding['commit'] and
            selected['snapshot_id']==binding['snapshot_id']==snap['snapshot_id'] and
            binding['scene']==declaration['scene']==review['scene'] and
            review['result_sha256']==digest(py/'result.json'),'peer identities differ')
    files=frozen_benchmark_files(commit)
    def verify(manifest,config,source_commit):
        require(source_commit==commit,'candidate source changed')
        verify_source(manifest,config,commit,required_files=files)
    grade=grade_source_capture(root/'input',dict(scene_id=binding['scene']),commit,runtime,
        acquisition_plan=read(root/'acquisition_plan.json'),return_code=int((root/'source.exit').read_text()),
        source_check=verify,acquisition_protocol=protocol)
    require(grade['passed'] and grade==read(root/'source_grade.json'),'fresh source grade differs')
    verdict=grade_capture(native,'native',commit,snap,return_code=int((peer/(key+'.exit')).read_text()),
        expected_runtime=runtime,scene_context=grade['input_binding']['context'],execution_profile=profiles.FULL_RESET,
        placement_goal_xy=list(protocol.PLACEMENT_XY),source_check=verify,expected_native_peer_urdf=binding.get('peer_model_sha256'))
    require(verdict==read(peer/(key+'_grade.json')) and verdict['integrity_verified'],'native grade differs on replay')
    p,n=(read(py/'result.json')['pipeline_result'],read(native/'result.json')['native_result'])
    pc,nc=(read(d/'experiment_config.json') for d in (py,native))
    pa,na=(t['start_scene_admission'] for t in (p,n))
    common=('computation_budget_policy','numeric_limits_policy','task_geometry_policy','start_scene_admission_policy',
            'gripper_execution_policy')
    require(all(pc[k]==nc[k]==p[k]==n[k] for k in common) and
            pc['timeout_s']==nc['timeout_s']==240 and p['computation_budget']['limit_s']==n['computation_budget']['limit_s']==40.
            and pc['explicit_object_placement_goal']==nc['explicit_object_placement_goal'] and
            pc['controlled_target_snapshot']==nc['controlled_target_snapshot']==snap and
            pa['world_sha256']==na['world_sha256']==digest(root/'input/world.sdf')==digest(native/'world.sdf')
            and pa['robot_description_semantic_sha256']==na['robot_description_semantic_sha256'],'paired contracts differ')
    native_profile=nc.get('finger_contact_profile','stock')
    nmodel=model_parameters(na,dict(nc,finger_contact_profile=native_profile))
    pmodel=model_parameters(pa,pc)
    same=pmodel['robot_description']==nmodel['robot_description']
    if 'peer_model_sha256' in binding:
        require(same and pa['robot_description_sha256']==binding['peer_model_sha256'],'matched peer model differs')
        original_reader=grade_capture(native,'native',commit,snap,return_code=int((peer/(key+'.exit')).read_text()),
            expected_runtime=runtime,scene_context=grade['input_binding']['context'],execution_profile=profiles.FULL_RESET,
            placement_goal_xy=list(protocol.PLACEMENT_XY),source_check=verify)
        require(not original_reader['passed'] and any('matched pad peer is a separate development profile' in error
                for error in original_reader['errors']),'matched peer could qualify the original protocol')
    diff=[] if same else pad_delta(pmodel['robot_description'],nmodel['robot_description'])
    return dict(commit=commit,scene=binding['scene'],snapshot_id=snap['snapshot_id'],world_sha256=pa['world_sha256'],
        python_result_sha256=digest(py/'result.json'),native_result_sha256=digest(native/'result.json'),
        selector=review['selected'],native_passed=verdict['passed'],native_metrics=verdict['metrics'],
        python_terminal=review['terminal'],shared_contracts={k:p[k] for k in common},
        shared_srdf_sha256=pa['robot_description_semantic_sha256'],identical_urdf=same,extra_python_geometry=diff,
        urdf_sha256=dict(python=pa['robot_description_sha256'],native=na['robot_description_sha256']),
        grasp_selection=dict(python=p['grasp_selection_policy'],native=n['grasp_selection_policy']),
        elevated_bilateral_pad_rows=pad_receipts(native/'rotation_samples.csv') if 'peer_model_sha256' in binding else None,
        original_reader_refused='peer_model_sha256' in binding,qualification=False,framework_ranking=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for k in ('root','peer','output'):parser.add_argument('--'+k,type=Path,required=True)
    parser.add_argument('--key',choices=('center','positive'),required=True)
    parser.add_argument('--python-review',type=Path,required=True)
    a=parser.parse_args()
    if a.output.exists() or not a.output.resolve().is_relative_to(ROOT/'artifacts/runs'):parser.error('new local output required')
    report=audit(a.root.resolve(),a.peer.resolve(),a.key,a.python_review)
    atomic(a.output,report);print(report)
