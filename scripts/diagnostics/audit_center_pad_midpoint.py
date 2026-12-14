"""A model-derived lateral offset hypothesis; no IK, contact force or execution claim."""
import argparse
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from audit_center_prefix import capture,geometry
from audit_center_drift_axis import ROOT,read,require,sha
from panda_manipulation.carry_contact_prefix import window
from panda_manipulation.shared_grasp_candidates import object_frame_candidates
from panda_manipulation.resumable_experiment import atomic
from replay_certified_carry_pair import model_parameters


def proposed_offset(xml,grasp):
    robot=ET.fromstring(xml);centers=[];axes=[]
    for index,side in enumerate(('left','right'),1):
        joint=robot.find(f"joint[@name='panda_finger_joint{index}']")
        finger=f'panda_{side}finger'
        require(joint.get('type')=='prismatic' and joint.find('parent').get('link')=='panda_hand'
                and joint.find('child').get('link')==finger,'finger chain differs')
        origin=joint.find('origin')
        rot=Rotation.from_euler('xyz',list(map(float,origin.get('rpy','0 0 0').split())))
        pad=robot.find(f"link[@name='{finger}']/collision[@name='{finger}_diagnostic_flat_pad']/origin")
        require(pad is not None,'flat pad missing')
        centers.append(rot.apply(list(map(float,pad.get('xyz').split())))+np.fromstring(origin.get('xyz'),sep=' '))
        axes.append(rot.apply(np.fromstring(joint.find('axis').get('xyz'),sep=' ')))
    require(np.allclose(axes[0],-axes[1],rtol=0,atol=1e-10) and np.allclose(axes[0],[0,1,0]),'asymmetric closing axes')
    r=Rotation.from_quat([getattr(grasp.orientation,k) for k in 'xyzw'])
    center=np.array([getattr(grasp.position,k) for k in 'xyz'])+r.apply(np.mean(centers,axis=0))
    closing=r.apply(axes[0]);require(abs(closing[2])<1e-8,'not a horizontal pinch')
    tangent=np.cross([0.,0.,-1.],closing)
    lever=float(-center@tangent)
    shift=lever*tangent/(tangent@tangent)
    return dict(initial_unweighted_model_lever_mm=lever*1000,hand_shift_base_mm=(1000*shift).tolist(),
                corrected_model_lever_mm=float(-(center+shift)@tangent)*1000)


def run(folder,out):
    cfg=read(folder/'experiment_config.json');result,event=capture(folder)
    t=result['pipeline_result'];require(cfg['finger_contact_profile']=='flat_pad_v1','flat pads required')
    model=model_parameters(t['start_scene_admission'],cfg)['robot_description']
    identifier=t['selected_grasp_candidate_id']
    grasp,=[r[3] for r in object_frame_candidates() if r[0]==identifier]
    file,=folder.glob('*/carry_contact_prefix.json');prefix=read(file)
    require(prefix['rows_sha256']==read(file.with_name('summary.json'))['carry_contact_prefix_rows_sha256'],
            'prefix/summary differs')
    observed=geometry(window(prefix,event,250_000_000,550_000_000),event['loaded_transfer_watch']['samples'])
    a=dict(source_sha256=sha(folder/'result.json'),candidate=identifier,model=proposed_offset(model,grasp),
           early_window_ns=[250_000_000,550_000_000],contact_geometry=observed,
           controller_commands=0,force_verified=False,qualification=False)
    atomic(out,a);print(a)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args()
    if a.out.exists() or not a.out.resolve().is_relative_to(ROOT/'artifacts/runs'):p.error('fresh local output required')
    run(a.folder,a.out)
