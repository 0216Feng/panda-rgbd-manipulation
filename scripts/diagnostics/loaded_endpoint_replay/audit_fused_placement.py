"""Independent simulator readback at each joined descent boundary, including cancelled runs."""
import argparse
from math import degrees,dist
from pathlib import Path
import sys
import yaml
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.shared_arm_timing import trajectory_digest
from audit_fresh_outside_chain import load_cdr
from fused_lift_trial import xyz
from inspect_endpoint_sensors import ROOT,read,digest,atomic,require


def audit(root,*,suffix=False):
    r=read(root/'result.json');plan=read(root/'plan.json');stages=r['placement_stages'];trace=read(root/'object_observer.json')
    s=root/'placement_commands';checked=read(s/'result.json')
    require(plan['placement_checker_sha256']==checked['checker_sha256'] and checked['carry_sha256']==digest(root/'physical_transfer.json')
            and trace['used_for_control'] and not trace['transport']['permanent_fault'] and not r['qualification'],'unverified placement source')
    log=(root/'launch.log').read_text()
    extra=r.get('suffix',{}) if suffix else {}
    hands=1+sum(int(extra.get(k,{}).get('sent',False)) for k in ('release','home_hand'))
    arms=5+sum(v['sent'] for v in stages)+sum(int(extra.get(k,{}).get('sent',False)) for k in ('retreat','home'))
    require(r['observed_hand_goals']==log.count('[panda_hand_controller]: Received new action goal')==hands and
            log.count('[panda_arm_controller]: Received new action goal')==arms and r['controller_goals']==hands+arms,'unmatched arm/hand actions')
    from workcell_fk import module_for
    gen=root/'generated';cfg=gen/'matched_params.yaml';endpoint_fk=module_for(read(gen/'result.json'))
    fk=endpoint_fk.EndpointFk(yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    base=read(root/'initial.json')['expected_geometry']['base_translation_world'];prior=r['physical_transfer'];rows=[]
    for i,op in enumerate(stages):
        if not op['sent']:break
        p=s/f'{i}-spline.cdr';path=load_cdr(p,JointTrajectory);command=trajectory_digest(RobotTrajectory(joint_trajectory=path))
        require(digest(p)==checked['stages'][i]['sha256']==op['spline_sha256'] and command==op['command_sha256']
                and checked['stages'][i]['clearance_m']>=.005 and
                max(abs(op['start_joints'][n]-v) for n,v in zip(ARM,path.points[0].positions,strict=True))<=.0001 and
                max(abs(op['start_joints'][n]-x) for n,x in prior['final_joints'].items())<=.001,'unmatched descent command or joint state')
        stamp_file=read(root/f'placement_{i}_contacts.json');stamps=stamp_file['bilateral_ns']
        require(stamp_file['command_sha256']==command and stamps==sorted(set(stamps)) and
                stamps[0]<=op['start_ros_ns']<=stamps[-1],'unbound contacts')
        if not op['reached']:
            rows.append(dict(stage=i,passed=False,stop_reason=op.get('stop_reason'),terminal=op.get('terminal_status'),
                             cancel_acknowledged=op.get('cancel_acknowledged',False)))
            break
        obs=[v for v in trace['rows'] if op['reference_sequence']<=v['sequence']<=op['endpoint_sequence']]
        require(len(obs)>1 and obs[0]['sequence']==op['reference_sequence'] and obs[-1]['sequence']==op['endpoint_sequence'],'missing acquisition coverage')
        hand=fk.pose([op['final_joints'][n] for n in ARM]);goal=checked['stages'][i]['goal_m']
        err=dist(xyz(obs[-1]),[a+b for a,b in zip(checked['stages'][i]['box_goal_m'],base,strict=True)])
        tilt=max(rotation_distance(v['pose'],obs[0]['pose']) for v in obs)
        cg=max(obs[-1]['ros_ns']-stamps[-1],max(b-a for a,b in zip(stamps,stamps[1:])))
        og=max(b['ros_ns']-a['ros_ns'] for a,b in zip(obs,obs[1:]))
        require(op==read(root/f'physical_placement_{i}.json') and (op['terminal_status'],op['moveit_code'])==(4,1)
                and cg<=200_000_000 and og<=200_000_000 and op['final_bilateral_stamps']>=3 and op['compute_s']<40.
                and err<=.002 and abs(err-op['object_endpoint_error_m'])<1e-9 and dist(hand[:3],goal)<=.001 and tilt<=.08727,
                'physical placement boundary differs')
        rows.append(dict(stage=i,passed=True,object_error_m=err,tilt_deg=degrees(tilt),object_gap_ns=og,
                         contact_gap_ns=cg,terminal_contacts=op['final_bilateral_stamps'],center_world_m=xyz(obs[-1]),
                         final_fingers_m=[op['final_joints'][k] for k in ('panda_finger_joint1','panda_finger_joint2')]))
        prior=op
    passed=len(rows)==7 and all(v['passed'] for v in rows)
    require((passed or not r['passed']) if suffix else passed==r['passed'],'cannot promote partial placement')
    return dict(capture_sha256=digest(root/'result.json'),stages=rows,physical_descent_verified=passed,
                closed_hand=True,release_commanded=hands>1,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();root=a.source.resolve();out=a.out.resolve()
    require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(root) and not out.exists(),'fresh local report required')
    report=audit(root);atomic(out,report);print(report)
