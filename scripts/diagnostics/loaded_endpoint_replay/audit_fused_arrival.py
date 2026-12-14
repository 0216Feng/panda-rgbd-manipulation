"""Score the three measured post-correction poses, not the requested joint endpoint."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path
import sys

import numpy as np
import yaml
from rclpy.serialization import serialize_message
from moveit_msgs.msg import PlanningScene
from audit_fresh_outside_chain import load_cdr
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose,set_hand_preserving_box
from check_standoff import arm,save_request
from inspect_endpoint_sensors import ROOT,read,atomic,digest,require
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.geometry import PoseSpec,Quaternion,Vector3
from preview_fused_recenter import calibrated_frames,observed_boxes,fused_bounds


def run(root,binary,out,*,arrival=None):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local output only')
    if arrival is None:
        r=read(root/'result.json');op=r['recenter_execution']
        require(r['passed'] and r['controller_goals'] in (3,4),'no successful recenter')
    else:
        require(not (root/'result.json').exists() and read(root/'plan.json')['close_after_recenter'],'not a live hand trial')
        op=arrival
    proof=read(root/'recenter_stopped.json')
    checked=read(root/'before_send_sweep/result.json');require(
        op['reached'] and (op['status'],op['moveit_code'])==(4,1) and not op['closure_authorized'] and
        op['timed_sha256']==proof['timed_sha256'] and digest(root/'recenter_stopped.cdr')==proof['spline_cdr_sha256']==checked['spline_sha256'] and
        digest(binary)==checked['checker_sha256'] and checked['spline_passes']==checked['closure_passes']==27,'unverified recenter')
    frames,sides,top,face=observed_boxes(root,'recenter_arrival',calibrated_frames(root))
    def view(rows):return dict(source_sha256=digest(root/'recenter_arrival/frames.json'),cases=dict(static=rows))
    lo,hi=fused_bounds(view(top),view(face),frames,sides,view(top)['source_sha256'])
    require(np.array_equal(lo,op['arrival_lower_m']) and np.array_equal(hi,op['arrival_upper_m']),'post-action measurements differ')
    gen=read(root/'generated/result.json');case=root/'generated/outside_45'
    req=load_cdr(case/(gen['cases']['45']['local_pair'][0]+'.cdr'));scene=load_cdr(case/'scene-1.cdr',PlanningScene)
    obj,=[o for o in scene.world.collision_objects if o.id=='target_cube']
    from workcell_fk import module_for
    endpoint_fk=module_for(gen);config=root/'generated/matched_params.yaml'
    fk=endpoint_fk.EndpointFk(yaml.safe_load(config.read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    schedule=[];out.mkdir()
    for i,p in enumerate(product(*zip(lo,(lo+hi)/2,hi))):
        box=PoseSpec('panda_link0',Vector3(*map(float,p)),Quaternion(0.,0.,0.,1.))
        assign_pose(obj.primitive_poses[0],box);(out/f'scene-{i}.cdr').write_bytes(serialize_message(scene))
        for j,row in enumerate(frames):
            joint=row['observation']['joint'];values=dict(zip(joint['names'],joint['positions'],strict=True))
            require(min(row['rgb_stamp_ns'],row['cloud_stamp_ns'],sides[j]['stamp_ns'])>round(op['final']['stamp_s']*1e9) and
                    max(abs(values[n]-v) for n,v in op['final']['positions'].items())<.001,'not a stationary arrival sample')
            q=[values[n] for n in ARM];xyz=fk.pose(q);hand=PoseSpec('panda_link0',Vector3(*xyz[:3]),Quaternion(*xyz[3:]))
            sample=deepcopy(req);arm(sample,q);set_hand_preserving_box(sample,hand,box)
            key=str(3*i+j);save_request(out,key,sample);schedule.append(f'{key} {i}')
    text=checker(binary,config,out,schedule,'--closure-sweep','arrival')
    cases=[grade('\n'.join(l for l in text.splitlines() if l.startswith(f'GRASP {i} ')),str(i)) for i in range(len(schedule))]
    source='result.json' if arrival is None else 'recenter_arrival/frames.json'
    report=dict(capture_sha256=digest(root/source),source=source,qualification=False,physical_grasp=False,
                closure_authorized=False,passes=sum(c['passed'] for c in cases),cases=len(cases),openings_per_case=33,
                failures=[dict(index=i,reasons=c['reasons']) for i,c in enumerate(cases) if not c['passed']])
    atomic(out/'result.json',report);print(report)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','checker','out'):p.add_argument(k,type=Path)
    a=p.parse_args();run(*(v.resolve() for v in vars(a).values()))
