"""Compare a triggered carry window with the same elapsed window of a completed control."""
import argparse
from math import degrees
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from audit_ranked_pregrasp_pair import read, require, sha
from panda_manipulation import calibrated_suffix, carry_contact_window, loaded_transfer_watch
from panda_manipulation.resumable_experiment import atomic


def rotation(pose):
    return Rotation.from_quat([pose['orientation'][k] for k in 'xyzw'])


def window_metrics(rows):
    require(len(rows)>=2,'insufficient acquisition samples')
    require(all(r['tf_ns']==r['receipt']['ros_ns'] for r in rows),'hand/object time mismatch')
    hand=[rotation(r['hand']) for r in rows]
    obj=[rotation(r['receipt']['pose']) for r in rows]
    relative=[h.inv()*o for h,o in zip(hand,obj,strict=True)]
    # Left difference expresses the object rotation in the hand coordinate system.
    vector=(relative[-1]*relative[0].inv()).as_rotvec()
    length=float(np.linalg.norm(vector))
    return dict(samples=len(rows),span_s=(rows[-1]['tf_ns']-rows[0]['tf_ns'])*1e-9,
                hand_world_deg=degrees((hand[-1]*hand[0].inv()).magnitude()),
                object_world_deg=degrees((obj[-1]*obj[0].inv()).magnitude()),
                relative_change_deg=degrees(length),relative_hand_rotvec_deg=np.rad2deg(vector).tolist(),
                closing_axis_abs_cosine=abs(float(vector[1]))/length if length>1e-8 else None)


def capture(folder):
    result=read(folder/'result.json')
    task=result['pipeline_result']
    require(result['strict_shutdown_verified'] is True and task['loaded_transfer_pose_clock']=='acquisition',
            'expected clean acquisition-clock capture')
    errors=calibrated_suffix.readback_errors(task,True)+loaded_transfer_watch.readback_errors(task)
    require(not errors,str(errors))
    event,=[e for e in task['arm_action_deadline_events'] if e.get('stage')=='ompl_to_pre_place'
            and 'loaded_transfer_watch' in e]
    return result,event


def analyze(case,control,control_manifest):
    failure,action=capture(case)
    success,reference=capture(control)
    require(any(r.get('result_sha256')==sha(control/'result.json') and r['state']=='SUCCESS'
                for r in read(control_manifest)['trials']),'successful control is not archive-bound')
    watch=action['loaded_transfer_watch']
    require(failure['final_state']=='FAILED' and watch['trigger']['reason']=='drift'
            and action['cancellation']['verified'] is True and success['final_state']=='SUCCESS'
            and not reference['loaded_transfer_watch']['trigger'],'expected drift cancellation and successful control')
    t=watch['samples'][-1]['tf_ns']-watch['samples'][0]['tf_ns']
    out={}
    for key,event in [('failed',action),('successful_control',reference)]:
        samples=event['loaded_transfer_watch']['samples']
        end=samples[0]['tf_ns']+t
        rows=[r for r in samples if end-300_000_000<=r['tf_ns']<=end]
        out[key]=window_metrics(rows)
        if key=='failed':
            path,=case.glob('*/carry_contacts.json')
            raw=read(path)
            require(sha(path)==failure['carry_contact_observer']['trace_sha256']
                    and not carry_contact_window.readback_errors(raw,failure['pipeline_result']),'contact window replay failed')
            window,=[w for w in raw['windows'] if w['goal_uuid']==event['goal_uuid']]
            counts=dict(packets=0,bilateral=0,other_target_pairs=0)
            for packet in window['packets']:
                data=packet['data'];stamp=data['header']['stamp']
                ns=stamp['sec']*10**9+stamp['nanosec']
                if not rows[0]['tf_ns']<=ns<=rows[-1]['tf_ns']:continue
                counts['packets']+=1
                links=set()
                for c in data['contacts']:
                    names=[c[k]['name'] for k in ('collision1','collision2')]
                    if 'target_cube::target_link::collision' not in names:continue
                    other=names[1-names.index('target_cube::target_link::collision')]
                    if other.startswith('panda::panda_leftfinger::'):links.add('L')
                    elif other.startswith('panda::panda_rightfinger::'):links.add('R')
                    else:counts['other_target_pairs']+=1
                counts['bilateral']+=int(len(links)==2)
            require(counts['packets']>0,'no overlapping stamped contact packets')
            out[key]['contact_messages']=counts
    return dict(policy='center_trigger_closing_axis_v1',elapsed_from_preflight_s=t*1e-9,**out,
                failed_sha256=sha(case/'result.json'),control_sha256=sha(control/'result.json'),
                qualification=False,force_or_slip_cause_verified=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('case','control','control-manifest','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT/'artifacts/runs'):
        parser.error('fresh local output required')
    result=analyze(args.case,args.control,args.control_manifest)
    atomic(args.output,result)
    print(result)
