"""Read-only review of the two private settling studies and the sampled free-finger model."""
import argparse
import cmath
from hashlib import sha256
import json
from math import exp, sqrt
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.passive_joint_window import evaluate
from panda_manipulation.resumable_experiment import atomic,read

CASES=['6874255e9f5c321890c75453ac3ba20b1d1310a2','689c2b0461e2f39f7b72c68b5d02928826a03470']


def check(ok,reason):
    if not ok:raise ValueError(reason)


def model(commit):
    files={}
    def source(name):
        data=subprocess.check_output(['git','-c',f'safe.directory={ROOT}','-C',str(ROOT),'show',commit+':'+name])
        files[name]=sha256(data).hexdigest();return data
    cfg=yaml.safe_load(source('src/panda_manipulation/config/gazebo_controllers.yaml'))
    robot=ET.fromstring(source('src/panda_manipulation/urdf/panda_balanced.urdf.xacro'))
    dt=1./cfg['controller_manager']['ros__parameters']['update_rate']
    gains=cfg['panda_hand_controller']['ros__parameters']['gains']
    axes=[]
    for name in ('panda_finger_joint1','panda_finger_joint2'):
        j=robot.find(f"joint[@name='{name}']")
        link=j.find('child').attrib['link'];m=float(robot.find(f"link[@name='{link}']/inertial/mass").attrib['value'])
        b=float(j.find('dynamics').attrib['damping']);p=gains[name]['p'];d=gains[name]['d']
        check(gains[name]['i']==0. and m>0 and b>0 and p>0,'unexpected finger plant')
        # Free axis m*q'' + b*q' = u. Hold PD force from the sample for the full period.
        e=exp(-dt*b/m);a=(1-e)*m/b;bx=(dt-a)/b;bv=(1-e)/b
        def radius(kd):
            a11,a12,a21,a22=1-bx*p,a-bx*kd,-bv*p,e-bv*kd
            tr=a11+a22;det=a11*a22-a12*a21;delta=cmath.sqrt(tr*tr-4*det)
            return max(abs((tr+delta)/2),abs((tr-delta)/2))
        naive=2*sqrt(m*p)-b
        axes.append(dict(joint=name,mass_kg=m,viscous_Ns_m=b,kp_N_m=p,kd_Ns_m=d,
                         configured_sampled_radius=radius(d),continuous_critical_kd_Ns_m=naive,
                         naive_sampled_radius=radius(naive)))
    return dict(commit=commit,period_s=dt,axes=axes,git_files_sha256=files,
        scope='Nominal unsaturated free axis, fixed palm, zero-order-held force. Not a contact solver, actual closed-loop pole measurement or a new gain recommendation.')


def audit():
    data=[]
    for commit in CASES:
        d=ROOT/'artifacts/runs'/('center_passive_window_'+commit[:10]);r=read(d/'diagnostic.json')
        result=d/'python/result.json';raw=read(result)
        side,=(d/'python').glob('trial_001_telemetry_*/passive_joint_window.json');w=read(side)
        check(r['source_commit']==read(d/'plan.json')['source_commit']==commit
              and sha256(result.read_bytes()).hexdigest()==r['result_sha256']
              and sha256(side.read_bytes()).hexdigest()==r['passive_sha256'],'source or raw bytes differ')
        check(read(d/'source/result.json')['snapshot_id']==read(d/'python/experiment_config.json')['controlled_target_snapshot']['snapshot_id']==r['snapshot_id'],
              'input binding differs')
        for key in ('source','python'):
            s=read(d/(key+'-supervisor.json'))
            check(s['return_code']==0 and not s['cancelled'] and s['producer_result_present']
                  and s['cleanup']==dict(actions=[],remaining=[],forced=False,visibility_error=None),'unverified supervision')
        check(raw['strict_shutdown_verified'] and raw['physical_row']['home_feedback']['final_state']=='SUCCESS'
              and raw['final_state']==raw['physical_row']['final_state']==w['task_state']=='SUCCESS'
              and not r['named_failure_reproduced'] and r['formal_slots']==0,'changed physical evidence')
        outcome=evaluate(w)
        check(outcome==w['outcome']==r['passive_outcome'],'window replay differs')
        item=dict(commit=commit,snapshot_id=r['snapshot_id'],capture_sha256=r['result_sha256'],
                  stream_sha256=r['passive_sha256'],anchor=w['anchor'],outcome=outcome,
                  formal_slots=0,strict_shutdown=True,home_verified=True,physical_state=raw['final_state'],
                  physical={k:raw['physical_row'][k] for k in ('lift_delta_m','place_error_m','final_tilt_deg')})
        if w['anchor']:
            rows={k:[v for v in w[k] if w['start_ns']<=v['wall']<=w['end_ns']] for k in ('joints','contacts')}
            item.update(idle=w['idle'],counts={k:len(vals) for k,vals in rows.items()},stream_counts=w['counts'])
        data.append(item)
    check(data[0]['outcome']['observation']=='insufficient' and data[1]['anchor']=='uncommanded_reference',
          'not the retained studies')
    return dict(studies=data,actual_refusal_windows=0,model=model(CASES[-1]),
                decision='No post-refusal recovery proven. No retry, gain change or wider gate; no further identical batch.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path)
    a=p.parse_args();review=audit()
    if a.output:atomic(a.output,review)
    print(json.dumps(review,allow_nan=False))
