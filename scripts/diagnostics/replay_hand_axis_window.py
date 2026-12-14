"""Regrade the closed controlled-pulse diagnostic, independently of the driver exit status."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.pulse_settling_window import score
from panda_manipulation.resumable_experiment import atomic,read
from panda_manipulation.settling_disturbance import HAND_PROFILE,report as check_pulse


def require(ok,why):
    if not ok:raise ValueError(why)


def audit(root):
    plan=read(root/'plan.json');diag=read(root/'diagnostic.json')
    for stage in ('source','python'):
        cfg=read(root/stage/'experiment_config.json');receipt=read(root/(stage+'-supervisor.json'))
        require(cfg['source_commit']==plan['source_commit']==diag['source_commit'],'source mismatch')
        require(receipt['return_code']==0 and not receipt['cancelled'] and receipt['producer_result_present'] and
                receipt['cleanup']==dict(actions=[],remaining=[],forced=False,visibility_error=None),'unclean collector')
    result_path=root/'python/result.json';r=read(result_path);task=r['pipeline_result'];phys=r['physical_row']
    snap=read(root/'source/snapshot.json')['snapshot_id']
    require(snap==diag['snapshot_id']==read(root/'source/result.json')['snapshot_id']
            ==cfg['controlled_target_snapshot']['snapshot_id'],'different controlled input')
    require(r['strict_shutdown_verified'] and phys['final_state']==phys['home_feedback']['final_state']
            ==r['final_state']==task['final_state']=='SUCCESS','incomplete physical or home evidence')
    path,=(root/'python').glob('trial_001_telemetry_*/pulse_streams.json')
    raw=read(path)
    require(sha256(path.read_bytes()).hexdigest()==diag['streams_sha256'] and
            sha256(result_path.read_bytes()).hexdigest()==diag['result_sha256'],'raw capture bytes differ')
    pulse=check_pulse((root/'python/trial_001.log').read_text().splitlines(),task,HAND_PROFILE)
    require(pulse==r['settling_disturbance'] and pulse['injection_verified'] and
            pulse['reset_then_admitted'] and pulse['measured_motion_reset_observed'],'pulse/reset replay differs')
    observed=score(raw,task,pulse)
    require(observed==diag['outcome'] and observed['measured_finger_excursion'] and observed['no_new_task_commands'],
            'raw joint/contact/pose replay differs')
    start,end=observed['clear_ns'],observed['end_ns']
    contacts=[v for v in raw['contacts'] if start<=v['wall']<=end]
    post=[p for p in raw['poses'] if p['wall']>end]
    return dict(source_commit=diag['source_commit'],snapshot_id=snap,result_sha256=diag['result_sha256'],
                streams_sha256=diag['streams_sha256'],physical={k:phys[k] for k in ('lift_delta_m','place_error_m','final_tilt_deg')},
                home_verified=True,strict_shutdown_verified=True,formal_slots=0,phase='payload_settling',
                measured=observed,contact_samples=len(contacts),
                first_pose_after_end_ms=(post[0]['wall']-end)/1e6 if post else None,
                actual_settling_admitted_after_clear_ms=(task['payload_settling_events'][0]['completed_monotonic_s']-start/1e9)*1000,
                decision='A transient may settle; a delay is not admission. No exact endpoint pose or full contact continuity proof. No transfer-stage recovery or changed controller behavior validated.')


def plot(root,study,dest):
    from xml.etree import ElementTree as E
    from math import ceil
    path,=(root/'python').glob('trial_001_telemetry_*/pulse_streams.json')
    raw=read(path);v=study['measured'];start=v['clear_ns'];end=v['end_ns']
    rows={k:[s for s in raw[k] if start<=s['wall']<=end] for k in ('joints','contacts','poses')}
    svg=E.Element('svg',xmlns='http://www.w3.org/2000/svg',width='760',height='380',viewBox='0 0 760 380',
                  role='img',attrib={'aria-labelledby':'title desc'})
    E.SubElement(svg,'title',id='title').text='Finger speeds after clearing the hand-axis pulse'
    E.SubElement(svg,'desc',id='desc').text='Measured absolute speeds and observation times only. Payload settling, not transfer-stage admission.'
    def line(x,y,X,Y,color,**atts):
        E.SubElement(svg,'line',x1=str(x),x2=str(X),y1=str(y),y2=str(Y),stroke=color,attrib=atts)
    def text(x,y,s,size=14):
        E.SubElement(svg,'text',x=str(x),y=str(y),fill='#202930',attrib={'font-size':str(size),'font-family':'Arial, sans-serif'}).text=s
    def dot(x,y,c,left):
        E.SubElement(svg,'circle',cx=f'{x:.3f}',cy=f'{y:.3f}',r='4.2' if left else '2.2',
                     fill='none' if left else c,stroke=c,attrib={'stroke-width':'1.5' if left else '0.5'})
    E.SubElement(svg,'rect',width='760',height='380',fill='white')
    text(18,29,'Measured finger speed after pulse clear',22)
    text(18,54,'Payload settling, simulation only. Each dot is a joint-state sample; no interpolation.')
    top=max(4,2*ceil(max(max(map(abs,r['v'][7:])) for r in rows['joints'])*500))
    x=lambda ns:90+630*(ns-start)/(end-start)
    y=lambda speed:231-135*speed/top
    text(18,82,'mm/s')
    for val in (0,2,top):
        line(90,y(val),720,y(val),'#9c3339' if val==2 else '#c6cbce',**{'stroke-dasharray':'4 3'})
        text(54,y(val)+5,str(val))
    colors=['#126a79','#b44716']
    for i,label in enumerate(('Left finger','Right finger')):
        dot(475+125*i,78,colors[i],i==0);text(485+125*i,83,label)
    for row in rows['joints']:
        for i in range(2):dot(x(row['wall']),y(abs(row['v'][7+i])*1000),colors[i],i==0)
    for k,title,base in [('contacts','Contact',254),('poses','Pose',273)]:
        text(18,base+4,title,13)
        for row in rows[k]:line(x(row['wall']),base-4,x(row['wall']),base+4,'#495e50')
    line(90,288,720,288,'#555')
    for ms in (0,25,50,75,100,125,150):
        X=x(start+ms*1_000_000);line(X,288,X,293,'#555');text(X-8,310,str(ms),13)
    text(265,333,'Wall time since clear command (ms)')
    text(18,363,'Dashed red: 2 mm/s bound. Contact and pose ticks show receipts, not continuous physical contact.',13)
    with dest.open('xb') as f:E.ElementTree(svg).write(f,encoding='utf-8',xml_declaration=True)


def evidence_limits(raw,measured):
    start,end=measured['clear_ns'],measured['end_ns']
    rows={k:[r for r in raw[k] if start<=r['wall']<=end] for k in ('joints','contacts','poses')}
    stable=measured.get('stable_after_ms')
    after=[] if stable is None else [r for r in rows['poses'] if r['wall']>=start+round(stable*1e6)]
    return dict(last_receipt_before_end_ms={k:(end-v[-1]['wall'])/1e6 if v else None for k,v in rows.items()},
                new_pose_receipts_after_low_speed_criterion=len(after),contact_stream_identity_verified=measured['observation']=='stream_verified',
                permits_dispatch=False,scope='Evidence gaps, not a control policy. No pose is inferred between samples.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--output',type=Path)
    p.add_argument('--svg',type=Path)
    p.add_argument('--limits-output',type=Path)
    a=p.parse_args();study=audit(a.run)
    if a.output:atomic(a.output,study)
    if a.svg:plot(a.run,study,a.svg)
    if a.limits_output:
        raw,=(a.run/'python').glob('trial_001_telemetry_*/pulse_streams.json')
        atomic(a.limits_output,evidence_limits(read(raw),study['measured']))
    print(json.dumps(study,allow_nan=False))
