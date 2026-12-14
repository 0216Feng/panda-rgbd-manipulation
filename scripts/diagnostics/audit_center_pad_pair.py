"""Independently read matched geometry, physical verdicts and source-stamped contacts."""
import argparse
import csv
from math import isfinite
from math import degrees
from pathlib import Path
from audit_center_prefix import capture, geometry
from compare_center_contact_support import motion
from audit_ranked_pregrasp_pair import require,read,sha
from panda_manipulation import carry_contact_window
from panda_manipulation.carry_contact_prefix import Prefix,window
from panda_manipulation.resumable_experiment import atomic
from run_center_pad_pair import CASES,ROOT,grade


def report(root):
    spec=read(root/'pair.json');summary=read(root/'summary.json')
    require(spec['policy']=='paired_center_pad_shift_order_control_v2' and spec['case_order']==list(CASES)
            and not spec['qualification'] and not summary['qualification'],'different pair')
    data={}
    for order,case in enumerate(CASES):
        row=grade(root,case,spec['runtime']['source_commit'])
        require(row==summary['cases'][order]==read(root/case/'grade.json'),'physical grade changed')
        folder=root/case/'ranked';raw=read(folder/'result.json');t=raw['pipeline_result']
        out=dict(grade=row,contacts_available=False);data[case]=out
        # Lift telemetry is separate from the carry watch, including for an unsent transfer.
        trace,=folder.glob('*/samples.csv')
        with trace.open(newline='') as stream:
            lift=[r for r in csv.DictReader(stream) if r['stage']=='cartesian_lift' and r['mode']=='executing'
                  and r['rotation_status']=='valid' and r['rotation_elevated']=='True']
        out['lift_observation']=dict(rows=len(lift),trace_sha256=sha(trace),
            max_sampled_relative_deg=max((float(r['rotation_relative_deg']) for r in lift),default=None),
            last_sampled_object_z_m=float(lift[-1]['rotation_object_z']) if lift else None,
            last_sampled_rise_m=float(lift[-1]['rotation_object_z'])-float(lift[-1]['rotation_initial_z']) if lift else None)
        if not row['carry']:continue
        _,e=capture(folder);samples=e['loaded_transfer_watch']['samples']
        end=samples[-1]['tf_ns']-samples[0]['tf_ns']
        prefix_file,=folder.glob('*/carry_contact_prefix.json');prefix=read(prefix_file)
        require(prefix['rows_sha256']==read(prefix_file.with_name('summary.json'))['carry_contact_prefix_rows_sha256'],
                'compact contact prefix changed')
        out.update(contacts_available=True,elapsed_from_preflight_s=end*1e-9,
                   peak_rotation_deg=degrees(row['carry'][0]['peak_rotation_rad']),early={})
        for label,(lo,hi) in [('initial',(.25,.55)),('matched',(1.094,1.394))]:
            lo,hi=(round(x*1e9) for x in (lo,hi))
            if end<hi:
                out['early'][label]=dict(observed=False,reason='carry ended before interval');continue
            points=window(prefix,e,lo,hi)
            out['early'][label]=dict(observed=True,geometry=geometry(points,samples),motion=motion(samples,lo,hi))
        if e['loaded_transfer_watch']['trigger'] and end>=300_000_000:
            raw_file,=folder.glob('*/carry_contacts.json');contacts=read(raw_file)
            require(raw['carry_contact_observer']['trace_sha256']==sha(raw_file) and
                    not carry_contact_window.readback_errors(contacts,t),'terminal contact identity differs')
            matching,=[w for w in contacts['windows'] if w['goal_uuid']==e['goal_uuid']]
            compact=Prefix()
            for pkt in matching['packets']:compact.observe(pkt)
            out['trigger_window']=dict(motion=motion(samples,end-300_000_000,end),
                geometry=geometry(window(compact.report(t),e,end-300_000_000,end),samples))
            # CSV fields are controller-state observations at recorder ticks, not contact wrenches.
            with trace.open(newline='') as stream:
                gripper=[r for r in csv.DictReader(stream) if r['stage']=='ompl_to_pre_place' and r['mode']=='executing'
                         and samples[-1]['tf_ns']-300_000_000<=round(float(r['timestamp_s'])*1e9)<=samples[-1]['tf_ns']]
            out['trigger_window']['hand_ticks']=len(gripper)
            if gripper:
                stats={}
                for name in ('reference','feedback','output'):
                    pair=[]
                    for index in (1,2):
                        values=[float(r[f'gripper_{name}_panda_finger_joint{index}']) for r in gripper]
                        require(all(isfinite(v) for v in values),'invalid controller telemetry')
                        pair.append([min(values),max(values)])
                    stats[name]=pair
                out['trigger_window']['hand_ranges']=stats
    return dict(snapshot_sha256=sha(root/'input/snapshot.json'),acquisition=sha(root/'source_grade.json'),
                cases=data,qualification=False,force_measured=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args()
    if a.output.exists() or not a.output.resolve().is_relative_to(ROOT/'artifacts/runs'):
        p.error('fresh local output required')
    result=report(a.root.resolve());atomic(a.output,result)
    for k,v in result['cases'].items():
        print(k,v['grade']['state'],v.get('peak_rotation_deg'),{n:r.get('geometry',{}).get('unweighted_gravity_lever_mm_p10_p50_p90')
             for n,r in v.get('early',{}).items()},flush=True)
