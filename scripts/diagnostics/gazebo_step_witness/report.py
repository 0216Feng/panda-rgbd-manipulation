"""Validate closed witness traces and align exact Gazebo stamps to a DDS refusal."""
import argparse
import csv
import json
from pathlib import Path

LANES=('world_step','gazebo_contact_receipt')
LIMIT=262144
HEADER=['lane','index','sim_ns','steady_ns','system_ns']


def load(path,expected_pid=None,*,monotonic_diagnostic=False):
    lanes={lane:{} for lane in LANES}
    previous={}
    footer=None
    count=0
    host_clock_steps=[]
    with path.open(newline='') as stream:
        reader=csv.reader(stream)
        if next(reader,None)!=HEADER:raise ValueError('unexpected SDK trace header')
        for lane,*fields in reader:
            if footer is not None:raise ValueError('data after SDK trace footer')
            if lane=='#status':
                footer=list(map(int,fields))
                continue
            count+=1
            if lane not in lanes or count>2*LIMIT or len(lanes[lane])>=LIMIT:
                raise ValueError('unknown lane or trace capacity exceeded')
            index,sim,steady,system=sample=tuple(map(int,fields))
            p=previous.get(lane)
            if (index<=0 or sim<0 or min(steady,system)<=0 or
                    (p and (index!=p[0]+1 or sim<=p[1] or steady<=p[2]))):
                raise ValueError('non-contiguous or unordered '+lane)
            if p and system<=p[3]:
                if not monotonic_diagnostic:raise ValueError('non-contiguous or unordered '+lane)
                host_clock_steps.append(dict(lane=lane,previous_sim_ns=p[1],following_sim_ns=sim,
                    steady_delta_ns=steady-p[2],system_delta_ns=system-p[3]))
            previous[lane]=sample
            lanes[lane][sim]=(index,steady,system)
    if footer is None:raise ValueError('SDK trace did not close')
    pid,subscribed,steps,steps_dropped,contacts,contacts_dropped,invalid_stamp=footer
    if (pid<=0 or (expected_pid is not None and pid!=expected_pid) or subscribed!=1
            or steps!=len(lanes[LANES[0]]) or contacts!=len(lanes[LANES[1]])
            or min(steps,contacts)<2 or steps_dropped or contacts_dropped or invalid_stamp):
        raise ValueError('SDK trace incomplete, invalid or not from the owned PID')
    summary=dict(sdk_pid=pid,world_steps=steps,contact_receipts=contacts,closed=True)
    if monotonic_diagnostic:
        summary.update(host_clock_steps=host_clock_steps,dds_publication_comparison=False,formal_slots=0)
    return lanes,summary


def align(lanes,refusal,*,monotonic_diagnostic=False):
    if (refusal['policy']!='held_contact_publication_gap_replay_v1'
            or refusal['controller_commanded'] is not False or refusal['threshold_ns']!=50000000):
        raise ValueError('expected a retained no-dispatch contact refusal')
    a,b=refusal['contact_anchors']
    lo,hi=a['stamp_ns'],b['stamp_ns']
    aligned={}
    for lane,rows in lanes.items():
        first,last=rows.get(lo),rows.get(hi)
        if first is None or last is None or last[0]!=first[0]+1:
            raise ValueError('missing exact adjacent Gazebo anchors: '+lane)
        aligned[lane]=dict(simulation_delta_ns=hi-lo,steady_delta_ns=last[1]-first[1],
                           first_index=first[0],following_index=last[0])
        if not monotonic_diagnostic:aligned[lane]['system_delta_ns']=last[2]-first[2]
    values=refusal['clocks']
    if (hi-lo!=values['simulation_delta_ns'] or hi-lo!=1000000
            or b['source_time_ns']-a['source_time_ns']!=values['dds_publication_delta_ns']
            or b['wall_ns']-a['wall_ns']!=values['reader_receipt_delta_ns']
            or values['reader_receipt_delta_ns']<=refusal['threshold_ns']):
        raise ValueError('retained contact clocks do not bind the refusal')
    limit=refusal['threshold_ns']
    divergence='reader_gap_without_monotonic_native_gap' if monotonic_diagnostic else 'reader_receipt_only_gap_observed'
    candidates=[('world_step',aligned['world_step']['steady_delta_ns']),
                ('gazebo_native_receipt',aligned['gazebo_contact_receipt']['steady_delta_ns'])]
    if not monotonic_diagnostic:candidates.append(('dds_publication',values['dds_publication_delta_ns']))
    for lane,delta in candidates:
        if delta>limit:
            divergence=lane+'_gap_observed'
            break
    return dict(aligned=aligned,first_observed_gap=divergence,
                scope='clock evidence only; not a physical root cause or evidence of contact inside the gap')


def accepted_windows(lanes,task,*,include_dds=True):
    """Summarize only sealed contact intervals with exact anchors in both native lanes."""
    from panda_manipulation.held_dispatch import readback_errors
    errors=readback_errors(task)
    if task.get('final_state')!='SUCCESS' or not task.get('enable_held_dispatch') or errors:
        raise ValueError('expected independently replayable complete held dispatch: '+'; '.join(errors))
    comparisons=[]
    observed_pairs=set()
    for event in task['arm_timing_events']:
        hold=event.get('late_held_dispatch')
        if not hold or hold['status']!='READY' or event.get('controller_commanded') is not True:continue
        raw=hold['raw']
        rows=[r for r in raw['contacts'] if hold['evidence']['began_ns']<=r['wall_ns']<=raw['read_ns']]
        values=[]
        anchors=[]
        for a,b in zip(rows,rows[1:]):
            lo,hi=a['stamp_ns'],b['stamp_ns']
            intervals={}
            for lane,stream in lanes.items():
                first,last=stream.get(lo),stream.get(hi)
                if first is None or last is None or last[0]<=first[0]:
                    raise ValueError('missing exact clock anchors in '+event['step']+': '+lane)
                intervals[lane]=last[1]-first[1]
            if include_dds:intervals['dds_publication']=b['source_time_ns']-a['source_time_ns']
            values.append(dict(intervals,reader_receipt=b['wall_ns']-a['wall_ns']))
            anchors.append(dict(previous_stamp_ns=lo,following_stamp_ns=hi,
                                previous_sequence=a['sequence'],following_sequence=b['sequence']))
            observed_pairs.add((lo,hi))
        if not values:raise ValueError('sealed window has no comparable contact interval')
        peak=max(range(len(values)),key=lambda i:values[i]['reader_receipt'])
        comparisons.append(dict(step=event['step'],interval_count=len(values),
            maxima_ns={key:max(r[key] for r in values) for key in values[0]},
            reader_peak_edge=dict(anchors[peak],deltas_ns=values[peak])))
    if not comparisons:raise ValueError('empty sealed held windows')
    global_counts={}
    long_edges=[]
    for lane,stream in lanes.items():
        timeline=list(stream.items())
        gaps=[(a[0],b[0],b[1][1]-a[1][1]) for a,b in zip(timeline,timeline[1:])]
        global_counts[lane]=dict(maximum_gap_ns=max(row[2] for row in gaps),
            over_50ms=sum(row[2]>50000000 for row in gaps),
            over_50ms_in_aligned_windows=sum(row[2]>50000000 and row[:2] in observed_pairs for row in gaps))
        long_edges.append({row[:2] for row in gaps if row[2]>50000000})
    return dict(windows=comparisons,whole_trace=global_counts,common_native_edges_over_50ms=len(set.intersection(*long_edges)),
                scope='timing comparison for accepted windows, not a matched replay of the earlier refused interval')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('trace',type=Path);p.add_argument('--sdk-pid',type=int)
    modes=p.add_mutually_exclusive_group()
    modes.add_argument('--refusal',type=Path)
    modes.add_argument('--completed-result',type=Path)
    p.add_argument('--monotonic-diagnostic',action='store_true',help='report native monotonic durations, not DDS system-clock intervals')
    a=p.parse_args()
    if a.monotonic_diagnostic and (a.completed_result is None or a.sdk_pid is None):
        p.error('monotonic analysis requires the owned PID and a completed diagnostic result')
    lanes,summary=load(a.trace,a.sdk_pid,monotonic_diagnostic=a.monotonic_diagnostic)
    if a.refusal:summary.update(align(lanes,json.loads(a.refusal.read_text())))
    if a.completed_result:
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'src/panda_manipulation'))
        record=json.loads(a.completed_result.read_text())
        if a.monotonic_diagnostic:
            sdk=record.get('selected_sensor_runtime',{}).get('observed_sdk',{}).get('identity',{})
            if sdk.get('pid')!=a.sdk_pid or record.get('strict_shutdown_verified') is not True:
                p.error('completed capture must verify the owned SDK and clean exit')
        summary.update(accepted_windows(lanes,record['pipeline_result'],include_dds=not a.monotonic_diagnostic))
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
