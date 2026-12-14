"""Bounded passive raw contact receipts for an owned simulated carry action."""
from collections import deque
from copy import deepcopy
from hashlib import sha256
import json
from math import isfinite

from .calibration_contact_observer import encoded_message,raw_contact_summary
from .loaded_start_alignment import STEP as ALIGNMENT
from .loaded_hold_probe import STEP as HOLD
from .carry_prefix_join import STEP as JOIN
from .carry_prefix_execution import STEP as FROZEN
from .carry_contact_prefix import Prefix, STAGE as PREFIX_STAGE

LEGACY_POLICY='carry_contact_window_v1'
PREVIOUS_POLICY='carry_contact_window_v2'
FIRST_HOLD_POLICY='carry_contact_window_v3'
POLICY='carry_contact_window_v4'
STAGES=(ALIGNMENT,JOIN,'ompl_to_pre_place',FROZEN)
LEGACY_SPEC=dict(before_s=.75,after_s=.25,retention_s=3.,close_grace_s=.4,maximum_packets=512,
          maximum_bytes=16777216,minimum_packets_each_side=3,
          acquisition_stamps_invented=False,world_wrench_frame_assumed=False,controller_commanded=False)
PREVIOUS_SPEC=dict(LEGACY_SPEC,maximum_packets=1024,capacity_policy='evict_oldest_with_window_coverage_v1')
FIRST_HOLD_SPEC=dict(PREVIOUS_SPEC,stationary_hold_reference='observed_hold_midpoint_v1')
SPEC=dict(FIRST_HOLD_SPEC,stationary_hold_maximum_packets=2048,stationary_hold_maximum_bytes=50331648,
          stationary_hold_close_grace_s=0.)


def capacity(spec,stage):
    if stage==HOLD and 'stationary_hold_maximum_packets' in spec:
        return spec['stationary_hold_maximum_packets'],spec['stationary_hold_maximum_bytes']
    return spec['maximum_packets'],spec['maximum_bytes']


def canonical(value):
    return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')


def action_window(action):
    accepted=action['accepted_monotonic_s']
    if accepted is None:return None
    watch=action['loaded_transfer_watch']
    trigger=watch['trigger']
    label='watch_trigger' if trigger else 'action_terminal'
    center=trigger['monotonic_s'] if trigger else action['completed_monotonic_s']
    if (not all(isinstance(x,(int,float)) and isfinite(x) for x in (accepted,center))
            or not 0<=accepted<=center):
        raise ValueError('invalid owned action clocks')
    return dict(stage=action['stage'],goal_uuid=deepcopy(action['goal_uuid']),center_kind=label,center_s=center,
                start_s=max(accepted,center-SPEC['before_s']),end_s=center+SPEC['after_s'])


def expected_windows(task, *, include_hold):
    expected=[action_window(event) for event in task.get('arm_action_deadline_events',[])
              if event['stage'] in STAGES and 'loaded_transfer_watch' in event and event['accepted_monotonic_s'] is not None]
    if include_hold:
        for audit in task.get('loaded_reverse_execution_audits',[]):
            hold=audit.get('stationary_hold')
            if not hold or hold['started_monotonic_s'] is None:continue
            start,end=hold['started_monotonic_s'],hold['completed_monotonic_s']
            if not 0<=start<=end:raise ValueError('stationary hold receipt window clocks differ')
            expected.append(dict(stage=HOLD,goal_uuid=None,center_kind='stationary_hold_midpoint',
                center_s=(start+end)/2,start_s=start,end_s=end,source_event_sequence=hold['source_event_sequence']))
    return sorted(expected,key=lambda window:window['center_s'])


def packet_summary(packets,window):
    summary=raw_contact_summary(dict(packets=packets))
    center=window['center_s']
    summary.update(before_packets=sum(row['receipt_monotonic_s']<center for row in packets),
        after_packets=sum(row['receipt_monotonic_s']>=center for row in packets),
        packets_with_positions=sum(any(c.get('positions') for c in row['data']['contacts']) for row in packets),
        packets_with_normals=sum(any(c.get('normals') for c in row['data']['contacts']) for row in packets),
        packets_with_depths=sum(any(c.get('depths') for c in row['data']['contacts']) for row in packets))
    return summary


class Capture:
    def __init__(self):
        self.buffers={}
        self.active_stage=None
        self.prefix=Prefix()

    def stage(self,stage,mode,now):
        starts=stage in STAGES and mode=='executing' or stage==HOLD and mode=='observing'
        if stage==self.active_stage and starts:return
        if self.active_stage:
            grace=SPEC['stationary_hold_close_grace_s'] if self.active_stage==HOLD else SPEC['close_grace_s']
            self.buffers[self.active_stage]['close_s']=now+grace
            self.active_stage=None
        if not starts:return
        if stage in self.buffers:
            self.buffers[stage]['errors'].append('owned stage observed more than once')
            return
        self.buffers[stage]=dict(stage=stage,rows=deque(),bytes=0,close_s=None,errors=[],
                                 time_evictions=0,capacity_evictions=0,last_evicted_s=None)
        self.active_stage=stage

    def open_buffers(self,now):
        return [value for value in self.buffers.values() if not value['errors']
                and (value['close_s'] is None or now<=value['close_s'])]

    def observe(self,message,now,ros_ns):
        buffers=self.open_buffers(now)
        if not buffers:return
        try:
            if not isfinite(now) or now<0 or type(ros_ns) is not int or ros_ns<=0:
                raise ValueError('invalid contact receipt clocks')
            packet=dict(stream='contacts',receipt_monotonic_s=now,receipt_ros_ns=ros_ns,data=encoded_message(message))
            size=len(canonical(packet))
            if self.active_stage==PREFIX_STAGE:self.prefix.observe(packet)
            for value in buffers:
                maximum_packets,maximum_bytes=capacity(SPEC,value['stage'])
                if size>maximum_bytes:
                    value['errors'].append('single contact packet exceeds stage capacity');continue
                rows=value['rows']
                if rows and now<rows[-1][0]['receipt_monotonic_s']:
                    value['errors'].append('contact receipt clock moved backwards');continue
                def evict(reason):
                    removed,bytes_used=rows.popleft()
                    value['bytes']-=bytes_used;value[reason+'_evictions']+=1
                    value['last_evicted_s']=removed['receipt_monotonic_s']
                while rows and now-rows[0][0]['receipt_monotonic_s']>SPEC['retention_s']:evict('time')
                while len(rows)>=maximum_packets or value['bytes']+size>maximum_bytes:evict('capacity')
                rows.append((packet,size));value['bytes']+=size
        except (ValueError,KeyError,TypeError,OverflowError) as error:
            for value in buffers:value['errors'].append(str(error))

    def report(self,task,now):
        windows=[]
        for window in expected_windows(task or {},include_hold=True):
            buffer=self.buffers.get(window['stage'])
            errors=buffer['errors'][:] if buffer else ['executing stage receipt missing']
            coverage={key:buffer[key] if buffer else (None if key=='last_evicted_s' else 0)
                      for key in ('time_evictions','capacity_evictions','last_evicted_s')}
            if coverage['last_evicted_s'] is not None and coverage['last_evicted_s']>=window['start_s']:
                errors.append('retained window overlaps evicted contact receipts')
            packets=[row for row,_ in buffer['rows']
                     if window['start_s']<=row['receipt_monotonic_s']<=window['end_s']] if buffer else []
            summary=packet_summary(packets,window)
            if now<window['end_s']:errors.append('after window incomplete at finalization')
            if min(summary['before_packets'],summary['after_packets'])<SPEC['minimum_packets_each_side']:
                errors.append('insufficient contact packets on one side of action reference')
            windows.append(dict(**window,packets=deepcopy(packets),summary=summary,coverage=coverage,
                                packets_sha256=sha256(canonical(packets)).hexdigest(),errors=errors))
        return dict(policy=POLICY,spec=deepcopy(SPEC),completed_monotonic_s=now,windows=windows,
                    contact_frame_verified=False,transferred_world_torque_verified=False,
                    execution_modified=False,qualification=False)


def readback_errors(value,task):
    try:
        legacy=value['policy']==LEGACY_POLICY
        spec={LEGACY_POLICY:LEGACY_SPEC,PREVIOUS_POLICY:PREVIOUS_SPEC,FIRST_HOLD_POLICY:FIRST_HOLD_SPEC,
              POLICY:SPEC}.get(value['policy'])
        if (spec is None or value['spec']!=spec or value['contact_frame_verified'] is not False
                or value['transferred_world_torque_verified'] is not False or value['execution_modified'] is not False
                or value['qualification'] is not False):
            raise ValueError('contact window scope differs')
        includes_hold=value['policy'] in (FIRST_HOLD_POLICY,POLICY)
        expected=expected_windows(task,include_hold=includes_hold)
        if task.get('loaded_hold_probe_policy','none')!='none' and not includes_hold:
            raise ValueError('stationary hold requires the new contact window scope')
        if len(value['windows'])!=len(expected):raise ValueError('contact window action coverage differs')
        for window,anchor in zip(value['windows'],expected):
            if any(window[key]!=item for key,item in anchor.items()):raise ValueError('contact window action binding differs')
            rows=window['packets']
            maximum_packets,maximum_bytes=capacity(spec,anchor['stage'])
            if (len(rows)>maximum_packets or sha256(canonical(rows)).hexdigest()!=window['packets_sha256']
                    or sum(len(canonical(row)) for row in rows)>maximum_bytes):
                raise ValueError('contact window packet binding or size differs')
            if not legacy:
                coverage=window['coverage'];evicted=coverage['last_evicted_s']
                counts=[coverage[key] for key in ('time_evictions','capacity_evictions')]
                if (any(type(count) is not int or count<0 for count in counts)
                        or bool(sum(counts))!=(evicted is not None)
                        or evicted is not None and (not 0<=evicted<window['start_s']
                            or rows and evicted>rows[0]['receipt_monotonic_s'])):
                    raise ValueError('contact window eviction coverage differs or is incomplete')
            previous=window['start_s']
            for row in rows:
                if (not previous<=row['receipt_monotonic_s']<=window['end_s'] or row['stream']!='contacts'
                        or type(row['receipt_ros_ns']) is not int or row['receipt_ros_ns']<=0
                        or encoded_message(row['data'])!=row['data']):
                    raise ValueError('contact window packet receipt or raw data differs')
                previous=row['receipt_monotonic_s']
            if packet_summary(rows,anchor)!=window['summary']:raise ValueError('contact window summary differs')
            if (window['errors'] or not isfinite(value['completed_monotonic_s']) or value['completed_monotonic_s']<window['end_s']
                    or min(window['summary']['before_packets'],window['summary']['after_packets'])<SPEC['minimum_packets_each_side']):
                raise ValueError('contact window incomplete: '+str(window['errors']))
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['carry contact window: '+str(error)]
