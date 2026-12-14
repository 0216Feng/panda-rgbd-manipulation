"""Bounded read-only Gazebo pose diagnostics, never a perception/control input."""
from math import isfinite
import json
import re


class PhysicalPoseTrace:
    def __init__(self, maximum_samples=12000, minimum_interval_ns=50000000):
        if type(maximum_samples) is not int or maximum_samples < 1 or minimum_interval_ns < 1:
            raise ValueError('invalid physical trace bounds')
        self.maximum_samples = maximum_samples
        self.minimum_interval_ns = minimum_interval_ns
        self.received_samples = 0
        self.capacity_drops = 0
        self.invalid_samples = 0
        self.samples = []

    def observe(self, position, quaternion, ros_ns, steady_ns, system_ns):
        self.received_samples += 1
        if (len(position) != 3 or len(quaternion) != 4 or
                any(not isfinite(v) for v in (*position,*quaternion)) or
                any(type(v) is not int or v < 0 for v in (ros_ns,steady_ns,system_ns))):
            self.invalid_samples += 1
            return
        if self.samples and steady_ns < self.samples[-1]['receipt_steady_ns']:
            self.invalid_samples += 1
            return
        if self.samples and steady_ns-self.samples[-1]['receipt_steady_ns'] < self.minimum_interval_ns:
            return
        if len(self.samples) >= self.maximum_samples:
            self.capacity_drops += 1
            return
        self.samples.append(dict(position=list(position),quaternion=list(quaternion),
            receipt_ros_ns=ros_ns,receipt_steady_ns=steady_ns,receipt_system_ns=system_ns))

    def as_dict(self):
        return dict(schema_version=1,policy='gazebo_physical_pose_trace_v1',
            source='configured Gazebo target Pose bridge',pose_message_has_header=False,
            coordinate_frame_assumption='world, as configured by the existing bridge',
            receipt_timestamps_are_acquisition_stamps=False,execution_modified=False,
            used_for_perception_or_control=False,received_samples=self.received_samples,
            retained_samples=len(self.samples),capacity_drops=self.capacity_drops,
            invalid_samples=self.invalid_samples,maximum_samples=self.maximum_samples,
            minimum_interval_ns=self.minimum_interval_ns,samples=self.samples)


def trace_errors(value):
    try:
        if (value['policy'] != 'gazebo_physical_pose_trace_v1' or value['schema_version'] != 1
                or value['pose_message_has_header'] is not False
                or value['receipt_timestamps_are_acquisition_stamps'] is not False
                or value['execution_modified'] is not False or value['used_for_perception_or_control'] is not False
                or value['invalid_samples'] != 0 or value['capacity_drops'] != 0):
            raise ValueError('trace provenance or complete finite sample scope differs')
        samples = value['samples']
        if len(samples) < 2 or len(samples) != value['retained_samples'] or len(samples) > value['maximum_samples']:
            raise ValueError('physical pose trace is incomplete')
        previous = None
        for sample in samples:
            p,q = sample['position'],sample['quaternion']
            times = [sample[key] for key in ('receipt_ros_ns','receipt_steady_ns','receipt_system_ns')]
            if (len(p)!=3 or len(q)!=4 or any(not isfinite(v) for v in (*p,*q))
                    or not isfinite(sum(v*v for v in q)) or sum(v*v for v in q)<=1e-18
                    or any(type(t) is not int or t<0 for t in times)):
                raise ValueError('physical pose sample is malformed')
            if previous is not None and times[1]-previous < value['minimum_interval_ns']:
                raise ValueError('physical pose receipt ordering differs')
            previous=times[1]
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['physical pose trace: '+str(error)]


def trace_file_errors(path):
    try:
        return trace_errors(json.loads(path.read_text()))
    except (OSError,ValueError,TypeError) as error:
        return ['physical pose trace file: '+str(error)]


def tilt_timeline(value, log_text, maximum_tilt_deg=15.):
    from .gazebo_pick_validator import upright_tilt_degrees
    errors=trace_errors(value)
    if errors:
        raise ValueError('; '.join(errors))
    if not isfinite(maximum_tilt_deg) or not 0 < maximum_tilt_deg < 180:
        raise ValueError('invalid diagnostic tilt limit')
    events=[]
    pattern=re.compile(r'\[(\d+)\.(\d{1,9})\]\s+\[(gazebo_pick_pipeline|mtc_manipulation_smoke|mtc_plan_smoke)\]: (.*)')
    for line in log_text.splitlines():
        match=pattern.search(line)
        if not match:
            continue
        text=match.group(4)
        if not text.startswith(('Executing','Planning','Opening','Closing','Gripper','Released','Returning','Moving')):
            continue
        stamp=int(match.group(1))*1000000000+int(match.group(2).ljust(9,'0'))
        events.append(dict(system_ns=stamp,text=text[:240]))
    events.sort(key=lambda event:event['system_ns'])
    first=None
    maximum=0.
    for i,sample in enumerate(value['samples']):
        tilt=upright_tilt_degrees(tuple(sample['quaternion']))
        maximum=max(maximum,tilt)
        if first is None and tilt>maximum_tilt_deg:
            preceding=[event for event in events if event['system_ns']<=sample['receipt_system_ns']]
            event=preceding[-1] if preceding else None
            first=dict(sample_index=i,tilt_deg=tilt,pose=sample,
                preceding_related_log=event,
                receipt_log_gap_s=(sample['receipt_system_ns']-event['system_ns'])*1e-9 if event else None)
    return dict(policy='physical_tilt_receipt_diagnostic_v1',sample_count=len(value['samples']),
        maximum_tilt_deg=maximum,diagnostic_limit_deg=maximum_tilt_deg,first_over_limit=first,
        correlation='receipt/system-log time only; not acquisition time or collision causality',
        last_sample=value['samples'][-1],execution_modified=False,historical_verdicts_modified=False)
