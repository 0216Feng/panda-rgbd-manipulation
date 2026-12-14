"""Receipt-aligned object/hand rotation diagnostics; no control or scene writes."""
from collections import deque, Counter
from math import acos, degrees, isfinite, sqrt
import csv
import json

from .geometry import Quaternion, quaternion_multiply
from .gazebo_pick_validator import upright_tilt_degrees

POLICY='receipt_aligned_payload_rotation_v1'
AXES=('x','y','z','w')


def unit_quaternion(value):
    if len(value)!=4 or any(type(v) not in (int,float) or not isfinite(v) for v in value):
        raise ValueError('rotation quaternion is malformed')
    norm=sqrt(sum(v*v for v in value))
    if not isfinite(norm) or abs(norm-1.)>1e-4:
        raise ValueError('rotation quaternion is not unit length')
    return tuple(v/norm for v in value)


def relative_quaternion(hand, obj):
    h=unit_quaternion(hand);o=unit_quaternion(obj)
    q=quaternion_multiply(Quaternion(-h[0],-h[1],-h[2],h[3]),Quaternion(*o))
    return unit_quaternion((q.x,q.y,q.z,q.w))


def rotation_distance_degrees(first, second):
    a=unit_quaternion(first);b=unit_quaternion(second)
    return degrees(2.*acos(min(1.,max(0.,abs(sum(x*y for x,y in zip(a,b)))))))


def rotation_fields():
    fields=['rotation_status','rotation_pose_sequence','rotation_pose_receipt_ros_ns',
        'rotation_pose_receipt_steady_ns','rotation_sample_ros_ns','rotation_sample_steady_ns',
        'rotation_tf_requested_ros_ns','rotation_tf_returned_ros_ns',
        'rotation_pose_ros_age_s','rotation_pose_receipt_age_s','rotation_contact_age_s',
        'rotation_contact_receipt_ros_ns','rotation_left_contact','rotation_right_contact',
        'rotation_contact_receipt_steady_ns','rotation_contact_receipt_age_s',
        'rotation_object_x','rotation_object_y','rotation_object_z','rotation_initial_z',
        'rotation_elevated','rotation_baseline_ready','rotation_world_tilt_deg',
        'rotation_relative_deg','rotation_hand_delta_deg','rotation_object_delta_deg']
    for prefix in ('rotation_object','rotation_hand','rotation_object_in_hand'):
        fields.extend(f'{prefix}_q{axis}' for axis in AXES)
    return fields


class PayloadRotationObserver:
    def __init__(self,maximum_age_s=.25,minimum_elevation_m=.02,maximum_rows=12000):
        if maximum_age_s!=.25 or minimum_elevation_m!=.02 or maximum_rows!=12000:
            raise ValueError('rotation diagnostic protocol differs')
        self.maximum_age_s=maximum_age_s
        self.minimum_elevation_m=minimum_elevation_m
        self.maximum_rows=maximum_rows
        self.poses=deque(maxlen=64)
        self.contacts=deque(maxlen=256)
        self.sequence=0
        self.last_used_sequence=-1
        self.initial_z=None
        self.baseline=None
        self.rows=[]
        self.rejections=Counter()
        self.invalid_inputs=0
        self.capacity_drops=0

    def pose(self,position,orientation,ros_ns,steady_ns):
        try:
            unit_quaternion(orientation)
            if len(position)!=3 or any(not isfinite(v) for v in position): raise ValueError('invalid pose position')
            if ros_ns==0 and self.sequence==0:
                self.rejections['startup_clock_unavailable']+=1
                return
            if any(type(t) is not int or t<=0 for t in (ros_ns,steady_ns)): raise ValueError('invalid pose receipt')
            if self.poses and (ros_ns<self.poses[-1]['ros_ns'] or steady_ns<=self.poses[-1]['steady_ns']):
                raise ValueError('pose receipt moved backwards')
        except (ValueError,TypeError,OverflowError):
            self.invalid_inputs+=1
            return
        if self.initial_z is None: self.initial_z=position[2]
        self.sequence+=1
        self.poses.append(dict(sequence=self.sequence,position=tuple(position),orientation=tuple(orientation),
                               ros_ns=ros_ns,steady_ns=steady_ns))

    def contact(self,left,right,ros_ns,steady_ns):
        if ros_ns==0 and self.sequence==0:
            self.rejections['startup_contact_clock_unavailable']+=1
            return
        if (type(left) is not bool or type(right) is not bool or
                any(type(t) is not int or t<=0 for t in (ros_ns,steady_ns)) or
                self.contacts and (ros_ns<self.contacts[-1]['ros_ns'] or steady_ns<=self.contacts[-1]['steady_ns'])):
            self.invalid_inputs+=1
            return
        self.contacts.append(dict(left=left,right=right,ros_ns=ros_ns,steady_ns=steady_ns))

    def reject(self,reason):
        self.rejections[reason]+=1
        return dict(rotation_status=reason)

    def select(self,latest_tf_ros_ns,now_ros_ns,now_steady_ns):
        if not 0<latest_tf_ros_ns<=now_ros_ns or (now_ros_ns-latest_tf_ros_ns)*1e-9>self.maximum_age_s:
            return None,self.reject('latest_tf_missing_future_or_stale')
        available=[p for p in self.poses if p['sequence']>self.last_used_sequence and p['ros_ns']<=latest_tf_ros_ns]
        if not available: return None,self.reject('no_new_receipt_aligned_pose')
        pose=available[-1]
        if not 0<=(now_ros_ns-pose['ros_ns'])*1e-9<=self.maximum_age_s or not 0<=(now_steady_ns-pose['steady_ns'])*1e-9<=self.maximum_age_s:
            return None,self.reject('pose_receipt_stale_or_future')
        return pose,None

    def observe(self,pose,hand_orientation,tf_returned_ros_ns,now_ros_ns,now_steady_ns):
        if len(self.rows)>=self.maximum_rows:
            self.capacity_drops+=1
            return self.reject('capacity_exceeded')
        try:
            hand=unit_quaternion(hand_orientation)
            if pose['sequence']<=self.last_used_sequence: raise ValueError('pose_reused')
            if tf_returned_ros_ns!=pose['ros_ns']: raise ValueError('tf_stamp_not_requested_receipt')
            if not 0<=(now_ros_ns-pose['ros_ns'])*1e-9<=self.maximum_age_s or not 0<=(now_steady_ns-pose['steady_ns'])*1e-9<=self.maximum_age_s:
                raise ValueError('pose_receipt_stale_or_future')
            relative=relative_quaternion(hand,pose['orientation'])
        except (ValueError,TypeError,KeyError,OverflowError) as error:
            return self.reject(str(error))
        self.last_used_sequence=pose['sequence']
        candidates=[c for c in self.contacts if c['ros_ns']<=pose['ros_ns'] and c['steady_ns']<=pose['steady_ns']]
        contact=candidates[-1] if candidates else None
        age=(pose['ros_ns']-contact['ros_ns'])*1e-9 if contact else None
        receipt_age=(pose['steady_ns']-contact['steady_ns'])*1e-9 if contact else None
        if contact is None or age>self.maximum_age_s or receipt_age>self.maximum_age_s:
            return self.reject('contact_receipt_missing_or_stale')
        elevated=pose['position'][2]-self.initial_z>=self.minimum_elevation_m
        if self.baseline is None and elevated and contact['left'] and contact['right']:
            self.baseline=dict(pose_sequence=pose['sequence'],object_orientation=pose['orientation'],
                               hand_orientation=hand,relative_orientation=relative,
                               ros_ns=pose['ros_ns'],steady_ns=pose['steady_ns'])
        row=dict(rotation_status='valid',rotation_pose_sequence=pose['sequence'],
            rotation_pose_receipt_ros_ns=pose['ros_ns'],rotation_pose_receipt_steady_ns=pose['steady_ns'],
            rotation_sample_ros_ns=now_ros_ns,rotation_sample_steady_ns=now_steady_ns,
            rotation_tf_requested_ros_ns=pose['ros_ns'],rotation_tf_returned_ros_ns=tf_returned_ros_ns,
            rotation_pose_ros_age_s=(now_ros_ns-pose['ros_ns'])*1e-9,
            rotation_pose_receipt_age_s=(now_steady_ns-pose['steady_ns'])*1e-9,
            rotation_contact_age_s=age,rotation_contact_receipt_ros_ns=contact['ros_ns'],
            rotation_contact_receipt_steady_ns=contact['steady_ns'],rotation_contact_receipt_age_s=receipt_age,
            rotation_object_x=pose['position'][0],rotation_object_y=pose['position'][1],rotation_object_z=pose['position'][2],
            rotation_initial_z=self.initial_z,
            rotation_left_contact=contact['left'],rotation_right_contact=contact['right'],
            rotation_elevated=elevated,rotation_baseline_ready=self.baseline is not None,
            rotation_world_tilt_deg=upright_tilt_degrees(pose['orientation']),
            rotation_relative_deg=None,rotation_hand_delta_deg=None,rotation_object_delta_deg=None)
        for prefix,q in (('rotation_object',pose['orientation']),('rotation_hand',hand),('rotation_object_in_hand',relative)):
            row.update({f'{prefix}_q{axis}':v for axis,v in zip(AXES,q)})
        if self.baseline is not None:
            row.update(rotation_relative_deg=rotation_distance_degrees(self.baseline['relative_orientation'],relative),
                rotation_hand_delta_deg=rotation_distance_degrees(self.baseline['hand_orientation'],hand),
                rotation_object_delta_deg=rotation_distance_degrees(self.baseline['object_orientation'],pose['orientation']))
        self.rows.append(row)
        return row

    def summary(self):
        lifted=[r for r in self.rows if r['rotation_elevated'] and r['rotation_baseline_ready']]
        bilateral=[r for r in lifted if r['rotation_left_contact'] and r['rotation_right_contact']]
        supported=[r for r in lifted if r['rotation_left_contact'] or r['rotation_right_contact']]
        maximum=lambda rows,key:max((r[key] for r in rows if r[key] is not None),default=None)
        return dict(policy=POLICY,source='Gazebo headerless Pose and measured robot TF',
            used_for_perception_or_control=False,execution_modified=False,
            alignment='TF at pose receipt ROS time, not acquisition-time synchronization',
            pose_message_has_header=False,maximum_receipt_age_s=self.maximum_age_s,
            target_frame_assumption='world, existing configured Pose bridge',initial_z=self.initial_z,
            minimum_baseline_elevation_m=self.minimum_elevation_m,baseline_rule='first bilateral elevated observation',
            baseline=self.baseline,valid_samples=len(self.rows),elevated_samples=len(lifted),
            bilateral_elevated_samples=len(bilateral),contact_supported_samples=len(supported),
            bilateral_elevated_ratio=len(bilateral)/len(lifted) if lifted else None,
            maximum_bilateral_relative_rotation_deg=maximum(bilateral,'rotation_relative_deg'),
            maximum_supported_relative_rotation_deg=maximum(supported,'rotation_relative_deg'),
            maximum_elevated_world_tilt_deg=maximum(lifted,'rotation_world_tilt_deg'),
            maximum_bilateral_hand_rotation_deg=maximum(bilateral,'rotation_hand_delta_deg'),
            rejections=dict(self.rejections),invalid_inputs=self.invalid_inputs,capacity_drops=self.capacity_drops,
            root_cause_verified=False,continuous_contact_or_collision_proof=False)


def rotation_summary_errors(value):
    try:
        if (value['policy']!=POLICY or value['execution_modified'] is not False
                or value['used_for_perception_or_control'] is not False
                or value['pose_message_has_header'] is not False or value['root_cause_verified'] is not False
                or value['maximum_receipt_age_s']!=.25 or value['minimum_baseline_elevation_m']!=.02
                or value['invalid_inputs']!=0 or value['capacity_drops']!=0):
            raise ValueError('rotation diagnostic provenance or finite scope differs')
        if value['baseline'] is None or value['bilateral_elevated_samples']<20:
            raise ValueError('rotation baseline or contact-supported sample count insufficient')
        for key in ('maximum_bilateral_relative_rotation_deg','maximum_bilateral_hand_rotation_deg','maximum_elevated_world_tilt_deg'):
            if not isinstance(value[key],(int,float)) or not isfinite(value[key]) or not 0<=value[key]<=180:
                raise ValueError('rotation diagnostic metric missing or nonfinite')
        return []
    except (ValueError,KeyError,TypeError,AttributeError) as error:
        return ['payload rotation diagnostic: '+str(error)]


def rotation_file_errors(csv_path,summary_path):
    try:
        summary=json.loads(summary_path.read_text())['payload_rotation_diagnostic']
        errors=rotation_summary_errors(summary)
        if errors: return errors
        with csv_path.open(newline='') as stream:
            reader=csv.DictReader(stream)
            if len(reader.fieldnames)!=len(set(reader.fieldnames)) or not set(rotation_fields()).issubset(reader.fieldnames):
                raise ValueError('rotation CSV schema missing or duplicated')
            rows=[row for row in reader if row['rotation_status']=='valid']
        if len(rows)!=summary['valid_samples']: raise ValueError('rotation valid sample count differs')
        def boolean(row,key):
            if row[key] not in ('True','False'): raise ValueError('rotation CSV boolean malformed')
            return row[key]=='True'
        def number(row,key):
            value=float(row[key])
            if not isfinite(value): raise ValueError('rotation CSV value nonfinite')
            return value
        previous=-1;baseline=None;lifted=[];bilateral=[];supported=[]
        for row in rows:
            sequence=int(row['rotation_pose_sequence'])
            if sequence<=previous: raise ValueError('rotation source pose reused or reordered')
            previous=sequence
            pose_ros=int(row['rotation_pose_receipt_ros_ns']);pose_steady=int(row['rotation_pose_receipt_steady_ns'])
            sample_ros=int(row['rotation_sample_ros_ns']);sample_steady=int(row['rotation_sample_steady_ns'])
            contact_ros=int(row['rotation_contact_receipt_ros_ns']);contact_steady=int(row['rotation_contact_receipt_steady_ns'])
            if min(pose_ros,pose_steady,sample_ros,sample_steady,contact_ros,contact_steady)<=0:
                raise ValueError('rotation receipt stamp malformed')
            if int(row['rotation_tf_requested_ros_ns'])!=pose_ros or int(row['rotation_tf_returned_ros_ns'])!=pose_ros:
                raise ValueError('rotation TF was not evaluated at pose receipt')
            for key,age in (('rotation_pose_ros_age_s',(sample_ros-pose_ros)*1e-9),
                            ('rotation_pose_receipt_age_s',(sample_steady-pose_steady)*1e-9),
                            ('rotation_contact_age_s',(pose_ros-contact_ros)*1e-9),
                            ('rotation_contact_receipt_age_s',(pose_steady-contact_steady)*1e-9)):
                if not 0<=age<=.25 or number(row,key)!=age: raise ValueError('rotation time alignment differs')
            left=boolean(row,'rotation_left_contact');right=boolean(row,'rotation_right_contact')
            elevated=number(row,'rotation_object_z')-number(row,'rotation_initial_z')>=.02
            if number(row,'rotation_initial_z')!=summary['initial_z'] or elevated!=boolean(row,'rotation_elevated'):
                raise ValueError('rotation elevation scope differs')
            hand=tuple(number(row,f'rotation_hand_q{axis}') for axis in AXES)
            obj=tuple(number(row,f'rotation_object_q{axis}') for axis in AXES)
            relative=relative_quaternion(hand,obj)
            declared=tuple(number(row,f'rotation_object_in_hand_q{axis}') for axis in AXES)
            if rotation_distance_degrees(relative,declared)>1e-5: raise ValueError('relative quaternion replay differs')
            if abs(upright_tilt_degrees(obj)-number(row,'rotation_world_tilt_deg'))>1e-5:
                raise ValueError('world tilt replay differs')
            if baseline is None and elevated and left and right:
                baseline=dict(pose_sequence=sequence,object_orientation=obj,hand_orientation=hand,
                              relative_orientation=relative,ros_ns=pose_ros,steady_ns=pose_steady)
            if boolean(row,'rotation_baseline_ready')!=(baseline is not None): raise ValueError('rotation baseline scope differs')
            if baseline is None:
                if any(row[key] for key in ('rotation_relative_deg','rotation_hand_delta_deg','rotation_object_delta_deg')):
                    raise ValueError('rotation comparison predates actual baseline')
                continue
            expected=dict(rotation_relative_deg=rotation_distance_degrees(baseline['relative_orientation'],relative),
                rotation_hand_delta_deg=rotation_distance_degrees(baseline['hand_orientation'],hand),
                rotation_object_delta_deg=rotation_distance_degrees(baseline['object_orientation'],obj))
            if any(abs(number(row,key)-value)>1e-5 for key,value in expected.items()):
                raise ValueError('rotation angle replay differs')
            if elevated:
                lifted.append(row)
                if left and right: bilateral.append(row)
                if left or right: supported.append(row)
        if baseline is None or baseline['pose_sequence']!=summary['baseline']['pose_sequence']:
            raise ValueError('baseline source sample differs')
        for key,values in (('elevated_samples',lifted),('bilateral_elevated_samples',bilateral),('contact_supported_samples',supported)):
            if len(values)!=summary[key]: raise ValueError('rotation diagnostic denominator differs')
        for key,values,column in (
                ('maximum_bilateral_relative_rotation_deg',bilateral,'rotation_relative_deg'),
                ('maximum_supported_relative_rotation_deg',supported,'rotation_relative_deg'),
                ('maximum_elevated_world_tilt_deg',lifted,'rotation_world_tilt_deg'),
                ('maximum_bilateral_hand_rotation_deg',bilateral,'rotation_hand_delta_deg')):
            if abs(max(number(row,column) for row in values)-summary[key])>1e-5:
                raise ValueError('rotation diagnostic maximum differs')
        if len(bilateral)/len(lifted)!=summary['bilateral_elevated_ratio']:
            raise ValueError('rotation diagnostic contact ratio differs')
        return []
    except (OSError,ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['payload rotation replay: '+str(error)]
