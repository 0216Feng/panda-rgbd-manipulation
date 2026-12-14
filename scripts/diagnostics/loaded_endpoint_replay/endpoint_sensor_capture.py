"""Keep a bounded, observation-only record of the RGB and selected depth used at each stop."""
from collections import OrderedDict
import zlib
from hashlib import sha256
from math import isfinite
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,PointCloud2
from rclpy.serialization import serialize_message
from panda_manipulation.resumable_experiment import atomic
from approach_rgbd_observation import stamp
from panda_manipulation.start_scene_admission import joint_record
from panda_manipulation.controlled_target_snapshot import static_joint_input_skews


def stationary_at_clock(window,ros,now,stationary):
    # Do not lose a sensor cohort solely because /joint_states was serviced just before /clock.
    # Validate intervening future-stamped feedback for motion; it is never selected as the evidence.
    for msg,at in reversed(window):
        ns=stamp(msg)
        if ns>ros:
            if ns-ros>40_000_000 or not 0<=now-at<=.5:raise ValueError('unpaired future joint tick')
            if len(msg.name)!=len(stationary) or set(msg.name)!=set(stationary):raise ValueError('joint inventory differs')
            if any(not isfinite(pos) or not isfinite(vel) or abs(pos-stationary[n])>.001 or
                   abs(vel)>(.002 if n.startswith('panda_finger') else .02)
                   for n,pos,vel in zip(msg.name,msg.position,msg.velocity,strict=True)):
                raise RuntimeError('intervening joint motion during collection')
            continue
        joint=joint_record(msg,ros*1e-9,now-at,check_home=False,steady_now_s=now)
        if max(abs(v-stationary[k]) for k,v in zip(joint['names'],joint['positions']))>.001:
            raise RuntimeError('arm changed during passive frame collection')
        return joint
    raise ValueError('no joint tick at or before ROS time')


class EndpointSensors:
    def __init__(self,node,side=None):
        self.node=node
        self.rgb=OrderedDict();self.cloud=OrderedDict();self.side=side;self.side_clouds=OrderedDict()
        def put(cache,m):
            cache[stamp(m)]=m
            if len(cache)>32:cache.popitem(last=False)
        node.create_subscription(Image,'/camera/image_raw',lambda m:put(self.rgb,m),qos_profile_sensor_data)
        # The selected cluster publisher is reliable; match it. The raw camera bridge is best-effort.
        node.create_subscription(PointCloud2,'/rgbd_target/points',lambda m:put(self.cloud,m),10)
        if side is not None:
            def side_frame(msg):
                if msg.header.frame_id==side['frame']:
                    self.side_clouds[stamp(msg)]=msg
                    if len(self.side_clouds)>12:self.side_clouds.popitem(last=False)
            node.create_subscription(PointCloud2,side['topic'],side_frame,10)

    def capture(self,out,label,rows):
        folder=out/label;folder.mkdir();record=[]
        for i,row in enumerate(rows):
            lineage=row['detection']['input_lineage']
            keys=lineage['rgb_stamp_ns'],lineage['points_stamp_ns']
            deadline=time.monotonic()+.25
            while (keys[0] not in self.rgb or keys[1] not in self.cloud) and time.monotonic()<deadline:
                rclpy.spin_once(self.node,timeout_sec=.005)
            if not self.ready(lineage):
                raise ValueError(f'matched RGB/cluster not captured: rgb={keys[0] in self.rgb}, depth={keys[1] in self.cloud}, stamps={keys}')
            image,cloud=self.rgb[keys[0]],self.cloud[keys[1]]
            if (sha256(bytes(image.data)).hexdigest()!=lineage['rgb_data_sha256'] or image.header.frame_id!=lineage['rgb_frame']
                    or cloud.header.frame_id!='panda_link0' or cloud.width*cloud.height!=row['detection']['depth_points']):
                raise ValueError('original RGB or selected depth cluster differs from detector')
            proof=dict(rgb_stamp_ns=keys[0],cloud_stamp_ns=keys[1],raw_points_sha256=lineage['points_data_sha256'],
                       publication_stamp_ns=row['publication_stamp_ns'],observation=row)
            for name,msg in [('image',image),('cluster',cloud)]:
                data=bytes(serialize_message(msg));target=folder/f'{i}_{name}.cdr'
                with target.open('xb') as f:f.write(data)
                proof[name+'_cdr_sha256']=sha256(data).hexdigest()
            record.append(proof)
        atomic(folder/'frames.json',record)

    def ready(self,lineage):
        # Eligibility depends on raw transport only, never on the measured position.
        return lineage['rgb_stamp_ns'] in self.rgb and lineage['points_stamp_ns'] in self.cloud

    def collect(self,out,label,observations,latest,stationary,count,*,ingress_ns=500_000_000):
        """Latch message objects from the four-stream intersection, independent of control pairing."""
        from copy import deepcopy
        if not 0<ingress_ns<=500_000_000:raise ValueError('invalid input age bound')
        node=self.node;floor=node.get_clock().now().nanoseconds;end=time.monotonic()+2.
        accepted=[];seen_rgb=set();seen_depth=set();images={};clusters={};side_frames={}
        paired={};joint_rejections=set()
        while time.monotonic()<end and len(accepted)<count:
            rclpy.spin_once(node,timeout_sec=.015)
            if 'joint_observation' not in latest:continue
            msg,at=latest['joint_observation'];now=time.monotonic();ros=node.get_clock().now().nanoseconds
            try:j=stationary_at_clock(latest.get('joint_window',[(msg,at)]),ros,now,stationary)
            except ValueError as err:
                joint_rejections.add(str(err));continue
            for key in sorted(observations.poses.keys() & observations.status.keys(),reverse=count==1):
                if not floor<key<=ros:continue
                row=observations.paired(key);line=row['detection']['input_lineage'];rgb=line['rgb_stamp_ns'];depth=line['points_stamp_ns']
                if rgb in seen_rgb or depth in seen_depth:continue
                paired[key]=dict(rgb=rgb,depth=depth,raw_rgb=rgb in self.rgb,raw_cluster=depth in self.cloud,
                                 floor=floor,ros_ns=ros,receipt_age_s=now-row['receipt_monotonic_s'])
                if (min(rgb,depth)<=floor or not self.ready(line)
                        or not all(0<=ros-s<=ingress_ns for s in (rgb,depth))
                        or not 0<=now-row['receipt_monotonic_s']<=ingress_ns*1e-9):continue
                if self.side is not None:
                    eligible=[s for s in self.side_clouds if floor<s<=ros and ros-s<=ingress_ns and s not in side_frames
                              and abs(s-depth)<=50_000_000 and abs(s-rgb)<=70_000_000]
                    if not eligible:
                        paired[key]['nearest_side_skew_ns']=min((abs(s-depth) for s in self.side_clouds if s>floor),default=None)
                        continue
                    ss=min(eligible,key=lambda s:(abs(s-depth),s))
                    side_frames[ss]=self.side_clouds[ss]
                static_joint_input_skews(j['stamp_ns'],dict(publication_header=dict(stamp_ns=key),detection=row['detection']))
                accepted.append(dict(deepcopy(row),joint=j));images[rgb]=self.rgb[rgb];clusters[depth]=self.cloud[depth]
                seen_rgb.add(rgb);seen_depth.add(depth)
                if len(accepted)==count:break
        if len(accepted)!=count:
            streams={k:sum(s>floor for s in v) for k,v in [('rgb',self.rgb),('cluster',self.cloud),
                ('side',self.side_clouds),('pose',observations.poses),('detection',observations.status)]}
            atomic(out/(label+'_rejection.json'),dict(streams=streams,joint_rejections=sorted(joint_rejections),candidates=paired,
                accepted=[r['publication_stamp_ns'] for r in accepted]))
            raise ValueError(f'{label}: observed {len(accepted)}/{count} complete post-floor sensor pairs; post-floor counts={streams}')
        # No callbacks can evict the latched messages during this synchronous archival step.
        for k,v in images.items():self.rgb[k]=v
        for k,v in clusters.items():self.cloud[k]=v
        self.capture(out,label,accepted)
        if self.side is not None:
            samples=[]
            for i,(s,msg) in enumerate(side_frames.items()):
                data=bytes(serialize_message(msg));compressed=zlib.compress(data,1)
                with (out/label/f'{i}_side.cdr.zlib').open('xb') as stream:stream.write(compressed)
                samples.append(dict(stamp_ns=s,frame=msg.header.frame_id,topic=self.side['topic'],index=i,
                    overhead_publication_ns=accepted[i]['publication_stamp_ns'],cdr_sha256=sha256(data).hexdigest(),
                    compressed_sha256=sha256(compressed).hexdigest()))
            atomic(out/label/'side_frames.json',samples)
        return accepted,floor
