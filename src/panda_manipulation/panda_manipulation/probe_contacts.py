"""Passive, bounded position-only evidence. Contact positions retain their source convention."""
from math import isfinite

TOPIC='/gazebo/target_cube/contacts'
FINGERS=('panda_leftfinger','panda_rightfinger')


class Trace:
    def __init__(self):
        self.samples=[];self.received=0;self.invalid=0;self.drops=0;self.decimated=0

    def observe(self,msg,receipt_ns):
        self.received+=1
        try:
            if self.samples and receipt_ns<self.samples[-1]['receipt_ns']:raise ValueError('receipt clock')
            if self.samples and receipt_ns-self.samples[-1]['receipt_ns']<20_000_000:
                self.decimated+=1;return
            if len(self.samples)>=8192:
                self.drops+=1;return
            points=[[],[]]
            if len(msg.contacts)>64:raise ValueError('oversized contact packet')
            for c in msg.contacts:
                a,b=(set(v.name.split('::')) for v in (c.collision1,c.collision2))
                for i,finger in enumerate(FINGERS):
                    if not (('target_cube' in a and finger in b) or ('target_cube' in b and finger in a)):continue
                    if len(points[i])+len(c.positions)>32:raise ValueError('oversized contact patch')
                    for v in c.positions:
                        xyz=[v.x,v.y,v.z]
                        if not all(map(isfinite,xyz)):raise ValueError('nonfinite position')
                        points[i].append(xyz)
            stamp=msg.header.stamp
            self.samples.append(dict(receipt_ns=receipt_ns,source_ns=stamp.sec*10**9+stamp.nanosec,
                                     source_frame=msg.header.frame_id,points=points))
        except (ValueError,AttributeError,TypeError):self.invalid+=1

    def report(self):
        return dict(policy='passive_probe_contact_positions_v1',source=TOPIC,side_order=list(FINGERS),
            received=self.received,invalid=self.invalid,capacity_drops=self.drops,decimated=self.decimated,
            min_interval_ns=20_000_000,samples=self.samples,used_for_control=False)
