"""Synchronous stationary frames and complementary face fusion, never control input."""
from math import dist
import time

import numpy as np
import rclpy
from panda_manipulation.resumable_experiment import atomic

from audit_vertical import digest
from side_rgbd_metric import HALF, fit

MAX_SKEW_NS = 50_000_000
MAX_RGB_SKEW_NS = 70_000_000
WITNESS_WALL_SECONDS = 54.


def match(left,right):
    """Match ordered frames at most once; never cross a phase boundary."""
    i = j = 0
    while i<len(left) and j<len(right):
        delta = left[i]['stamp_ns']-right[j]['stamp_ns']
        if abs(delta) <= MAX_SKEW_NS:
            yield left[i],right[j]
            i += 1
            j += 1
        elif delta < 0:
            i += 1
        else:
            j += 1


def fuse(side,top,reference):
    by_view = [{r['axis']:r for r in result.get('faces',[])} for result in (side,top)]
    constraints = []
    for axis in range(3):
        candidates = [(i,v[axis]) for i,v in enumerate(by_view) if axis in v]
        if len(candidates)==2 and abs(candidates[0][1]['plane']-candidates[1][1]['plane']) > .002:
            return dict(valid=False,reason='views disagree on a plane',axis=axis)
        # Require measured side X/Y and independently measured near-top Z.
        preferred = 1 if axis==2 else 0
        if axis not in by_view[preferred]:
            return dict(valid=False,reason='missing designated face',axis=axis)
        row = by_view[preferred][axis]
        constraints.append(dict(row,view=('near_top' if preferred else 'side')))
    center = [float(row['plane']-HALF[i]) for i,row in enumerate(constraints)]
    return dict(valid=True,center_m=center,reference_distance_m=dist(center,reference), faces=constraints)


def evaluate(out, left, right, reference):
    def refit(row):
        file = out/row['selected_points']
        if digest(file)!=row['selected_sha256']:
            raise ValueError('selected cloud changed')
        top = None
        if 'top_points' in row:
            raw=out/row['top_points']
            if digest(raw)!=row['top_sha256']:
                raise ValueError('top cloud changed')
            top=np.load(raw,allow_pickle=False)
        return fit(np.load(file,allow_pickle=False),reference,top,partial=True)
    results=[]
    for a,b in match(left,right):
        results.append(dict(stamps_ns=[a['stamp_ns'],b['stamp_ns']],
                            side_sha256=a['input_sha256'],near_top_sha256=b['input_sha256'],
                            **fuse(refit(a),refit(b),reference)))
    return dict(reference_m=reference, pairs=results, max_skew_ns=MAX_SKEW_NS,
        benchmark_reference_compatible=len(results)>=3 and all(
            p['valid'] and p['reference_distance_m']<=.002 for p in results),
        used_for_control=False, closure_authorized=False)


class DualMetric:
    def __init__(self,node,side,top,witness=None,live_lease=None):
        self.node,self.cameras=node,(side,top)
        self.witness = witness
        self.live_lease = live_lease

    def capture(self,stage,out,reference):
        from compare_live_views import stamp
        now=lambda:self.node.get_clock().now().nanoseconds
        floor,deadline=now(),time.monotonic()+(WITNESS_WALL_SECONDS if self.witness else 12.)
        pending=[[],[]]
        paired=[[],[]]
        last=[floor,floor]
        seen=[0,0]
        overhead,closest,last_rgb=[],{},floor
        transport = [[],[]]
        online = self.live_lease if stage=='endpoint' else None
        consumed, used_rgb = set(), set()
        if online:
            online.start(floor)
        if self.witness:
            for cam in self.cameras:
                cam.begin_recording()
        while time.monotonic()<deadline and len(paired[0])<8:
            rclpy.spin_once(self.node,timeout_sec=.05)
            if self.witness:
                candidate = self.witness.sample(floor,now(),last_rgb)
                if candidate is not None:
                    overhead.append(candidate)
                    last_rgb = stamp(candidate[0])
                    del overhead[:-32]
            for i,cam in enumerate(self.cameras):
                received = cam.take_arrivals() if self.witness else [(cam.latest,now(),None)]
                for msg,receipt_ros,receipt_wall in received:
                    if msg is None:
                        continue
                    acquired = stamp(msg)
                    fresh = (acquired>last[i] and 0<=now()-acquired<=500_000_000)
                    if self.witness:
                        transport[i].append(dict(stamp_ns=acquired,ros_receipt_ns=receipt_ros,
                                                 monotonic_receipt_ns=receipt_wall, eligible=fresh))
                    if fresh:
                        last[i]=acquired
                        seen[i]+=1
                        pending[i].append(msg)
                        del pending[i][:-8]
            while all(pending) and len(paired[0])<8:
                delta=stamp(pending[0][0])-stamp(pending[1][0])
                if abs(delta)<=MAX_SKEW_NS:
                    for queue,rows in zip(pending,paired):
                        rows.append(queue.pop(0))
                else:
                    pending[0 if delta < 0 else 1].pop(0)
            if self.witness:
                for a,b in zip(*paired):
                    key = stamp(a),stamp(b)
                    if key in consumed:
                        continue
                    for row in overhead:
                        skew = max(abs(stamp(row[0])-t) for t in key)
                        if online and online.refusal_source is not None and (
                                skew>MAX_RGB_SKEW_NS or online.matching_refusal(row[0]) is None):
                            continue
                        if skew<=MAX_RGB_SKEW_NS and (key not in closest or skew<closest[key][0]):
                            closest[key] = skew,row
                    if online and key in closest and stamp(closest[key][1][0]) not in used_rgb:
                        rgb = closest[key][1]
                        online.observe(self.cameras,(a,b),rgb,reference,self.witness.bridge,
                            refusal=online.matching_refusal(rgb[0]))
                        consumed.add(key)
                        used_rgb.add(stamp(rgb[0]))
                        if online.stop_after_closure_check and online.closure_checked:
                            break
                if online:
                    online.tick()
                    if online.stop_after_closure_check and online.closure_checked:
                        break
        ceiling = now()
        if online and (online.pause_world or online.bridge_outage):
            online.finish(out)
        if self.witness:
            for cam in self.cameras:
                cam.arrivals = None
        a,b=[cam.capture(f'{stage}_{suffix}',out,reference,batch=(floor,msgs))
             for cam,suffix,msgs in zip(self.cameras,('oblique','near_top'),paired)]
        pairing = dict(floor_ns=floor,observed_frames=seen,selected_pairs=len(paired[0]),max_skew_ns=MAX_SKEW_NS)
        atomic(out/f'{stage}_pairing.json',pairing)
        depth = evaluate(out,a,b,reference)
        atomic(out/f'{stage}_fused_depth.json',depth)
        if self.witness:
            atomic(out/f'{stage}_depth_transport.json',dict(floor_ns=floor, ceiling_ns=ceiling, arrivals=transport,
                   used_for_control=False))
            selected = {stamp(row[0]):row for _,row in closest.values()}
            self.witness.save(stage,out,floor,[selected[t] for t in sorted(selected)])
        if self.live_lease and stage=='pre_approach':
            self.live_lease.prime(out,depth,pairing)
        if online and not (online.pause_world or online.bridge_outage):
            online.finish(out)
