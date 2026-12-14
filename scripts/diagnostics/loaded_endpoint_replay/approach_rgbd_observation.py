"""Bounded observation-only collection for the simulator approach diagnostic."""
from collections import OrderedDict
import json
from math import dist, isfinite
import time


def stamp(message):
    return message.header.stamp.sec*10**9 + message.header.stamp.nanosec


class Observations:
    def __init__(self):
        self.poses = OrderedDict()
        self.status = OrderedDict()
        self.visibility_refusals = OrderedDict()

    @staticmethod
    def keep(records, key, value):
        records[key] = value
        while len(records) > 64:
            records.popitem(last=False)

    def pose(self, message):
        coordinates = [getattr(message.pose.position,k) for k in 'xyz']
        if message.header.frame_id == 'panda_link0' and stamp(message)>0 and all(map(isfinite,coordinates)):
            self.keep(self.poses,stamp(message),(coordinates,time.monotonic()))

    def diagnostic(self, message):
        try:
            status = json.loads(message.data)
            identifier = status['input_lineage']['pose_publication_stamp_ns']
            if status['state'] == 'DETECTED' and type(identifier) is int and identifier > 0:
                self.keep(self.status,identifier,status)
            elif status['state']=='LOW_VISIBLE_AREA' and identifier==0:
                source = status['input_lineage']['rgb_stamp_ns']
                if type(source) is int and source>0 and not status['top_visibility']['accepted']:
                    self.keep(self.visibility_refusals,source,status)
        except (ValueError, TypeError, KeyError):
            pass

    def paired(self, key):
        if key not in self.poses or key not in self.status:
            return None
        position, receipt = self.poses[key]
        stats = self.status[key]
        if [stats['position'][k] for k in 'xyz'] != position:
            raise ValueError('RGB-D diagnostics do not bind the actual pose')
        lineage = stats['input_lineage']
        if (lineage['base_frame'] != 'panda_link0'
                or not 0 < lineage['rgb_stamp_ns'] <= key or not 0 < lineage['points_stamp_ns'] <= key):
            raise ValueError('RGB-D observation lineage is invalid')
        return dict(publication_stamp_ns=key, position_m=position, receipt_monotonic_s=receipt,
                    detection=stats)


def evaluate(reference, samples, settled_ns):
    """A later visual estimate must earn its own admission; no ground truth."""
    position = reference['position_m']
    rows = sorted(samples,key=lambda item:item['publication_stamp_ns'])
    used_rgb, used_depth = set(), set()
    fresh = []
    area = reference['detection']['segmentation_area_px']
    if not isfinite(area) or area <= 0.:
        raise ValueError('invalid reference segmentation area')
    for row in rows:
        lineage = row['detection']['input_lineage']
        pair = lineage['rgb_stamp_ns'], lineage['points_stamp_ns']
        if min(pair) <= settled_ns or pair[0] in used_rgb or pair[1] in used_depth:
            continue
        used_rgb.add(pair[0])
        used_depth.add(pair[1])
        observed = row['detection']['segmentation_area_px']
        if not isfinite(observed) or observed <= 0.:
            raise ValueError('invalid observed segmentation area')
        ratio = observed/area
        fresh.append(dict(row, delta_m=dist(position,row['position_m']), area_ratio=ratio,
                          visibility='LOW_VISIBLE_AREA' if ratio < .5 else 'AREA_COMPATIBLE'))
    # Three independent post-stop RGB frames, all agreeing with the pre-approach reference.
    passed = len(fresh) >= 3 and all(item['delta_m'] <= .002 and item['area_ratio'] >= .5 for item in fresh)
    return dict(reference=reference, settled_ros_ns=settled_ns, samples=fresh,
                gate_m=.002, minimum_visible_area_ratio=.5, minimum_independent_frames=3, compatible=passed,
                used_for_control=False)
