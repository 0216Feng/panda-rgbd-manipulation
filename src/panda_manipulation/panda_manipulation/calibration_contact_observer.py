"""Bounded passive calibration receipts, not a contact-frame or recovery proof."""
from copy import deepcopy
import json
from math import isfinite

from .attachment_calibration import number
from .calibration_refresh_stress import fresh_trigger

POLICY = 'passive_calibration_contact_receipts_v1'
SCOPE = 'passive calibration contact diagnostic; never qualification'
STREAMS = ('pose', 'joints', 'contacts', 'progress', 'disturbance')
SPEC = dict(window_s=2., maximum_packets_per_stream=1024, maximum_encoded_bytes=33554432,
    maximum_message_leaves=20000, maximum_message_depth=16,
    acquisition_stamps_invented=False, world_wrench_frame_assumed=False,
    controller_commanded=False, scene_written=False, source_poses_written=False)


def encoded_message(value):
    """Keep nonfinite readings as explicit tagged values, never zeros or nulls."""
    leaves = [0]
    def convert(item, depth):
        leaves[0] += 1
        if depth > SPEC['maximum_message_depth'] or leaves[0] > SPEC['maximum_message_leaves']:
            raise ValueError('message structure exceeds passive recorder bounds')
        if type(item) is float and not isfinite(item):
            return dict(nonfinite_float='nan' if item != item else '+inf' if item > 0 else '-inf')
        if item is None or type(item) in (bool, int, float): return item
        if isinstance(item, str) and len(item) <= 4096: return item
        if isinstance(item, dict) and all(isinstance(k, str) and len(k) <= 256 for k in item):
            return {k: convert(v, depth+1) for k, v in item.items()}
        if isinstance(item, (list, tuple)): return [convert(v, depth+1) for v in item]
        raise ValueError('unsupported or oversized passive message value')
    return convert(value, 0)


class Capture:
    def __init__(self):
        self.trigger = None
        self.latest = {}
        self.packets = []
        self.counts = dict.fromkeys(STREAMS, 0)
        self.bytes = 0
        self.errors = []
        self.finished = False

    def _append(self, packet):
        stream = packet['stream']
        size = len(json.dumps(packet, allow_nan=False, separators=(',', ':')).encode('utf-8'))
        if (self.counts[stream] >= SPEC['maximum_packets_per_stream']
                or self.bytes + size > SPEC['maximum_encoded_bytes']):
            self.errors.append('passive recorder capacity exceeded; no complete-window claim')
            self.finished = True
            return
        if self.packets and packet['receipt_monotonic_s'] < self.packets[-1]['receipt_monotonic_s']:
            self.errors.append('passive receipt clock moved backwards')
            self.finished = True
            return
        self.packets.append(deepcopy(packet))
        self.counts[stream] += 1
        self.bytes += size

    def observe(self, stream, data, wall, ros_ns):
        if self.finished: return
        try:
            if stream not in STREAMS: raise ValueError('unknown passive stream')
            wall = number(wall)
            if wall < 0 or type(ros_ns) is not int or ros_ns < 0:
                raise ValueError('invalid passive receipt clocks')
            if self.trigger is not None and wall > self.trigger['receipt_monotonic_s'] + SPEC['window_s']:
                self.finished = True
                return
            packet = dict(stream=stream, receipt_monotonic_s=wall, receipt_ros_ns=ros_ns, data=encoded_message(data))
            if self.trigger is None:
                if stream == 'progress' and fresh_trigger(data, wall, ros_ns):
                    self.trigger = deepcopy(packet)
                    for value in sorted(self.latest.values(), key=lambda p: p['receipt_monotonic_s']):
                        self._append(value)
                    self.latest.clear()
                    self._append(packet)
                elif stream in ('pose', 'joints', 'contacts'):
                    self.latest[stream] = packet
            else:
                self._append(packet)
        except (ValueError, TypeError, KeyError, OverflowError) as error:
            self.errors.append(str(error))
            self.finished = True

    def report(self, wall):
        wall = number(wall)
        elapsed = None if self.trigger is None else wall-self.trigger['receipt_monotonic_s']
        errors = self.errors[:]
        if elapsed is None or elapsed < SPEC['window_s']:
            errors.append('fresh first calibration checkpoint/window incomplete')
        return dict(policy=POLICY, spec=deepcopy(SPEC), trigger=deepcopy(self.trigger),
            completed_monotonic_s=wall, observation_elapsed_s=elapsed,
            packets=deepcopy(self.packets), counts=dict(self.counts), encoded_packet_bytes=self.bytes,
            errors=errors, window_complete=not errors,
            nonfinite_values_explicitly_tagged=True, receipt_clocks_are_acquisition_stamps=False,
            contact_frame_verified=False, transferred_world_torque_verified=False,
            physical_refresh_verified=False, qualification_passed=False, execution_modified=False)


def readback_errors(value, task):
    try:
        if value['policy'] != POLICY or value['spec'] != SPEC:
            raise ValueError('passive recorder policy/bounds differ')
        trigger = value['trigger']
        if (not trigger or trigger['stream'] != 'progress' or
                not fresh_trigger(trigger['data'], trigger['receipt_monotonic_s'], trigger['receipt_ros_ns']) or
                trigger['data'] != task['calibration_stress_checkpoints'][0]):
            raise ValueError('passive capture not bound to actual first calibration checkpoint')
        packets = value['packets']
        if not isinstance(packets, list): raise ValueError('passive packets malformed')
        replay = Capture()
        for packet in packets:
            if set(packet) != {'stream', 'receipt_monotonic_s', 'receipt_ros_ns', 'data'}:
                raise ValueError('passive packet fields differ')
            replay.observe(packet['stream'], packet['data'], packet['receipt_monotonic_s'], packet['receipt_ros_ns'])
        if replay.report(value['completed_monotonic_s']) != value:
            raise ValueError('passive retained packets/window do not replay')
        if not value['window_complete'] or value['errors']:
            raise ValueError('passive window incomplete or capacity/format fault')
        for stream in ('pose', 'joints', 'contacts'):
            if not any(p['stream'] == stream and p['receipt_monotonic_s'] >= trigger['receipt_monotonic_s'] for p in packets):
                raise ValueError('passive window has no '+stream+' packets')
        return []
    except (ValueError, TypeError, KeyError, IndexError, AttributeError, OverflowError) as error:
        return ['calibration contact observer: '+str(error)]


def raw_contact_summary(value):
    """Summarize schema availability only; do not sum moments across unknown frames."""
    packets = [p for p in value['packets'] if p['stream'] == 'contacts']
    nonempty = wrenches = 0
    frames = set(); bodies = set()
    for packet in packets:
        contacts = packet['data']['contacts']
        nonempty += bool(contacts)
        has_wrench = False
        for contact in contacts:
            for wrench in contact['wrenches']:
                has_wrench = True
                frames.add(wrench['header']['frame_id'])
                for key in ('body_1_name', 'body_2_name'):
                    bodies.add(wrench[key]['data'])
        wrenches += has_wrench
    return dict(contact_packets=len(packets), nonempty_contact_packets=nonempty,
        packets_with_raw_wrenches=wrenches, raw_wrench_header_frames=sorted(frames),
        raw_wrench_body_names=sorted(bodies), contact_frame_verified=False,
        transferred_world_torque_verified=False)
