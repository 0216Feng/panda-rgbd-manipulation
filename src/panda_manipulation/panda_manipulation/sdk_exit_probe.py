"""Read-only receipt liveness for no-manipulation SDK exit probes."""
from hashlib import sha256
from math import isfinite
from copy import deepcopy

SPEC = dict(policy='sdk_exit_component_probe_v1', readiness_timeout_s=60., dwell_s=20.,
            maximum_receipt_age_s=.5, minimum_messages=5, manipulation_commands_sent=0)
CONTROLLERS = {'joint_state_broadcaster', 'panda_arm_controller', 'panda_hand_controller'}


class Activity:
    def __init__(self, profile):
        if profile not in ('sensors_only', 'robot_idle'):raise ValueError('unknown SDK exit profile')
        self.profile = profile
        self.streams = {name: dict(messages=0, invalid=0, first_stamp_ns=None, last_stamp_ns=None,
                                   last_receipt_s=None, advancing=0, first_payload_sha256=None)
                        for name in ('clock', 'image', 'points', 'joints')}
        self.controllers = {}; self.first_joints = None; self.maximum_arm_delta = 0.; self.maximum_finger_delta = 0.

    def observe(self, stream, message, now):
        row = self.streams[stream]
        row['messages'] += 1
        try:
            if (not isfinite(now) or now < 0
                    or row['last_receipt_s'] is not None and now < row['last_receipt_s']):raise ValueError('invalid receipt time')
            stamp = message.clock if stream == 'clock' else message.header.stamp
            if type(stamp.sec) is not int or type(stamp.nanosec) is not int or stamp.sec < 0 or not 0 <= stamp.nanosec < 1000000000:
                raise ValueError('invalid message stamp')
            stamp_ns = stamp.sec * 1000000000 + stamp.nanosec
            if stream == 'image':
                if message.width < 1 or message.height < 1 or message.step < message.width * 3 or len(message.data) != message.step * message.height:
                    raise ValueError('invalid RGB payload layout')
            elif stream == 'points':
                if (message.width < 1 or message.height < 1 or message.point_step < 12
                        or message.row_step < message.point_step * message.width or len(message.data) != message.row_step * message.height
                        or not {'x', 'y', 'z'}.issubset(field.name for field in message.fields)):
                    raise ValueError('invalid point payload layout')
            elif stream == 'joints':
                names = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
                if (len(message.name) != len(message.position) or len(set(message.name)) != len(message.name)
                        or not set(names).issubset(message.name) or any(not isfinite(value) for value in message.position)):
                    raise ValueError('incomplete finite joints')
                values = dict(zip(message.name, message.position)); joints = [values[name] for name in names]
                if self.first_joints is None:self.first_joints = joints
                self.maximum_arm_delta = max(self.maximum_arm_delta, max(abs(a - b) for a, b in zip(joints[:7], self.first_joints[:7])))
                self.maximum_finger_delta = max(self.maximum_finger_delta, max(abs(a - b) for a, b in zip(joints[7:], self.first_joints[7:])))
            if row['last_stamp_ns'] is not None:
                if stamp_ns < row['last_stamp_ns']:raise ValueError('message stamp reversed')
                if stamp_ns > row['last_stamp_ns']:row['advancing'] += 1
            if row['first_stamp_ns'] is None:row['first_stamp_ns'] = stamp_ns
            row.update(last_stamp_ns=stamp_ns, last_receipt_s=now)
            if stream in ('image', 'points') and row['first_payload_sha256'] is None:
                row['first_payload_sha256'] = sha256(bytes(message.data)).hexdigest()
        except (ValueError, TypeError, AttributeError, OverflowError):row['invalid'] += 1

    def ready(self, now):
        required = ('clock', 'image', 'points', 'joints') if self.profile == 'robot_idle' else ('clock', 'image', 'points')
        return (all(row['invalid'] == 0 and row['messages'] >= SPEC['minimum_messages']
                    and row['advancing'] >= SPEC['minimum_messages'] - 1 and row['last_receipt_s'] is not None
                    and 0 <= now - row['last_receipt_s'] <= SPEC['maximum_receipt_age_s']
                    for name, row in self.streams.items() if name in required)
                and (self.profile != 'robot_idle' or all(self.controllers.get(name) == 'active' for name in CONTROLLERS)))

    def report(self, now):
        return dict(spec=deepcopy(SPEC), profile=self.profile, ready=self.ready(now), streams=deepcopy(self.streams),
                    controllers=deepcopy(self.controllers),
                    maximum_initialization_arm_delta_rad=self.maximum_arm_delta if self.first_joints is not None else None,
                    maximum_initialization_finger_delta_m=self.maximum_finger_delta if self.first_joints is not None else None,
                    no_action_clients=True, no_command_publishers=True,
                    point_geometry_or_perception_accuracy_claimed=False)
