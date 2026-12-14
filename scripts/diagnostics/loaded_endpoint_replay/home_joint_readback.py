"""Record the raw Home readback and its exact nanosecond verdict."""
from math import isfinite
from types import SimpleNamespace

from panda_manipulation.start_scene_admission import JointReadbackError, joint_record


def witness(message, now_ns, received_s, wall_s):
    def finite_values(values):
        return [v if isfinite(v) else None for v in values]

    raw = None
    if message is not None:
        stamp = message.header.stamp
        raw = dict(sec=stamp.sec,nanosec=stamp.nanosec,names=list(message.name),
                   positions=finite_values(message.position),velocities=finite_values(message.velocity))
    return dict(now_ns=now_ns,wall_s=wall_s,received_s=received_s,raw=raw)


def evaluate(snapshot):
    raw = snapshot['raw']
    if raw is None:
        return None,dict(reason='joint_missing',joint=None)
    def numeric(values):
        return [float('nan') if v is None else v for v in values]

    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
        sec=raw['sec'],nanosec=raw['nanosec'])),name=raw['names'],
        position=numeric(raw['positions']),velocity=numeric(raw['velocities']))
    wall = snapshot['wall_s']
    now = snapshot['now_ns']
    try:
        record = joint_record(message,now/1e9,wall-snapshot['received_s'],steady_now_s=wall,now_ns=now)
    except JointReadbackError as error:
        return None,dict(reason=error.reason,joint=error.joint)
    return record,None
