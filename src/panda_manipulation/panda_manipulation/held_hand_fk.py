"""Reconstruct a held hand pose at an acquired object timestamp; never extrapolate."""
from bisect import bisect_left
from math import isfinite

from .geometry import compose_pose, pose_from_dict
from .held_state_window import DEADLINE_NS, IncompleteWindow
from .outside_scene_handoff import within

POLICY='stationary_joint_bracket_fk_v1'
MAX_BRACKET_NS=10_000_000


def bracket(samples, stamp):
    stamps=[row['stamp_ns'] for row in samples]
    i=bisect_left(stamps,stamp)
    if i<len(stamps) and stamps[i]==stamp:return [samples[i]]
    if i==0 or i==len(stamps):raise IncompleteWindow('Panda feedback has not bracketed the object acquisition')
    return [samples[i-1],samples[i]]


def world_hand(samples, stamp, *, began, read, latest, stable, base, fk):
    if (not 1<=len(samples)<=2 or not stable['stamp_ns']<stamp<=latest['stamp_ns']
            or base['frame_id']!='world'):
        raise ValueError('hand FK model, acquisition or joint witness scope differs')
    for row in samples:
        q,v=row['positions'],row['velocities']
        if (len(q)!=9 or len(v)!=9 or not all(map(isfinite,q+v))
                or any(abs(x)>lim for x,lim in zip(v,[.02]*7+[.002]*2,strict=True))
                or not within(q,stable['positions']) or not 0<row['stamp_ns']<=latest['stamp_ns']
                or not began<=row['received_ns']<=read or not 0<=read-row['received_ns']<=DEADLINE_NS):
            raise ValueError('hand FK requires fresh stationary feedback at both ends')
    first,last=samples[0],samples[-1]
    span=last['stamp_ns']-first['stamp_ns']
    if len(samples)==1:
        if first['stamp_ns']!=stamp:raise ValueError('unbracketed hand FK source sample')
        q=first['positions']
    else:
        if (not 0<span<=MAX_BRACKET_NS or not first['stamp_ns']<stamp<last['stamp_ns']
                or first['received_ns']>=last['received_ns']):
            raise ValueError('hand FK cannot extrapolate or span a missing feedback interval')
        fraction=(stamp-first['stamp_ns'])/span
        q=[a+fraction*(b-a) for a,b in zip(first['positions'],last['positions'],strict=True)]
    local=list(fk.pose(q[:7]))
    if len(local)!=7 or not all(map(isfinite,local)) or abs(sum(x*x for x in local[3:])-1.)>1e-8:
        raise ValueError('admitted Panda FK gave an invalid hand pose')
    hand=dict(frame_id='panda_link0',position=dict(zip('xyz',local[:3],strict=True)),
              orientation=dict(zip('xyzw',local[3:],strict=True)))
    return compose_pose(pose_from_dict(base),pose_from_dict(hand),'world').as_dict()
