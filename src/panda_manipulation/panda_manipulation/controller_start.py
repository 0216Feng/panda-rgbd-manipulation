"""Check serial spawner activation and exit order from the owned launch log."""
import json
import re
from math import isfinite

from .reconcile_start import CONTROLLER_TYPES, LOAD_DISPOSITIONS, LOAD_POLICY

ORDER=('joint_state_broadcaster','panda_arm_controller','panda_hand_controller')
START=re.compile(r'^\[INFO\] \[(spawner-\d+)\]: process started with pid \[(\d+)\]$')
END=re.compile(r'^\[INFO\] \[(spawner-\d+)\]: process has finished cleanly \[pid (\d+)\]$')
ACTIVE=re.compile(r'^\[(spawner-\d+)\].*?\[spawner_(\w+)\]: Configured and activated (\w+)$')
RECEIPT=re.compile(r'^\[(spawner-\d+)\].*?\[spawner_(\w+)\]: PANDA_CONTROLLER_START (.+)$')


def serial_readback(text, *, require_guarded=False):
    events=[];ids=set()
    for line in text.splitlines():
        for kind,pattern in (('start',START),('receipt',RECEIPT),('active',ACTIVE),('exit',END)):
            m=pattern.fullmatch(line)
            if m:events.append((kind,*m.groups()));break
    guarded=require_guarded or any(event[0]=='receipt' for event in events)
    width=4 if guarded else 3
    if len(events)!=len(ORDER)*width:raise ValueError('three complete serial spawner lifecycles required')
    for i,name in enumerate(ORDER):
        sequence=events[i*width:(i+1)*width]
        start,active,exit_event=sequence[0],sequence[-2],sequence[-1]
        if (start[0]!='start' or active!=('active',start[1],name,name) or
                exit_event!=('exit',*start[1:]) or start[1] in ids):raise ValueError('serial controller startup order differs')
        if guarded:
            event=sequence[1]
            if event[:3]!=('receipt',start[1],name):
                raise ValueError('guarded controller startup receipt is out of order')
            receipt=json.loads(event[3])
            expected=dict(policy=LOAD_POLICY,name=name,type=CONTROLLER_TYPES[name],
                          load_dispatches=1,verified_active=True)
            if (not isinstance(receipt,dict) or set(receipt)!=set(expected)|{'load_disposition'}
                    or any(type(receipt.get(k)) is not type(v) or receipt[k]!=v for k,v in expected.items())
                    or receipt['load_disposition'] not in LOAD_DISPOSITIONS):
                raise ValueError('guarded controller startup receipt differs')
        ids.add(start[1])
    return list(ORDER)


def verify_configured_serial_start(text, config):
    policy=config.get('serial_controller_load_policy')
    serial=config.get('controller_start_order')=='serial_broadcaster_arm_hand'
    if policy is not None and (not serial or policy!=LOAD_POLICY):
        raise ValueError('unknown serial controller startup policy')
    if serial:
        serial_readback(text,require_guarded=policy==LOAD_POLICY)


def phase_readback(events):
    phases=[]
    for i,event in enumerate(events):
        if event['event']=='controller_command':break
        if event['event']=='controller_lifecycle_read':phases.append(event)
    else:raise ValueError('no dispatched controller command')
    pre=[e for e in phases if e.get('phase')=='preplan'];dispatch=[e for e in phases if e.get('phase')=='predispatch']
    if not 1<=len(pre)<=199 or len(dispatch)!=1 or phases!=pre+dispatch:
        raise ValueError('missing ordered preplan and predispatch reads')
    for group,limit in ((pre,19.),(dispatch,1.)):
        if ([v['attempt'] for v in group]!=list(range(1,len(group)+1)) or
                any(not isfinite(v['elapsed_s']) or not 0<=v['elapsed_s']<limit for v in group)
                or group[-1]['outcome']!='active' or not set(ORDER)<={
                    c['name'] for c in group[-1]['controllers'] if c['state']=='active'}):
            raise ValueError('controller lifecycle read budget or active set differs')
    names=[e['event'] for e in events[:i]]
    if names.count('preplan_controllers_active_verified')!=1 or names.count('controllers_active_verified')!=1 or (
            names.index('preplan_controllers_active_verified')>=names.index('controllers_active_verified')):
        raise ValueError('controller admission receipts differ')
    return dict(preplan_reads=len(pre),predispatch_reads=len(dispatch))
