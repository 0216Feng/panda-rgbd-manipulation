"""Passive, bounded point geometry for the first seconds of one monitored carry."""
from hashlib import sha256
import json
from math import isfinite


STAGE='ompl_to_pre_place'
POLICY='carry_contact_prefix_v1'
MAX_ROWS=4096
MAX_POINTS=16
SPAN_NS=3_000_000_000
TARGET='target_cube::target_link::collision'


def digest(rows):
    return sha256(json.dumps(rows,allow_nan=False,separators=(',',':'),sort_keys=True).encode()).hexdigest()


class Prefix:
    def __init__(self):
        self.rows=[]
        self.error=None
        self.closed=False

    def observe(self, packet):
        if self.closed:return
        try:
            data=packet['data']
            stamp=data['header']['stamp']
            sec,nsec=stamp['sec'],stamp['nanosec']
            if type(sec)!=int or type(nsec)!=int or sec<0 or not 0<=nsec<10**9:
                raise ValueError('invalid source clock')
            ns=sec*10**9+nsec
            if self.rows and ns-self.rows[0][0]>SPAN_NS:
                self.closed=True
                return
            now=packet['receipt_monotonic_s']
            if ns<=0 or not isfinite(now) or self.rows and (ns<self.rows[-1][0] or now<self.rows[-1][1]):
                raise ValueError('source/receipt clocks invalid')
            if len(self.rows)>=MAX_ROWS:raise ValueError('prefix packet capacity exceeded')
            fingers=[[],[]]
            for c in data['contacts']:
                names=[c[key]['name'] for key in ('collision1','collision2')]
                if TARGET not in names:continue
                link=names[1-names.index(TARGET)]
                for index,side in enumerate(('left','right')):
                    if link.startswith(f'panda::panda_{side}finger::'):
                        pts=fingers[index]
                        if len(pts)+len(c['positions'])>MAX_POINTS:raise ValueError('finger point capacity exceeded')
                        for pt in c['positions']:
                            xyz=[pt[k] for k in 'xyz']
                            if not all(type(v) in (int,float) and isfinite(v) for v in xyz):
                                raise ValueError('invalid contact point')
                            pts.append(xyz)
            self.rows.append([ns,now,*fingers])
        except (ValueError,KeyError,TypeError,OverflowError) as exc:
            self.error=str(exc)
            self.closed=True

    def report(self,task):
        events=[e for e in (task or {}).get('arm_action_deadline_events',[])
                if e['stage']==STAGE and 'loaded_transfer_watch' in e and e.get('accepted_monotonic_s') is not None]
        rows=[];uuid=None;base=None;terminal=None
        error=self.error
        if (len(events)==1 and events[0]['loaded_transfer_watch'].get('samples')
                and type(events[0].get('completed_monotonic_s')) in (int,float)):
            e=events[0];uuid=e['goal_uuid'];samples=e['loaded_transfer_watch']['samples']
            base=samples[0]['tf_ns'];terminal=samples[-1]['tf_ns']
            rows=[r for r in self.rows if base<=r[0]<=terminal
                  and e['accepted_monotonic_s']<=r[1]<=e['completed_monotonic_s']]
        else:error=error or 'missing or ambiguous monitored carry'
        return dict(policy=POLICY,goal_uuid=uuid,preflight_ns=base,last_watch_ns=terminal,
                    rows=rows,rows_sha256=digest(rows),error=error,qualification=False)


def window(prefix,event,lo,hi):
    """Return only an observed, action-bound acquisition interval; do not fill gaps."""
    samples=event['loaded_transfer_watch']['samples']
    base=samples[0]['tf_ns'];last=samples[-1]['tf_ns']
    rows=prefix['rows']
    if (event['stage']!=STAGE or prefix['policy']!=POLICY or prefix['qualification'] is not False
            or prefix['error'] is not None or prefix['goal_uuid']!=event['goal_uuid']
            or prefix['preflight_ns']!=base or prefix['last_watch_ns']!=last
            or not 0<=lo<hi<=last-base or len(rows)>MAX_ROWS or digest(rows)!=prefix['rows_sha256']):
        raise ValueError('prefix identity, capacity or requested interval differs')
    previous=(0,0)
    selected=[]
    for ns,now,left,right in rows:
        if (type(ns)!=int or not base<=ns<=last or ns<previous[0] or now<previous[1]
                or not event['accepted_monotonic_s']<=now<=event['completed_monotonic_s']
                or any(len(side)>MAX_POINTS or any(len(p)!=3 or not all(type(v) in (int,float)
                    and isfinite(v) for v in p) for p in side) for side in (left,right))):
            raise ValueError('invalid prefix row')
        previous=ns,now
        if base+lo<=ns<=base+hi:selected.append((ns,left,right))
    stamps=[base+lo,*[r[0] for r in selected],base+hi]
    if len(selected)<3 or max(b-a for a,b in zip(stamps,stamps[1:]))>20_000_000:
        raise ValueError('insufficient source-time coverage')
    return selected
