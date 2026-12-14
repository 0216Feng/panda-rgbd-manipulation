"""Read-only interval observation. Never authorizes a command or changes the producer verdict."""
from math import isfinite
from .start_scene_admission import NAMES
from .postplan_hold import TARGET, FINGERS

FIRST='cartesian_pre_place_transfer_stage_1_of_4'
SECOND='cartesian_pre_place_transfer_stage_2_of_4'
WINDOW=150_000_000
NS=1_000_000_000


def meta(info):
    def get(k):
        return info.get(k) if isinstance(info,dict) else getattr(info,k,None)
    seq=get('publication_sequence_number');gid=get('publisher_gid')
    if gid is not None:gid=getattr(gid,'data',gid)
    try:gid=bytes(gid).hex() if gid is not None else None
    except (ValueError,TypeError):gid=None
    return (seq if type(seq) is int and 0<seq<2**63 else None,gid if gid and gid.strip('0') else None)


class Capture:
    def __init__(self):
        self.joints=[];self.contacts=[]
        self.counts={k:dict(received=0,invalid=0,first_error=None,overflow_ns=None) for k in ('joint','contact')}

    def add(self,kind,msg,info,wall,ros):
        rows=self.joints if kind=='joint' else self.contacts
        count=self.counts[kind];count['received']+=1
        if len(rows)>=90000:
            if count['overflow_ns'] is None:count['overflow_ns']=wall
            return
        try:
            s=msg.header.stamp;stamp=s.sec*NS+s.nanosec
            seq,gid=meta(info)
            row=dict(wall=wall,ros=ros,stamp=stamp,seq=seq,gid=gid)
            if kind=='joint':
                if len(msg.name)!=9 or set(msg.name)!=set(NAMES) or len(msg.velocity)!=9 or len(msg.position)!=9:
                    raise ValueError('invalid joint feedback')
                idx=[msg.name.index(n) for n in NAMES]
                row.update(q=[msg.position[i] for i in idx],v=[msg.velocity[i] for i in idx])
                if not all(map(isfinite,row['q']+row['v'])):raise ValueError('nonfinite')
            else:
                if len(msg.contacts)>32:raise ValueError('oversized pair inventory')
                row['pairs']=[[c.collision1.name,c.collision2.name] for c in msg.contacts]
            rows.append(row)
        except (ValueError,KeyError,TypeError,AttributeError,IndexError) as e:
            count['invalid']+=1
            if count['first_error'] is None:count['first_error']=dict(wall=wall,reason=str(e))
            rows.append(dict(wall=wall,error=str(e)))

    def select(self,task):
        report=dict(policy='passive_joint_window_v2',scope='no control authority',anchor=None,
                    task_state=task.get('final_state'),counts=self.counts,invalid_capture=False,joints=[],contacts=[])
        actions=task.get('arm_action_deadline_events',[])
        sent=[a for a in actions if a.get('transport_attempted')]
        first=[a for a in sent if a['stage']==FIRST];next_cmd=[a for a in sent if a['stage']==SECOND]
        hands=task.get('gripper_command_history',[])
        # The loaded corridor must not include a gripper action. A normal task releases only after descent.
        stages=[e.get('stage') for e in hands]
        report['hand_stages']=stages
        if len(first)!=1 or first[0]['outcome']!='SUCCESS':return report
        after=round(first[0]['completed_monotonic_s']*NS)
        hand_results=task.get('gripper_execution_results',[])
        if (stages not in (['gripper_open','gripper_closed'],['gripper_open','gripper_closed','gripper_open'])
                or stages!=[e.get('stage') for e in hand_results] or not all(e['success'] for e in hand_results[:2])
                or not 0<hand_results[0]['completed_monotonic_s']<=hand_results[1]['completed_monotonic_s']<=after/NS):
            return report
        timing=[e for e in task.get('arm_timing_events',[]) if e['step']==SECOND]
        if len(timing)!=1:return report
        event=timing[0];w=event.get('joint_refusal')
        if (isinstance(w,dict) and w.get('reason')=='moving_joint' and w['joint'] in NAMES[7:] and
                task.get('failure_reason')=='shared arm timing: initial joints are moving' and
                task['final_state']=='FAILED' and not event['executed'] and not event['controller_commanded'] and
                sent[-1]==first[0] and len(hands)==2):
            anchor=event.get('passive_refusal_monotonic_ns')
            if type(anchor) is not int or anchor<after:return report
            matches=[j for j in self.joints if 'error' not in j and j['stamp']==w['stamp_ns'] and j['v'][NAMES.index(w['joint'])]==w['velocity']]
            report['anchor_matches']=len(matches)
            if len(matches)!=1 or abs(matches[0]['wall']-anchor)>50_000_000:return report
            report.update(anchor='actual_refusal',witness=w,matched_joint_stamp=w['stamp_ns'])
        elif len(next_cmd)==1 and sent.index(next_cmd[0])==sent.index(first[0])+1 and event.get('controller_commanded'):
            before=round(next_cmd[0]['sent_monotonic_s']*NS)
            idle=[j for j in self.joints if 'error' not in j and after<=j['wall']<before]
            samples=[j for j in idle if j['wall']+WINDOW<before
                     and max(map(abs,j['v'][7:]))>.002 and max(map(abs,j['v'][:7]))<=.02]
            report['idle']=dict(duration_ms=(before-after)/1e6,joint_samples=len(idle),anchors=len(samples),
                                max_finger_m_s=max((max(map(abs,j['v'][7:])) for j in idle),default=None))
            references=samples or [j for j in idle if j['wall']+WINDOW<before]
            if not references or (len(hands)>2 and hands[-1].get('registered_monotonic_ns',0)<before):return report
            anchor=references[0]['wall'];report.update(anchor='uncommanded_predispatch_transient' if samples else 'uncommanded_reference',
                matched_joint_stamp=references[0]['stamp'],next_arm_send_ns=before)
        else:return report
        report.update(start_ns=anchor,end_ns=anchor+WINDOW,prior_arm_done_ns=after)
        for key,rows in [('joints',self.joints),('contacts',self.contacts)]:
            # Keep both bounding samples; do not forward-fill past the end of the stream.
            left=[r for r in rows if r['wall']<anchor]
            inside=[r for r in rows if anchor<=r['wall']<=anchor+WINDOW]
            right=[r for r in rows if r['wall']>anchor+WINDOW]
            report[key]=left[-1:]+inside+right[:1]
            overflow=self.counts['joint' if key=='joints' else 'contact']['overflow_ns']
            if (overflow is not None and overflow<=anchor+WINDOW) or any('error' in r for r in report[key]):
                report['invalid_capture']=True
        return report


def evaluate(report):
    outcome=dict(observation='insufficient',reason='',stable_after_ms=None,bilateral_at_all_samples=None)
    try:
        if not report['anchor'] or report['invalid_capture']:raise ValueError('no eligible anchor or incomplete recorder')
        start,end=report['start_ns'],report['end_ns']
        if (end-start!=WINDOW or start<report['prior_arm_done_ns'] or
                (report['anchor'] not in ('actual_refusal','pulse_clear') and end>=report['next_arm_send_ns'])):
            raise ValueError('invalid observation window')
        complete=True
        for key,source_gap in [('joints',10_000_000),('contacts',20_000_000)]:
            rows=report[key]
            if not rows or rows[0]['wall']>start or rows[-1]['wall']<end:raise ValueError(key+' lacks interval coverage')
            for row in rows:
                if type(row['stamp']) is not int or row['stamp']<=0:raise ValueError(key+' missing source timestamp')
                if key=='joints' and (len(row['q'])!=9 or len(row['v'])!=9 or not all(map(isfinite,row['q']+row['v']))):
                    raise ValueError('invalid joint axes or values')
                if key=='contacts' and any(len(p)!=2 or not all(isinstance(n,str) and n for n in p) for p in row['pairs']):
                    raise ValueError('invalid collision identities')
            for a,b in zip(rows,rows[1:]):
                if not (0<b['wall']-a['wall']<=50_000_000 and 0<b['stamp']-a['stamp']<=source_gap):
                    raise ValueError(key+' has a gap or reversed timestamp')
                if a['seq'] is not None and b['seq'] is not None and b['seq']!=a['seq']+1:
                    raise ValueError(key+' publisher sequence discontinuity')
                if a['gid'] and b['gid'] and a['gid']!=b['gid']:raise ValueError(key+' publisher changed')
                complete &= bool(a['seq'] and b['seq'] and a['gid'] and b['gid'])
        needed={frozenset((TARGET,n)) for n in FINGERS}
        bilateral=all({frozenset(p) for p in r['pairs']}==needed for r in report['contacts'])
        outcome['bilateral_at_all_samples']=bilateral
        joint=[r for r in report['joints'] if start<=r['wall']<=end]
        first=None;stable=None
        for r in joint:
            if (max(map(abs,r['v'][:7]))>.02 or max(map(abs,r['v'][7:]))>.002
                    or not 0<=r['ros']-r['stamp']<=150_000_000):
                first=stable=None;continue
            if first is None:first=r
            if stable is None and r['stamp']-first['stamp']>=10_000_000:stable=(r['wall']-start)/1e6
        outcome.update(stable_after_ms=stable,observation='stream_verified' if complete else 'sampled_only',
                       reason='no sequence/publisher proof' if not complete else '')
    except (ValueError,TypeError,KeyError,IndexError) as exc:outcome['reason']=str(exc)
    return outcome
