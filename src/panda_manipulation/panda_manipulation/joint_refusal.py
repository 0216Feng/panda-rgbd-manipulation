"""Check the rejected observation, not a later joint state or an inferred motion result."""
from math import isfinite
from .start_scene_admission import MAX_AGE_S, NAMES

REASONS={'initial joints are future-dated':'future_joint_stamp','initial joints are moving':'moving_joint'}
PREFIXES=('cartesian_pre_place_transfer_stage_', 'cartesian_place_descent_stage_')


def check_reading(w,reason):
    if not isinstance(w,dict) or w.get('reason')!=REASONS[reason]:
        raise ValueError('refusal type differs')
    now,stamp,age=(w[k] for k in ('now_ns','stamp_ns','age_ns'))
    if any(type(v) is not int for v in (now,stamp,age)) or min(now,stamp)<=0 or now-stamp!=age:
        raise ValueError('refusal clock arithmetic differs')
    if reason=='initial joints are future-dated':
        if age>=0:raise ValueError('joint stamp not in the future')
        return
    joint=w['joint']
    if joint not in NAMES or not 0<=age<=MAX_AGE_S*1e9:
        raise ValueError('invalid moving joint or stale observation')
    speed=w['velocity']; limit,unit=(.02,'rad/s') if joint in NAMES[:7] else (.002,'m/s')
    if (type(speed) not in (int,float) or not isfinite(speed) or abs(speed)<=limit
            or w['limit']!=limit or w['unit']!=unit):
        raise ValueError('measured joint speed does not support rejection')


def readback_errors(task):
    """Require receipts on these two live failure paths only; never upgrade a task verdict."""
    try:
        failure=task.get('failure_reason')
        found=[]
        for key,prefix in [('outside_handoffs','outside stationary handoff: '),('arm_timing_events','shared arm timing: ')]:
            rows=task.get(key,[])
            for i,row in enumerate(rows):
                handoff=key=='outside_handoffs'
                label=row.get('reason') if handoff else next((e for e in row.get('errors',[]) if e in REASONS),None)
                relevant=row['step'].startswith(PREFIXES) and label in REASONS
                if not relevant and 'joint_refusal' not in row:continue
                if not relevant or i!=len(rows)-1 or failure!=prefix+label or task['final_state']!='FAILED':
                    raise ValueError('refusal not bound to terminal stage')
                check_reading(row['joint_refusal'],label)
                if handoff:
                    if row['status']!='REFUSED' or row['commands']!=0:raise ValueError('handoff not refused before dispatch')
                elif ('outside_final_check' not in row or row['executed'] is not False
                      or row['controller_commanded'] is not False):
                    raise ValueError('rejected timing stage was dispatched')
                actions=task['arm_action_deadline_events']
                if not isinstance(actions,list) or any(e['stage']==row['step'] and e['transport_attempted'] for e in actions):
                    raise ValueError('action evidence conflicts with refusal')
                found.append(row['step'])
        if len(found)>1 or (failure in ('outside stationary handoff: '+r for r in REASONS) and not found):
            raise ValueError('missing or ambiguous refusal stage')
        return []
    except (ValueError,TypeError,KeyError,AttributeError) as e:
        return ['joint refusal: '+str(e)]
