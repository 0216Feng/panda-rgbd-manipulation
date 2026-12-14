"""Generate a nominal pre-place IK seed from this candidate's actual release IK."""
from copy import deepcopy
from math import isfinite

POLICY = 'release_first_pre_place_v1'


def joints(js):
    from .neutral_pre_place import _joints
    return _joints(list(js.name), list(js.position))


def start(trial):
    from .neutral_pre_place import probe
    from .payload_prediction import call_prediction,prediction_request
    from .pick_plan_pipeline import normalized_joint_limit_margin
    from .private_loaded_reverse import ARM,FINGERS,loaded_state
    from .computation_budget import BudgetExceeded
    n=trial.node
    try:
        n.computation_budget.check()
        seq,release=trial.release_ik
        place=n.private_prediction_events[seq-1]
        if (trial.calibrated_suffix or place['sequence']!=seq or place['mode']!=0 or place['errors']
                or place['phase']!='ATTACHED_DESCENT' or place['source_phase']!='APPROACH_WORLD'
                or place['source_expected']!=n.payload_contact_session.expected
                or place['source_scene_event_sequence']!=n.payload_contact_session.events[-1]['sequence']
                or place['request']['waypoints']!=[{k:trial.place[k] for k in ('position','orientation')}]):
            raise ValueError('place IK is not bound to this candidate and scene')
        values,_=loaded_state(release)
        lift,payload=loaded_state(trial.state)
        if any(values[f]!=lift[f] for f in FINGERS):raise ValueError('held fingers changed')
        state=deepcopy(trial.state);js=state.joint_state
        js.position=[values[name] for name in js.name]
        js.velocity=[];js.effort=[]
        target=n.to_pose_stamped(trial.pre_place)
        cart=n.make_cartesian_request(trial.pre_place,n.cartesian_retry_max_step,
            start_state_override=state,step_name='private_loaded_reverse_descent')
        cart.waypoints=[target.pose];cart.avoid_collisions=True
        query=prediction_request(n,state,payload,'ATTACHED_DESCENT',1,cartesian=cart)
        evidence=dict(place_sequence=seq,place_goal=deepcopy(trial.place),reverse={})
    except (IndexError,ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as exc:
        n.finish_failed('release-first pre-place admission: '+str(exc));return
    def received(reply):
        try:
            endpoint,_=loaded_state(reply.solution);path=reply.trajectory.joint_trajectory
            if (reply.fraction!=1. or list(path.joint_names)!=ARM or len(path.points)<2 or
                    any(abs(x-values[k])>1e-8 for x,k in zip(path.points[0].positions,ARM,strict=True))
                    or list(path.points[-1].positions)!=[endpoint[k] for k in ARM]
                    or any(endpoint[f]!=lift[f] for f in FINGERS)):
                raise ValueError('reverse path incomplete or endpoints differ')
            rows=[list(p.positions) for p in path.points]
            margin=min(normalized_joint_limit_margin(ARM,row) for row in rows)
            if margin<n.grasp_candidate_prevalidation_min_joint_limit_margin:
                raise ValueError('reverse path lacks required joint limit margin')
            event=n.private_prediction_events[evidence['reverse']['private_prediction_sequence']-1]
            event['release_first_path']=rows
            evidence.update(min_margin=margin,required_margin=n.grasp_candidate_prevalidation_min_joint_limit_margin)
            probe(trial,release_seed=(evidence,endpoint))
        except (IndexError,ValueError,KeyError,TypeError,AttributeError) as exc:
            n.finish_failed('release-first reverse reply: '+str(exc))
    call_prediction(n,query,evidence['reverse'],received,lambda why:n.finish_failed('release-first reverse preview: '+why))


def confirmed(proof,events,confirmation):
    """Bind the reverse seed to the preceding release solution, without replaying its path."""
    from .private_loaded_reverse import ARM,FINGERS
    from .neutral_pre_place import _joints
    from .pick_plan_pipeline import normalized_joint_limit_margin
    e=proof['release_first'];a=e['place_sequence'];b=e['reverse']['private_prediction_sequence']
    if not (type(a) is int and type(b) is int and 0<a<b<confirmation['sequence']<=len(events)):return False
    place,reverse=events[a-1],events[b-1]
    for event,seq,mode in ((place,a,0),(reverse,b,1)):
        req=event['request']
        if (event['sequence']!=seq or event.get('service') or event['executed'] is not False
                or event['mode']!=req['mode'] or req['mode']!=mode or event['errors'] or event['source_validation_errors']
                or event['fraction']!=1. or event['source_acquisition_report']['valid'] is not True
                or req['source_phase']!=event['source_phase'] or req['source_phase']!='APPROACH_WORLD'
                or req['phase']!=event['phase'] or req['phase']!='ATTACHED_DESCENT'
                or event['source_scene_event_sequence']!=confirmation['source_scene_event_sequence']
                or event['source_expected']!=confirmation['source_expected']
                or req['header']['frame_id']!='panda_link0' or req['payload']!=confirmation['request']['payload']):
            return False
    rows=reverse['release_first_path']
    solved=place['release_first_solution']
    r=reverse['request']['start_state']['joint_state']; c=confirmation['request']['start_state']['joint_state']
    start=_joints(r['name'],r['position']);end=_joints(c['name'],c['position'])
    if (not 2<=len(rows)<=4096 or not all(len(row)==7 and all(isfinite(v) for v in row) for row in rows)
            or start!=_joints(solved['name'],solved['position'])
            or any(abs(x-start[k])>1e-8 for x,k in zip(rows[0],ARM)) or rows[-1]!=[end[k] for k in ARM]
            or any(start[f]!=end[f] for f in FINGERS) or e['place_goal']['frame_id']!='panda_link0'
            or place['request']['waypoints']!=[{k:e['place_goal'][k] for k in ('position','orientation')}]
            or reverse['request']['waypoints']!=confirmation['request']['waypoints']):
        return False
    return min(normalized_joint_limit_margin(ARM,row) for row in rows)==e['min_margin']>=e['required_margin']>0
