from concurrent.futures import Future
from copy import deepcopy
from types import SimpleNamespace as NS
import pytest
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.payload_contact_session import ros_scene_fields
from panda_manipulation.start_scene_admission import scene_record,joint_record
from panda_manipulation.outside_scene_handoff import SceneAgreement,replay_scene,producer_agrees
from test_shared_payload_contact import scene as held
from test_start_scene_admission import fixture,joints


def test_scene_server_graph_duplicate_is_not_a_verified_authority():
    from panda_manipulation.outside_scene_handoff import ORIGIN,discover_scene_providers
    names=[('move_group','/'),('private_monitor','/')]
    services={'move_group':[(ORIGIN,['panda_manipulation_cpp/srv/ReadSceneOrigin'])],
              'private_monitor':[('/get_planning_scene',['moveit_msgs/srv/GetPlanningScene'])]}
    node=NS(get_node_names_and_namespaces=lambda:names,get_service_names_and_types_by_node=lambda n,ns:services[n])
    g=discover_scene_providers(node)
    assert g['providers']['/get_planning_scene']==['/private_monitor'] and not g['per_rpc_authenticated']
    names.append(('move_group','/'))
    assert discover_scene_providers(node)['provider_name_multiplicity']['/move_group']==2
    names.append(('other','/'));services['other']=services['private_monitor']
    with pytest.raises(ValueError,match='ambiguous'):discover_scene_providers(node)


def test_only_a_stable_fully_empty_service_graph_is_eligible_for_reobservation():
    from panda_manipulation.outside_scene_handoff import EmptySceneProviderGraph,ORIGIN,discover_scene_providers

    services=[]
    names=[('move_group','/')]
    node=NS(get_node_names_and_namespaces=lambda:names,get_service_names_and_types_by_node=lambda n,ns:services)
    with pytest.raises(EmptySceneProviderGraph) as refusal:
        discover_scene_providers(node)
    assert refusal.value.providers=={ORIGIN:[],'/get_planning_scene':[]}
    services.append((ORIGIN,['panda_manipulation_cpp/srv/ReadSceneOrigin']))
    with pytest.raises(ValueError,match='ambiguous') as partial:
        discover_scene_providers(node)
    assert not isinstance(partial.value,EmptySceneProviderGraph)


def reobservation_fixture():
    from rclpy.clock import ClockType
    from panda_manipulation.outside_scene_handoff import EmptySceneProviderGraph,ORIGIN

    times=[1.010]
    counts={ORIGIN:0,'/get_planning_scene':0}
    ready=[];refused=[];callbacks=[];cancelled=[];destroyed=[];observed=[]
    valid=dict(providers={ORIGIN:['/move_group'],'/get_planning_scene':['/move_group']},
               elapsed_s=0.,unrelated_nodes_gone=0,per_rpc_authenticated=False,
               provider_name_multiplicity={'/move_group':1})

    def timer(period, callback, *, clock):
        assert period==.020 and clock.clock_type==ClockType.STEADY_TIME
        callbacks.append(callback)
        return NS(cancel=lambda:cancelled.append(True))

    def observe(_):
        observed.append(times[0])
        return deepcopy(valid)

    node=NS(count_services=counts.__getitem__,create_timer=timer,active=True,
            destroy_timer=destroyed.append)
    first=EmptySceneProviderGraph({ORIGIN:[],'/get_planning_scene':[]},1.,1.005)
    return NS(node=node,first=first,times=times,counts=counts,ready=ready,refused=refused,
              callbacks=callbacks,cancelled=cancelled,destroyed=destroyed,observed=observed,
              observe=observe,valid=valid,now=lambda:times[0])


def test_empty_graph_reobserved_once_on_steady_timer_with_real_unique_service_counts():
    from panda_manipulation.outside_scene_handoff import schedule_scene_graph_reobservation,validate_scene_graph_reobservation

    h=reobservation_fixture()
    schedule_scene_graph_reobservation(h.node,h.first,h.ready.append,h.refused.append,now=h.now,observe=h.observe)
    assert not h.ready and not h.observed and len(h.callbacks)==1
    h.times[0]=1.035
    h.counts.update(dict.fromkeys(h.counts,1))
    h.callbacks[0]()
    h.callbacks[0]()
    assert len(h.ready)==len(h.destroyed)==len(h.cancelled)==len(h.observed)==1 and not h.refused
    evidence=validate_scene_graph_reobservation(h.ready[0])
    assert evidence['first_providers']==h.first.providers and evidence['second_observed']==1.035
    assert evidence['first_service_counts']==dict.fromkeys(h.counts,0)


@pytest.mark.parametrize('fault',['expired_timer','late_observation','partial','duplicate_count','duplicate_node',
                                  'missing_count','changed_graph','inactive'])
def test_empty_graph_timer_refuses_incomplete_ambiguous_or_stale_second_observation(fault):
    from panda_manipulation.outside_scene_handoff import ORIGIN,schedule_scene_graph_reobservation

    h=reobservation_fixture()
    def read(node):
        result=h.observe(node)
        if fault=='late_observation':h.times[0]=1.151
        if fault=='partial':result['providers'][ORIGIN]=[]
        if fault=='duplicate_node':result['provider_name_multiplicity']['/move_group']=2
        if fault=='changed_graph':raise ValueError('graph changed')
        return result

    schedule_scene_graph_reobservation(h.node,h.first,h.ready.append,h.refused.append,now=h.now,observe=read)
    h.times[0]=1.151 if fault=='expired_timer' else 1.035
    h.node.active=fault!='inactive'
    h.counts.update(dict.fromkeys(h.counts,1))
    if fault=='duplicate_count':h.counts[ORIGIN]=2
    if fault=='missing_count':h.counts[ORIGIN]=0
    h.callbacks[0]()
    h.callbacks[0]()
    assert not h.ready and len(h.refused)==(0 if fault=='inactive' else 1)
    assert len(h.observed)==(0 if fault in ('inactive','expired_timer') else 1)
    assert len(h.cancelled)==len(h.destroyed)==1


@pytest.mark.parametrize('fault',['first_conflict','too_late_to_start'])
def test_empty_graph_reobservation_is_not_scheduled_with_conflict_or_expired_budget(fault):
    from panda_manipulation.outside_scene_handoff import ORIGIN,schedule_scene_graph_reobservation

    h=reobservation_fixture()
    if fault=='first_conflict':h.counts[ORIGIN]=2
    else:h.times[0]=1.149
    with pytest.raises(ValueError,match='conflicting|deadline'):
        schedule_scene_graph_reobservation(h.node,h.first,h.ready.append,h.refused.append,now=h.now,observe=h.observe)
    assert not h.callbacks and not h.observed and not h.ready


@pytest.mark.parametrize('damage',[None,'stale_joint','same_joint_stamp','moved','graph_receipt','scope','missing_receipt'])
def test_replay_binds_unique_graph_and_new_stationary_feedback_to_protected_start(damage):
    from panda_manipulation.outside_handoff import replay_handoffs
    from panda_manipulation.outside_scene_handoff import ORIGIN,schedule_scene_graph_reobservation
    from test_start_scene_admission import record

    h=reobservation_fixture()
    schedule_scene_graph_reobservation(h.node,h.first,h.ready.append,h.refused.append,now=h.now,observe=h.observe)
    h.times[0]=1.035
    h.counts.update(dict.fromkeys(h.counts,1))
    h.callbacks[0]()
    graph=h.ready[0]
    old=record()
    old['joint_state']=joint_record(joints(),20.001,.001,steady_now_s=1.)
    message=joints()
    message.header.stamp.nanosec=25_000_000
    measured=joint_record(message,20.026,.001,steady_now_s=1.040)
    graph['empty_graph_reobservation'].update(measured_start=measured,resumed=1.042)
    task=dict(scene_authority_graph=deepcopy(graph),initial_scene_graph_reobservation=graph,
              outside_live_events=[],outside_handoffs=[],start_scene_admission=old,
              final_state='SUCCESS',use_scene_origin=True,fixed_pad_diagnostic=True)
    if damage=='stale_joint':
        measured['received_monotonic_s']=1.003
        measured['receipt_age_s']=measured['observed_monotonic_s']-measured['received_monotonic_s']
    elif damage=='same_joint_stamp':
        measured['stamp_ns']=old['joint_state']['stamp_ns']
        measured['header_age_s']=measured['ros_now_s']-measured['stamp_ns']*1e-9
    elif damage=='moved':
        measured['positions'][0]+=.002
    elif damage=='graph_receipt':
        graph['empty_graph_reobservation']['second_service_counts'][ORIGIN]=2
    elif damage=='scope':
        task['fixed_pad_diagnostic']=False
    elif damage=='missing_receipt':
        del task['initial_scene_graph_reobservation']
    if damage:
        if damage in ('stale_joint','same_joint_stamp','moved','graph_receipt'):
            task['scene_authority_graph']=deepcopy(graph)
        with pytest.raises(ValueError):
            replay_handoffs(task)
    else:
        replay_handoffs(task)


def setup():
    g,r=fixture();fb=joint_record(joints(),20.01,.001,check_home=False,steady_now_s=1.)
    adm=dict(active_scene=scene_record(r,g,fb,'panda'),expected_geometry=g)
    phase='ATTACHED_DESCENT';owner=held(phase);fields=ros_scene_fields(owner)
    set_message_fields(r.robot_state,fields['robot_state']);set_message_fields(r.allowed_collision_matrix,fields['allowed_collision_matrix'])
    r.robot_state.joint_state.header.stamp.sec=0
    pending=[]
    def call(req):
        assert req.components.components==1023
        f=Future();pending.append(f);return f
    client=NS(srv_name='/get_planning_scene',service_is_ready=lambda:True,call_async=call,remove_pending_request=lambda f:f.cancel())
    node=NS(precheck_scene_client=client,start_scene_admission=adm,payload_contact_session=NS(events=[dict(sequence=4)]))
    event=dict(started=1.,phase=phase)
    return SceneAgreement(node,event,owner),r,fb,pending,dict(start_scene_admission=adm,payload_contact_events=[dict(sequence=4,expected=owner,phase=phase)])


def advanced(fb,tick):
    return dict(fb,stamp_ns=fb['stamp_ns']+tick,received_monotonic_s=1.+tick*.001)


def test_two_distinct_scene_reads_and_advancing_feedback_required():
    gate,raw,fb,futures,task=setup()
    assert not gate.poll(fb,1.)
    stalled=deepcopy(raw);stalled.robot_state.joint_state.position[5]+=.00695
    futures[0].set_result(NS(scene=stalled))
    assert not gate.poll(fb,1.001)
    assert not gate.poll(advanced(fb,5),1.006)
    assert not gate.poll(advanced(fb,10),1.01) and len(futures)==1
    assert not gate.poll(advanced(fb,28),1.028) and len(futures)==2
    futures[1].set_result(NS(scene=raw))
    final=advanced(fb,32)
    assert gate.poll(final,1.033)
    gate.event.update(status='ACCEPTED',accepted=final)
    replay_scene(gate.event,task)
    for field,value in [('positions',gate.reads[0]['observed']['positions']),('stamp_ns',21_000_000_000),('static_hash','different')]:
        damaged=deepcopy(gate.event);damaged['scene_reads'][-1]['observed'][field]=value
        with pytest.raises(ValueError):replay_scene(damaged,task)


@pytest.mark.parametrize('fault',['diff','box','attachment','gross','nonfinite','stamp','missing'])
def test_refuse_invalid_scene_without_reissuing(fault):
    gate,r,fb,pending,_=setup()
    assert not gate.poll(fb,1.)
    if fault=='diff':r.is_diff=True
    if fault=='box':r.world.collision_objects[0].pose.position.x+=.01
    if fault=='attachment':r.robot_state.attached_collision_objects=[]
    if fault=='gross':r.robot_state.joint_state.position[1]+=.04
    if fault=='nonfinite':r.robot_state.joint_state.position[1]=float('nan')
    if fault=='stamp':r.robot_state.joint_state.header.stamp.sec=10
    if fault=='missing':r.robot_state.joint_state.name=r.robot_state.joint_state.name[:-1]
    pending[0].set_result(NS(scene=r))
    with pytest.raises(ValueError):gate.poll(advanced(fb,2),1.003)
    assert len(pending)==1


def test_unanswered_request_expires_and_is_removed():
    gate,_,fb,pending,_=setup();gate.poll(fb,1.)
    with pytest.raises(ValueError,match='deadline'):gate.poll(advanced(fb,151),1.151)
    gate.close();assert pending[0].cancelled()


def test_cached_pose_never_substitutes_for_current_monitor():
    q=[0.]*9;old=[.02]+q[1:];stamp=20_000_000_000
    meta=dict(valid=True,reason='',producer='/move_group',origin_servers=1,standard_servers=1,monitored_topic='/joint_states',requested_stamp_ns=stamp,
              ros_start_ns=stamp+10**6,ros_end_ns=stamp+2*10**6,monitor_before_ns=stamp,monitor_after_ns=stamp,
              synchronized=True,wall_s=.001,joint_names=joints().name,cache_before=old,monitor_before=q,monitor_after=q)
    assert producer_agrees(meta,stamp,q,q)
    assert not producer_agrees(meta,stamp,old,q)
    assert not producer_agrees(dict(meta,synchronized=False,monitor_before_ns=stamp-1),stamp,q,q)
    for damage in (dict(standard_servers=2),dict(origin_servers=0),dict(monitored_topic='/other'),dict(monitor_before_ns=stamp-1),dict(producer='/observer'),
                   dict(ros_end_ns=stamp+150_000_001),dict(monitor_after=[float('nan')]*9)):
        with pytest.raises(ValueError):producer_agrees(dict(meta,**damage),stamp,q,q)


def test_origin_request_has_no_client_positions_and_replays_watermark():
    from panda_manipulation_cpp.srv import ReadSceneOrigin
    from panda_manipulation.outside_scene_handoff import ORIGIN
    old,raw,fb,_,task=setup()
    replies=[]
    def call(req):
        assert type(req) is ReadSceneOrigin.Request and set(req.get_fields_and_field_types())=={'minimum_joint_stamp_ns'}
        assert req.minimum_joint_stamp_ns==fb['stamp_ns']
        future=Future();replies.append(future);return future
    old.node.use_scene_origin=True
    old.node.scene_origin_client=NS(srv_name=ORIGIN,service_is_ready=lambda:True,call_async=call)
    gate=SceneAgreement(old.node,dict(started=1.,phase=old.event['phase']),old.owner)
    task['use_scene_origin']=True
    for j in (0,1):
        assert not gate.poll(advanced(fb,30*j),1.+.03*j)
        reply=ReadSceneOrigin.Response(valid=True,producer='/move_group',origin_servers=1,standard_servers=1,monitored_topic='/joint_states',
              requested_stamp_ns=fb['stamp_ns'],ros_start_ns=fb['stamp_ns']+100,ros_end_ns=fb['stamp_ns']+200,
              monitor_before_ns=fb['stamp_ns']-1+j,monitor_after_ns=fb['stamp_ns']+j,synchronized=bool(j),
              joint_names=fb['names'],cache_before=fb['positions'],monitor_before=fb['positions'],
              monitor_after=fb['positions'],wall_s=.001,scene=raw)
        replies[-1].set_result(reply)
        final=advanced(fb,30*j+2);assert gate.poll(final,1.003+.03*j)==bool(j)
    gate.event.update(status='ACCEPTED',accepted=final)
    replay_scene(gate.event,task)
    wrong=deepcopy(gate.event);wrong['scene_reads'][1]['origin']['requested_stamp_ns']+=1
    with pytest.raises(ValueError):replay_scene(wrong,task)


@pytest.mark.parametrize('fault', [
    None,'disabled','two_ticks','rollback','stale','ambiguous','repeat','unconfirmed','geometry','deadline',
])
def test_one_tick_unconfirmed_origin_requires_a_new_authoritative_scene(fault):
    from panda_manipulation_cpp.srv import ReadSceneOrigin
    from panda_manipulation.outside_scene_handoff import CLOCK_UNCONFIRMED,ORIGIN
    old,raw,fb,_,task=setup()
    stamp=fb['stamp_ns']
    replies=[]

    def call(req):
        assert req.minimum_joint_stamp_ns==stamp
        future=Future();replies.append(future);return future

    old.node.use_scene_origin=True
    old.node.scene_origin_client=NS(srv_name=ORIGIN,service_is_ready=lambda:True,call_async=call)
    gate=SceneAgreement(old.node,dict(started=1.,phase=old.event['phase']),old.owner,
                        allow_clock_confirmation=fault!='disabled')
    task['use_scene_origin']=True
    assert not gate.poll(fb,1.)
    # The rejected reply is deliberately not a usable PlanningScene.
    ignored=deepcopy(raw);ignored.is_diff=True
    lag=dict(valid=False,reason='inconsistent producer clock',producer='/move_group',origin_servers=1,
             standard_servers=1,monitored_topic='/joint_states',requested_stamp_ns=stamp,
             ros_start_ns=stamp+3_000_000,ros_end_ns=stamp+3_000_000,
             monitor_before_ns=stamp+4_000_000,monitor_after_ns=stamp+4_000_000,synchronized=True,
             joint_names=fb['names'],cache_before=fb['positions'],monitor_before=fb['positions'],
             monitor_after=fb['positions'],wall_s=.001,scene=ignored)
    if fault=='two_ticks':lag['monitor_after_ns']+=1_000_000
    if fault=='rollback':lag['ros_start_ns']+=1
    if fault=='stale':lag['requested_stamp_ns']-=1
    if fault=='ambiguous':lag['standard_servers']=2
    replies[0].set_result(ReadSceneOrigin.Response(**lag))
    if fault in ('disabled','two_ticks','rollback','stale','ambiguous'):
        with pytest.raises(ValueError,match='scene producer refused'):gate.poll(advanced(fb,5),1.006)
        assert len(replies)==1 and gate.reads[0]['status']=='PENDING'
        return
    assert not gate.poll(advanced(fb,5),1.006)
    assert gate.reads[0]['status']==CLOCK_UNCONFIRMED and 'observed' not in gate.reads[0]
    assert not gate.poll(advanced(fb,20),1.021) and len(replies)==1
    if fault=='deadline':
        with pytest.raises(ValueError,match='deadline'):gate.poll(advanced(fb,151),1.152)
        assert len(replies)==1
        return
    assert not gate.poll(advanced(fb,28),1.029) and len(replies)==2
    reply=dict(lag,valid=True,reason='',scene=raw,ros_start_ns=stamp+8_000_000,ros_end_ns=stamp+9_000_000,
               monitor_before_ns=stamp+7_000_000,monitor_after_ns=stamp+9_000_000)
    if fault=='repeat':reply=lag
    if fault=='unconfirmed':reply.update(ros_start_ns=stamp+3_000_000)
    if fault=='geometry':reply['scene']=ignored
    replies[1].set_result(ReadSceneOrigin.Response(**reply))
    final=advanced(fb,32)
    if fault:
        with pytest.raises(ValueError):gate.poll(final,1.033)
        assert len(replies)==2 and gate.reads[1]['status']=='PENDING'
        return
    assert gate.poll(final,1.033)
    assert [r['status'] for r in gate.reads]==[CLOCK_UNCONFIRMED,'MATCHED']
    gate.event.update(status='ACCEPTED',accepted=final)
    replay_scene(gate.event,task,allow_clock_confirmation=True)
    with pytest.raises(ValueError):replay_scene(gate.event,task)
    for index,key in ((0,'monitor_after_ns'),(1,'ros_start_ns'),(1,'monitor_before_ns')):
        damaged=deepcopy(gate.event);damaged['scene_reads'][index]['origin'][key]=stamp+3_000_000
        with pytest.raises(ValueError):replay_scene(damaged,task,allow_clock_confirmation=True)
