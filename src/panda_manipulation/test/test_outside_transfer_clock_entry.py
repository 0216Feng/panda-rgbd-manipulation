from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import outside_handoff as handoff
from panda_manipulation import outside_scene_handoff
from panda_manipulation.qualified_python_success import POLICY
from panda_manipulation.start_scene_admission import JointReadbackError,NAMES


FIRST='cartesian_pre_place_transfer_stage_1_of_4'
SECOND='cartesian_pre_place_transfer_stage_2_of_4'


def scene_trial(monkeypatch, *, policy=POLICY, phase='ATTACHED_TRANSFER', prior_executed=True):
    calls=NS(at=10.0,ros_ns=39_239_000_000,feedback=None,observations=0,queries=[],ready=[],failed=[],timers=[])
    q=[0.0,-.78,0.0,-2.3,0.0,1.57,.785,.025,.025]
    initial_stamp=calls.ros_ns+1_000_000
    joint=NS(name=list(NAMES),position=q,velocity=[0.]*9,
             header=NS(stamp=NS(sec=initial_stamp//1_000_000_000,nanosec=initial_stamp%1_000_000_000)))
    error=JointReadbackError('future_joint_stamp','initial joints are future-dated',
                            witness=dict(reason='future_joint_stamp',stamp_ns=initial_stamp,
                                         now_ns=calls.ros_ns,age_ns=-1_000_000))
    scene=NS(phase=phase,busy=False,expected={'owner':'committed'},events=[{'sequence':8}])
    node=NS(payload_contact_session=scene, outside_handoffs=[], require_scene_handoff=True,
            qualified_python_success_path=policy, use_scene_origin=True, enable_held_dispatch=True,
            arm_timing_events=[dict(step=FIRST,executed=prior_executed,controller_commanded=True)],
            held_dispatch_inputs=NS(scene_revision=11,joint_fault_revision=0,pose_fault_revision=0),
            latest_joint_state=joint,latest_joint_state_received_monotonic_s=calls.at-.0005,
            active=True,computation_budget=NS(check=lambda:None),finish_failed=calls.failed.append,
            get_clock=lambda:NS(now=lambda:NS(nanoseconds=calls.ros_ns)),destroy_timer=lambda timer:None)

    def timer(_period,callback,**_kw):
        handle=NS(cancel=lambda:None,callback=callback)
        calls.timers.append(handle)
        return handle

    node.create_timer=timer

    class PureSceneAgreement:
        def __init__(self,owner_node,event,_owner,**_kw):
            event.update(scene_reads=[],scene_endpoint='/move_group/read_scene_origin',
                         scene_owner_sequence=owner_node.payload_contact_session.events[-1]['sequence'])
            self.event=event

        def poll(self,feedback,now):
            calls.queries.append(feedback)
            self.event['scene_reads'].append(dict(before=deepcopy(feedback),sent=now))
            return True

        def close(self):
            pass

    monkeypatch.setattr(outside_scene_handoff,'SceneAgreement',PureSceneAgreement)

    def observe():
        calls.observations+=1
        if calls.feedback is None:
            raise error
        return (None,None,calls.feedback)

    def install_feedback(after=.006,stamp_advance=1_000_000,drift=0.):
        calls.at+=after
        stamp=initial_stamp+stamp_advance
        calls.ros_ns=stamp+1_000_000
        positions=list(q);positions[0]+=drift
        calls.feedback=dict(names=list(NAMES),positions=positions,velocities=[0.]*9,stamp_ns=stamp,
            ros_now_s=calls.ros_ns/1e9,header_age_s=.001,receipt_age_s=.0005,
            observed_monotonic_s=calls.at,received_monotonic_s=calls.at-.0005,
            timestamps_rewritten=False,positions_rewritten=False)
        node.latest_joint_state_received_monotonic_s=calls.feedback['received_monotonic_s']

    handoff.await_owned(node,SECOND,observe,calls.ready.append,now=lambda:calls.at)
    return node,calls,install_feedback


def test_future_receipt_is_discarded_and_only_a_new_sample_reaches_authority(monkeypatch):
    node,calls,new=scene_trial(monkeypatch)
    event=node.outside_handoffs[0]
    wait=event['transfer_clock_entry']
    assert wait['discarded']['age_ns']==-1_000_000 and not calls.queries and not calls.ready
    calls.timers[0].callback()
    assert calls.observations==1 and not calls.queries
    new()
    calls.timers[0].callback()
    assert calls.queries==[calls.feedback] and calls.ready==[(None,None,calls.feedback)]
    assert event['status']=='ACCEPTED' and event['commands']==0 and wait['replacement']==calls.feedback
    handoff.check_transfer_clock_entry(event,wait)
    mutated=deepcopy(wait)
    mutated['replacement']['stamp_ns']=wait['discarded']['stamp_ns']
    with pytest.raises(ValueError):handoff.check_transfer_clock_entry(event,mutated)


@pytest.mark.parametrize('fault',['deadline','changed_scene','changed_fault_revision','drift','no_advancing_joint','clock_regression'])
def test_no_query_or_route_on_bad_replacement(monkeypatch,fault):
    node,calls,new=scene_trial(monkeypatch)
    journal=node.held_dispatch_inputs
    if fault=='deadline':new(after=.155)
    elif fault=='drift':new(drift=.006)
    elif fault=='no_advancing_joint':new(stamp_advance=0)
    elif fault=='clock_regression':calls.ros_ns-=1_000_000
    else:
        new()
        if fault=='changed_scene':journal.scene_revision+=1
        else:journal.pose_fault_revision+=1
    calls.timers[0].callback()
    assert calls.failed and not calls.ready and not calls.queries
    assert node.outside_handoffs[0]['status']=='REFUSED'


@pytest.mark.parametrize('change',[{'policy':None},{'phase':'ATTACHED_DESCENT'},{'prior_executed':False}])
def test_other_scopes_still_refuse_the_future_sample(monkeypatch,change):
    node,calls,_=scene_trial(monkeypatch,**change)
    assert calls.failed and not calls.queries and not calls.ready and not calls.timers
    assert 'transfer_clock_entry' not in node.outside_handoffs[0]
