"""Synthetic bounded-admission checks, not physical repair acceptance."""
from copy import deepcopy
from math import radians
from types import SimpleNamespace as NS
import pytest

from panda_manipulation.payload_settling import SettlingWindow,SPEC,event_errors
from panda_manipulation.geometry import quaternion_from_euler


def row(at,sequence=None,angle=0.,x=.52):
    sample=dict(sequence=round(at*20)+1 if sequence is None else sequence,received_monotonic_s=at,
        pose=dict(frame_id='world',position=dict(x=x,y=0.,z=.79),orientation=quaternion_from_euler(radians(angle),0.,0.).as_dict()))
    feedback=dict(joint_names=[f'panda_joint{i}' for i in range(1,8)]+['panda_finger_joint1','panda_finger_joint2'],
        positions=[0.]*7+[.025,.025],velocities=[0.]*9,header_age_s=.01,receipt_age_s=.01)
    return sample,feedback,at


def stable():
    window=SettlingWindow(0.)
    for i in range(21):window.add(*row(i*.05))
    return window


def test_minimum_hold_rejects_an_early_stable_plateau_and_accepts_a_complete_window():
    window=SettlingWindow(0.)
    for i in range(20):assert window.add(*row(i*.05)) is False
    assert window.add(*row(1.)) is True
    event=window.event()
    assert event_errors(event)==[] and event['completed_monotonic_s']==1.
    assert event['action_commanded'] is event['computation_budget_excluded'] is False


@pytest.mark.parametrize('payload,calibration,budget,success',[
    ('shared_payload_settling_v1','python_owned_attachment_pose_calibration_v2','shared_task_computation_budget_v1',True),
    ('shared_payload_settling_reset_v2','python_owned_attachment_pose_calibration_v2','shared_task_computation_budget_v1',True),
    ('none','auto','none',True),
    ('shared_payload_settling_v1','auto','shared_task_computation_budget_v1',False),
    ('shared_payload_settling_v1','python_owned_attachment_pose_calibration_v2','none',False),
    ('unknown','python_owned_attachment_pose_calibration_v2','shared_task_computation_budget_v1',False)])
def test_early_constructor_gate_uses_declared_parameters_not_later_attributes(payload,calibration,budget,success):
    import ast
    from pathlib import Path
    from panda_manipulation import pick_plan_pipeline
    tree=ast.parse(Path(pick_plan_pipeline.__file__).read_text())
    cls=next(node for node in ast.walk(tree) if isinstance(node,ast.ClassDef) and node.name=='PickPlanPipeline')
    constructor=next(node for node in cls.body if isinstance(node,ast.FunctionDef) and node.name=='__init__')
    start=next(i for i,node in enumerate(constructor.body) if isinstance(node,ast.ImportFrom) and node.module=='payload_settling')
    stop=next(i for i,node in enumerate(constructor.body[start:],start) if isinstance(node,ast.Assign)
        and any(isinstance(target,ast.Attribute) and target.attr=='payload_settling_events' for target in node.targets))
    wrapper=ast.parse('def initialise(self, requested_calibration, FULL_POSE_POLICY): pass')
    wrapper.body[0].body=constructor.body[start:stop+1]
    ast.fix_missing_locations(wrapper)
    namespace=dict(__name__='panda_manipulation.pick_plan_pipeline',__package__='panda_manipulation')
    exec(compile(wrapper,'actual_constructor_gate','exec'),namespace)
    values=dict(payload_settling_policy=payload,computation_budget_policy=budget)
    node=NS(get_parameter=lambda name:NS(value=values[name]))
    assert not hasattr(node,'computation_budget_policy')
    if success:
        namespace['initialise'](node,calibration,'python_owned_attachment_pose_calibration_v2')
        assert node.payload_settling_policy==payload and node.payload_settling_events==[]
    else:
        with pytest.raises(ValueError):namespace['initialise'](node,calibration,'python_owned_attachment_pose_calibration_v2')


def test_delayed_rotation_needs_a_new_stable_window_not_a_relaxed_angle_limit():
    window=SettlingWindow(0.)
    for i in range(21):
        at=i*.05;angle=0. if at<.85 else 1.9
        assert window.add(*row(at,angle=angle)) is False
    accepted=False
    for i in range(21,25):
        accepted=window.add(*row(i*.05,angle=1.9))
        if accepted:break
    assert accepted and event_errors(window.event())==[]
    assert SPEC['rotation_reference_tolerance_rad']==radians(.25)


@pytest.mark.parametrize('fault',['stale','frame','sequence','relabel','moving','open','robot','future','nan'])
def test_unfresh_relabelled_or_nonstationary_feedback_is_not_admitted(fault):
    window=SettlingWindow(0.);window.add(*row(0.))
    sample,feedback,at=row(.05)
    if fault=='stale':sample['received_monotonic_s']=-.2
    elif fault=='frame':sample['pose']['frame_id']='panda_link0'
    elif fault=='sequence':sample['sequence']=0
    elif fault=='relabel':sample['sequence']=1
    elif fault=='moving':feedback['velocities'][0]=.0201
    elif fault=='open':feedback['positions'][7]=.04
    elif fault=='robot':feedback['positions'][0]=.0011
    elif fault=='future':sample['received_monotonic_s']=.1
    else:sample['pose']['orientation']['w']=float('nan')
    with pytest.raises(ValueError):window.add(sample,feedback,at)


def test_duplicate_samples_and_large_observation_gaps_cannot_fabricate_coverage():
    window=SettlingWindow(0.)
    for i in range(21):
        at=i*.05;sample,feedback,_=row(at)
        sample['sequence']=1;sample['received_monotonic_s']=0.
        if at<=.15:assert not window.add(sample,feedback,at)
    gap=SettlingWindow(0.)
    for at in (0.,.1,.2,.4,.5,.6,.8,.9,1.):assert gap.add(*row(at)) is False


@pytest.mark.parametrize('fault',['bool_contract','drop','order','early','relax','extra'])
def test_raw_event_replay_rejects_modified_decisions_or_limits(fault):
    event=stable().event()
    if fault=='bool_contract':event['contract']['minimum_hold_s']=True
    elif fault=='drop':event['observations']=event['observations'][-3:]
    elif fault=='order':event['observations'].reverse()
    elif fault=='early':event['completed_monotonic_s']=.9
    elif fault=='relax':event['contract']['rotation_reference_tolerance_rad']=radians(1.)
    else:event['observations'].append(deepcopy(event['observations'][-1]))
    assert event_errors(event)


def test_deadline_and_capacity_are_fixed_and_refusal_has_no_success_event():
    window=SettlingWindow(0.)
    with pytest.raises(ValueError):window.event()
    with pytest.raises(ValueError):window.add(*row(2.001))
    for i in range(128):assert window.add(*row(i*.001,sequence=i+1)) is False
    with pytest.raises(ValueError):window.add(*row(.128,sequence=129))


def test_bridge_requires_unchanged_fresh_payload_and_joint_feedback():
    from panda_manipulation.payload_settling import measurement_bridge
    event=stable().event();sample,feedback,at=row(1.05)
    measurement_bridge(event,sample,feedback,at)
    changed=deepcopy(sample);changed['pose']['position']['x']+=.0006
    with pytest.raises(ValueError):measurement_bridge(event,changed,feedback,at)
    changed=deepcopy(sample);changed['pose']['orientation']=quaternion_from_euler(radians(.3),0.,0.).as_dict()
    with pytest.raises(ValueError):measurement_bridge(event,changed,feedback,at)
    with pytest.raises(ValueError):measurement_bridge(event,sample,feedback,1.21)


@pytest.mark.parametrize('excluded',[False,True])
@pytest.mark.parametrize('native',[False,True])
def test_independent_readback_binds_calibration_and_nonexcluded_budget(native,excluded):
    from panda_manipulation.payload_settling import POLICY,readback_errors
    from panda_manipulation.computation_budget import ComputationBudget
    clock=[0.];budget=ComputationBudget(lambda:clock[0]);budget.start();budget.admit('payload_settling')
    if excluded:
        clock[0]=.2;budget.pause_controller('/not-a-settling-controller')
        clock[0]=.4;budget.resume_controller('/not-a-settling-controller',True)
    clock[0]=1.2;budget.finish(True)
    sample,feedback,at=row(1.05)
    observation=dict(sample=sample,feedback=feedback,sampled_monotonic_s=at,observed_monotonic_s=at)
    result=dict(payload_settling_policy=POLICY,payload_settling_contract=deepcopy(SPEC),
        payload_settling_events=[stable().event()],computation_budget=budget.snapshot(),native_payload_calibration=observation,
        payload_contact_events=[dict(calibration=dict(observation=observation))])
    assert bool(readback_errors(result,native)) is excluded
    result['payload_settling_events']=[]
    assert readback_errors(result,native)


def test_owned_calibration_waits_for_settling_before_requesting_fk(monkeypatch):
    from types import MethodType
    from test_placement_precheck import method
    from panda_manipulation import payload_settling,attachment_calibration
    waits=[];fk=[]
    monkeypatch.setattr(payload_settling,'observe',lambda node,complete,failed:waits.append(complete))
    monkeypatch.setattr(attachment_calibration,'observe',lambda *args:fk.append(args))
    node=NS(active=True,payload_settling_policy=payload_settling.POLICY,
        payload_contact_session=NS(phase='ATTACHED_LIFT',expected={}),
        candidate=dict(object_pose={'frame_id':'panda_link0'},object_in_hand_pose={}),
        owned_attachment_calibration_reference={},finish_failed=lambda reason:pytest.fail(reason))
    node.start_owned_attachment_calibration=MethodType(method('start_owned_attachment_calibration',deepcopy=deepcopy),node)
    node.start_owned_attachment_calibration({},lambda:None)
    assert len(waits)==1 and not fk
    waits[0](stable().event())
    assert len(fk)==1


def observer_node(monkeypatch,initial=0.):
    from panda_manipulation import payload_settling as module
    from panda_manipulation.computation_budget import ComputationBudget
    from sensor_msgs.msg import JointState
    clock=[initial];monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    budget=ComputationBudget(lambda:clock[0]);budget.start()
    joint=JointState();joint.name=row(0.)[1]['joint_names'];joint.position=[0.]*7+[.025,.025];joint.velocity=[0.]*9
    node=NS(active=True,computation_budget=budget,payload_settling_events=[],latest_joint_state=joint,
        latest_joint_state_received_monotonic_s=initial,payload_recovery_measurements=NS(samples=[]),timers=[],destroyed=[])
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round((clock[0]+1.)*1e9)))
    def create(period,callback,**kwargs):
        timer=NS(callback=callback,cancelled=False);timer.cancel=lambda:setattr(timer,'cancelled',True)
        node.timers.append(timer);return timer
    node.create_timer=create;node.destroy_timer=node.destroyed.append
    node.start_markers=[];node.demo_state_publisher=NS(publish=node.start_markers.append)
    def update(at,angle=0.):
        clock[0]=at;joint.header.stamp.sec=int(at+1.);joint.header.stamp.nanosec=round(((at+1.)%1.)*1e9)
        node.latest_joint_state_received_monotonic_s=at
        node.payload_recovery_measurements.samples.append(row(at,angle=angle)[0])
    update(initial)
    return module,node,clock,update


def test_async_observer_is_action_free_and_its_wait_is_charged_to_original_budget(monkeypatch):
    module,node,clock,update=observer_node(monkeypatch);complete=[];failed=[]
    module.observe(node,complete.append,failed.append)
    for i in range(1,21):update(i*.05);node.timers[0].callback()
    assert len(complete)==1 and not failed and node.destroyed==node.timers
    assert event_errors(node.payload_settling_events[0])==[]
    assert node.computation_budget.consumed==pytest.approx(1.)
    assert not any(event['kind'].startswith('controller_wait') for event in node.computation_budget.events)


def test_async_observer_waits_for_a_small_future_header_without_restamping(monkeypatch):
    module,node,clock,update=observer_node(monkeypatch);complete=[];failed=[]
    module.observe(node,complete.append,failed.append)
    update(.05);node.latest_joint_state.header.stamp.nanosec=55000000
    original=deepcopy(node.latest_joint_state.header)
    node.timers[0].callback()
    assert not complete and not failed and node.latest_joint_state.header==original
    assert len(node.payload_settling_events[0]['observations'])==1
    for i in range(2,21):update(i*.05);node.timers[0].callback()
    assert len(complete)==1 and not failed


@pytest.mark.parametrize('fault',['timeout','inactive','budget'])
def test_async_timeout_stop_and_budget_exhaustion_never_admit_late_work(monkeypatch,fault):
    module,node,clock,update=observer_node(monkeypatch);complete=[];failed=[]
    if fault=='budget':update(39.5)
    module.observe(node,complete.append,failed.append)
    if fault=='inactive':node.active=False;node.timers[0].callback()
    elif fault=='budget':update(40.01);node.timers[0].callback()
    else:
        for i in range(1,102):
            update(i*.02,angle=i*.2);node.timers[0].callback()
    assert not complete and bool(failed)==(fault!='inactive')
    assert node.timers[0].cancelled and node.destroyed==node.timers
    assert node.payload_settling_events[0]['accepted'] is False
