from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import pregrasp_correction as correction
from panda_manipulation import stationary_alignment as alignment
from panda_manipulation.command_clearance import SCOPE
from panda_manipulation.shared_arm_timing import trajectory_digest
from test_stationary_alignment import ready


def correction_fixture(monkeypatch):
    node,request,singleton,witness,calls,stopped=ready(monkeypatch)
    for key in alignment.OUTSIDE_GUARDS:
        setattr(node,key,True)
    node.arm_action_deadline_policy=correction.ARM_POLICY
    node.arm_action_deadline_events=[dict(sequence=1,stage='ompl_to_pre_grasp',transport_attempted=True)]
    node.start_scene_admission={'robot_description_sha256':'9'*64}
    request.max_step=.005
    rejected=deepcopy(witness)
    rejected.valid=False;rejected.reason=correction.TARGET_MISS
    rejected.measured_pose.pose.position.x-=.0011
    commands=[];finished=[];clock=[10.]
    monkeypatch.setattr(alignment.time,'monotonic',lambda:clock[0])
    node.handle_successful_trajectory=lambda *args:commands.append(args)
    monkeypatch.setattr(correction,'_proposal',lambda node,target,measured,before,maximum:dict(
        knots=[[.1]*7,[.102]+[.1]*6],proposed_pose=target,model_sha256='9'*64))
    return NS(node=node,request=request,singleton=singleton,witness=witness,rejected=rejected,calls=calls,
              stopped=stopped,commands=commands,finished=finished,clock=clock)


def start(f):
    assert alignment.try_alignment(f.node,alignment.STEP,'pre_grasp_pose',f.request,f.singleton,
                                   lambda:f.finished.append(True))
    f.calls[0][1](f.rejected)


def retimed(f):
    node=f.node
    proposal=f.commands[0][2]
    trajectory=deepcopy(proposal)
    trajectory.joint_trajectory.points[-1].time_from_start.nanosec=170000000
    h=trajectory_digest(trajectory)
    source=node.payload_contact_session.expected
    event=dict(sequence=2,step=alignment.STEP,phase=alignment.PHASE,errors=[],controller_commanded=False,
        executed=False,input_trajectory_sha256=trajectory_digest(proposal),retimed_trajectory_sha256=h,
        execution_trajectory_sha256=h,source_expected=source,source_observed=source,validated_samples=2,
        clearance=dict(policy='phase_world_clearance_v1',scope=SCOPE,sampling_rule='python_joint_distance_0.02',
                       minimum_world_clearance_m=.02,sample_index=1,samples=2,robot_body='panda_hand',
                       world_object='target_cube',wall_time_s=.03))
    action=dict(policy=correction.ARM_POLICY,stage=alignment.STEP,sequence=2,transport_attempted=False,
                outcome='PENDING',sent_monotonic_s=10.)
    node.arm_action_deadline_events.append(action)
    node.arm_action_operation=NS(record=action)
    node.arm_timing_events.append(event)
    return trajectory,event,action


def terminal(f,event,action,*,success=True,fresh=True):
    event.update(controller_commanded=True,executed=success,action_status=4 if success else 6,error_code=1 if success else -4)
    action.update(transport_attempted=True,outcome='SUCCESS' if success else 'FAILED',
                  action_status=4 if success else 6,error_code=1 if success else -4,completed_monotonic_s=10.06)
    if fresh:
        f.node.latest_joint_state.header.stamp.nanosec=30000000
        f.node.latest_joint_state_received_monotonic_s=10.07
        f.node.latest_joint_state.position[0]=.102
        f.node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=5_040_000_000))
    f.clock[0]=10.08
    f.node.record_step(alignment.STEP,True,correction.COMMAND+', executed')
    f.commands[0][4]()


def readback(f):
    node=f.node
    return dict(stationary_alignment_events=node.stationary_alignment_events,arm_timing_events=node.arm_timing_events,
                steps=node.steps,payload_contact_events=node.payload_contact_session.events,
                command_clearance_policy=node.command_clearance_policy,arm_action_deadline_events=node.arm_action_deadline_events,
                start_scene_admission=node.start_scene_admission,**{key:True for key in alignment.OUTSIDE_GUARDS})


@pytest.mark.parametrize('fault',['none','joint_drift','changed_scene','tampered_path','negative_clearance','action_failure',
    'stale_terminal','wrong_final_pose','moved_during_verify'])
def test_guarded_micro_motion_requires_audited_dispatch_and_post_action_fk(monkeypatch,fault):
    f=correction_fixture(monkeypatch);start(f)
    assert len(f.commands)==1 and f.finished==[] and not f.stopped
    trajectory,event,action=retimed(f)
    if fault=='joint_drift':f.node.latest_joint_state.position[0]+=.0002
    if fault=='changed_scene':f.node.payload_contact_session.phase='ATTACHED_LIFT'
    if fault=='tampered_path':trajectory.joint_trajectory.points[-1].positions[0]+=.001
    if fault=='negative_clearance':event['clearance']['minimum_world_clearance_m']=-.0001
    if fault in ('joint_drift','changed_scene','tampered_path','negative_clearance'):
        with pytest.raises(ValueError):f.node.pregrasp_correction_dispatch(trajectory,event)
        assert not f.node.stationary_alignment_events[0]['controller_commanded']
        assert not f.finished and len(f.calls)==1
        return
    f.node.pregrasp_correction_dispatch(trajectory,event)
    with pytest.raises(ValueError):
        f.node.pregrasp_correction_dispatch(trajectory,event)
    if fault=='stale_terminal':
        timers=[]
        fake=NS(cancel=lambda:None)
        f.node.create_timer=lambda _,call,**kw:(timers.append(call) or fake)
        f.node.destroy_timer=lambda timer:None
        terminal(f,event,action,fresh=False)
        assert len(timers)==1 and len(f.calls)==1 and not f.finished
        f.clock[0]+=.151
        timers[0]()
        assert f.stopped and not f.finished and len(f.calls)==1
        return
    terminal(f,event,action,success=fault!='action_failure')
    if fault=='action_failure':
        assert f.stopped and len(f.calls)==1 and not f.finished
        return
    assert len(f.calls)==2 and not f.finished
    if fault=='wrong_final_pose':
        f.witness.measured_pose.pose.position.x-=.0011
    if fault=='moved_during_verify':
        f.node.latest_joint_state.position[0]+=.001
    f.calls[1][1](f.witness)
    if fault!='none':
        assert f.stopped and not f.finished and alignment.readback_errors(readback(f))
        return
    assert f.finished==[True] and not f.stopped and f.node.pregrasp_correction_dispatch is None
    proof=readback(f)
    assert not alignment.readback_errors(proof)
    altered=deepcopy(proof)
    altered['stationary_alignment_events'][0]['correction']['verification_start']['received_monotonic_s']=10.05
    assert alignment.readback_errors(altered)
    altered=deepcopy(proof)
    altered['arm_timing_events'][-1]['input_trajectory_sha256']='0'*64
    assert alignment.readback_errors(altered)
    altered=deepcopy(proof)
    altered['stationary_alignment_events'][0]['correction']['knots'][-1][6]+=.001
    assert alignment.readback_errors(altered)


@pytest.mark.parametrize('fault',['already_in_tolerance','too_far','wrong_orientation','scene_mismatch',
                                 'legacy_route','unowned_action','different_rejection','step_exceeded'])
def test_only_the_bounded_stationary_translation_miss_can_propose_motion(monkeypatch,fault):
    f=correction_fixture(monkeypatch)
    pose=f.rejected.measured_pose.pose
    if fault=='already_in_tolerance':pose.position.x=.3492
    if fault=='too_far':pose.position.x=.344
    if fault=='wrong_orientation':pose.orientation.z=.01
    if fault=='scene_mismatch':f.rejected.source_scope.world.collision_objects.clear()
    if fault=='legacy_route':f.node.online_outside_connection=False
    if fault=='unowned_action':f.node.arm_action_deadline_policy='none'
    if fault=='different_rejection':f.rejected.reason='alignment scene phase differs'
    if fault=='step_exceeded':f.request.max_step=.001
    start(f)
    assert f.stopped and not f.commands and not f.finished


def test_installed_analytic_correction_keeps_fixed_wrist_and_exact_target():
    from hashlib import sha256
    from panda_manipulation.admission_model import installed_descriptions
    from panda_manipulation.outside_route import pose
    from panda_manipulation_cpp.endpoint_fk import EndpointFk

    xml,_=installed_descriptions('stock')
    node=NS(get_parameter=lambda _:NS(value=xml),
            start_scene_admission={'robot_description_sha256':sha256(xml.encode()).hexdigest()})
    initial=[0.,-.785,0.,-2.356,0.,1.571,.785]
    origin=pose(EndpointFk(xml).pose(initial))
    target=deepcopy(origin)
    target['position']['x']+=.0013
    result=correction._proposal(node,target,origin,dict(positions=initial+[.035,.035]),.005)
    assert result['knots'][0]==initial
    assert all(abs(knot[-1]-initial[-1])<1e-9 for knot in result['knots'])
    assert max(correction._gap(target,result['proposed_pose']))<=1e-5
    assert 0.<correction._path_length(result['knots'])<=correction.MAX_PATH_RAD
