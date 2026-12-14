from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import math

import pytest
from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation.attachment_calibration import (
    POLICY,reference,proposal,proposal_errors,calibrated_scene,event_errors,unchanged_errors,observation_errors,observe)
from panda_manipulation.payload_contact_session import PayloadContactSession,ros_scene_fields
from panda_manipulation.execution_scene_readback import snapshot_errors
from test_shared_payload_contact import scene

ROOT=Path(__file__).resolve().parents[3]

def pose(z,frame='world',down=False):
    return dict(frame_id=frame,position=dict(x=.52 if frame!='panda_hand' else 0.,y=0.,z=z),
        orientation=dict(x=1. if down else 0.,y=0.,z=0.,w=0. if down else 1.))

def observed():
    return dict(observed_monotonic_s=2.05,joint_received_monotonic_s=2.04,
        sample=dict(sequence=2,received_monotonic_s=2.,pose=pose(.79)),
        feedback=dict(joint_names=[f'panda_joint{i}' for i in range(1,8)]+['panda_finger_joint1','panda_finger_joint2'],
            positions=[0.]*7+[.024,.024],velocities=[0.]*9,header_age_s=.01,receipt_age_s=.01,stamp_ns=2000000000),
        ros_now_ns=2010000000,tf_stamp_ns=2000000000,tf_request='latest_stationary',hand_frame='panda_hand',
        hand_pose=pose(.185,'panda_link0',True))

def evidence():
    frozen=reference(dict(sequence=1,received_monotonic_s=1.,pose=pose(.76)),1.05)
    return proposal(pose(.04,'panda_link0'),pose(.114,'panda_hand',True),frozen,observed(),
        dict(initial_z=.76,current_z=.79,delta_m=.03,minimum_lift_m=.015))

def owned_scene():
    value=scene('ATTACHED_LIFT')
    value['robot_state']['attached_collision_objects'][0]['object']['pose']=dict(
        position=dict(x=0.,y=0.,z=.114),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    return value

def test_proposal_replays_nonzero_calibration_and_preserves_other_scene_fields():
    value=evidence();before=owned_scene();after=calibrated_scene(before,value)
    assert proposal_errors(value)==[]
    assert abs(value['translation_delta_m']-.001)<1e-9
    assert before['allowed_collision_matrix']==after['allowed_collision_matrix']
    assert before['world']==after['world']
    assert snapshot_errors(before,after)
    from panda_manipulation.pick_plan_pipeline import calibrated_object_in_hand_pose
    expected=calibrated_object_in_hand_pose(value['observation']['hand_pose'],value['nominal_object_pose'],
        (.52,0.,.79),(.52,0.,.76))
    assert abs(expected['position']['z']-value['measured_object_in_hand_pose']['position']['z'])<1e-12

@pytest.mark.parametrize('damage',['stale','future_tf','old_tf','moving','open','names','nan','probe','frame','reported','delta','reference','js_stamp','receipt_stamp'])
def test_rejects_invalid_measurement_or_proposal(damage):
    value=evidence()
    if damage=='stale':value['observation']['observed_monotonic_s']=2.2
    elif damage=='future_tf':value['observation']['tf_stamp_ns']=2020000000
    elif damage=='old_tf':value['observation']['tf_stamp_ns']=1700000000
    elif damage=='moving':value['observation']['feedback']['velocities'][0]=.021
    elif damage=='open':value['observation']['feedback']['positions'][-2:]=[.035,.035]
    elif damage=='names':value['observation']['feedback']['joint_names'].pop()
    elif damage=='nan':value['measured_object_in_hand_pose']['position']['x']=math.nan
    elif damage=='probe':value['probe']['minimum_lift_m']=.001
    elif damage=='frame':value['nominal_object_pose']['frame_id']='camera'
    elif damage=='reported':value['measured_object_in_hand_pose']['position']['z']+=.001
    elif damage=='delta':value['translation_delta_m']=.1
    elif damage=='reference':value['reference']['sample']['sequence']=3
    elif damage=='js_stamp':value['observation']['feedback']['stamp_ns']=1900000000
    else:value['observation']['joint_received_monotonic_s']=1.5
    assert proposal_errors(value)

@pytest.mark.parametrize('damage',['payload','arm','finger','sequence','hand','tf'])
def test_changed_or_stale_transaction_observation_is_rejected(damage):
    value=evidence();current=deepcopy(value['observation'])
    if damage=='payload':current['sample']['pose']['position']['x']+=.003
    elif damage=='arm':current['feedback']['positions'][0]=.0011
    elif damage=='finger':current['feedback']['positions'][7]+=.00011
    elif damage=='sequence':current['sample']['sequence']=1
    elif damage=='hand':current['hand_pose']['position']['x']+=.003
    else:current['tf_stamp_ns']=1700000000
    assert unchanged_errors(value,current)

def setup_session(monkeypatch):
    import panda_manipulation.payload_contact_session as module
    value=evidence();before=owned_scene()
    node=NS(active=True,candidate=dict(object_in_hand_pose=deepcopy(value['nominal_object_in_hand_pose'])),failures=[])
    def failed(reason):node.failures.append(reason);node.active=False
    node.finish_failed=failed
    node.test_clock=dict(now=2.05)
    monkeypatch.setattr(module.time,'monotonic',lambda:node.test_clock['now'])
    read,apply=object(),object();session=PayloadContactSession(node,read,apply)
    session.phase='ATTACHED_LIFT';session.expected=deepcopy(before)
    calls=[]
    node.call_place_precheck_service=lambda client,request,success,failure,timeout_s: calls.append(
        NS(client=client,request=request,success=success,failure=failure,timeout=timeout_s))
    return node,session,value,before,read,apply,calls

def reply(call,source):
    response=GetPlanningScene.Response();set_message_fields(response.scene,ros_scene_fields(source))
    call.success(response)

def test_calibration_commits_only_after_read_apply_read_and_updates_owned_model(monkeypatch):
    node,session,value,before,read,apply,calls=setup_session(monkeypatch);continued=[]
    def commit():
        node.candidate['object_in_hand_pose']=deepcopy(value['measured_object_in_hand_pose']);continued.append(True)
    refresh=lambda complete,failed:complete(deepcopy(value['observation']))
    session.calibrate_attachment(value,commit,refresh)
    assert len(calls)==1 and not continued
    reply(calls[0],before)
    assert len(calls)==2 and calls[1].client is apply and not continued
    request=calls[1].request
    assert request.scene.is_diff and request.scene.robot_state.is_diff
    assert not request.scene.world.collision_objects and not request.scene.robot_state.joint_state.name
    assert not request.scene.allowed_collision_matrix.entry_names
    assert not request.scene.allowed_collision_matrix.default_entry_names
    assert len(request.scene.robot_state.attached_collision_objects)==1
    assert node.candidate['object_in_hand_pose']==value['nominal_object_in_hand_pose']
    calls[1].success(ApplyPlanningScene.Response(success=True))
    assert len(calls)==3 and not continued
    after=deepcopy(session.events[-1]['expected']);reply(calls[2],after)
    assert continued==[True] and not session.busy and session.phase=='ATTACHED_LIFT'
    assert snapshot_errors(session.expected,after)==[]
    assert event_errors(session.events[-1],before)==[]
    assert all(call.timeout==2. for call in calls)
    # Contact-only progression must now freeze the measured model, not the old candidate.
    progressed=session.expected_scene(after,'ATTACHED_TRANSFER')
    assert progressed['robot_state']==after['robot_state']

@pytest.mark.parametrize('fault',['foreign','read_timeout','ack','readback','before_drift','after_drift','external_acm'])
def test_transaction_failure_never_commits_or_continues(fault,monkeypatch):
    node,session,value,before,read,apply,calls=setup_session(monkeypatch);continued=[];refresh_count=[0]
    def refresh(complete,failed):
        refresh_count[0]+=1;observation=deepcopy(value['observation'])
        if fault=='before_drift' or fault=='after_drift' and refresh_count[0]==2:
            observation['sample']['pose']['position']['x']+=.003
        complete(observation)
    session.calibrate_attachment(value,lambda:continued.append(True),refresh)
    if fault=='read_timeout':calls[0].failure('bounded timeout')
    else:
        source=deepcopy(before)
        if fault=='foreign':source['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['z']+=.01
        reply(calls[0],source)
        if len(calls)>1:
            calls[1].success(ApplyPlanningScene.Response(success=fault!='ack'))
            if len(calls)>2:
                after=deepcopy(session.events[-1]['expected'])
                if fault=='readback':after['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['z']+=.001
                if fault=='external_acm':
                    after['allowed_collision_matrix']['entry_values'][0]['enabled'][1]=False
                    after['allowed_collision_matrix']['entry_values'][1]['enabled'][0]=False
                reply(calls[2],after)
    assert not continued and node.failures
    assert node.candidate['object_in_hand_pose']==value['nominal_object_in_hand_pose']

def test_pipeline_uses_acknowledged_transaction_before_lift_and_keeps_legacy_path():
    source=(ROOT/'src/panda_manipulation/panda_manipulation/pick_plan_pipeline.py').read_text()
    code=source.split('        def start_owned_attachment_calibration(',1)[1].split('        def calibrate_physical_object_in_hand_pose',1)[0]
    assert code.index('session.calibrate_attachment')>code.index('def committed')
    commit=code.split('def committed():',1)[1].split('session.calibrate_attachment',1)[0]
    assert commit.index("self.candidate['object_in_hand_pose']")<commit.index('next_callback()')
    assert 'if not self.calibrate_physical_object_in_hand_pose()' in source


def test_asynchronous_freshness_checks_gate_apply_and_final_continuation(monkeypatch):
    node,session,value,before,read,apply,calls=setup_session(monkeypatch);continued=[];observations=[]
    session.calibrate_attachment(value,lambda:continued.append(True),
        lambda complete,failed:observations.append((complete,failed)))
    reply(calls[0],before)
    assert len(calls)==1 and len(observations)==1 and session.busy
    observations[0][0](deepcopy(value['observation']))
    assert len(calls)==2 and not continued
    calls[1].success(ApplyPlanningScene.Response(success=True))
    reply(calls[2],deepcopy(session.events[-1]['expected']))
    assert len(observations)==2 and not continued and session.busy
    observations[1][0](deepcopy(value['observation']))
    assert continued==[True]


def test_inactive_node_cannot_commit_a_late_freshness_callback(monkeypatch):
    node,session,value,before,read,apply,calls=setup_session(monkeypatch);continued=[];observations=[]
    session.calibrate_attachment(value,lambda:continued.append(True),
        lambda complete,failed:observations.append(complete))
    reply(calls[0],before)
    node.active=False;observations[0](deepcopy(value['observation']))
    assert not continued and len(calls)==1 and not session.busy


def observer_node(monkeypatch):
    import panda_manipulation.attachment_calibration as module
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import JointState
    clock=dict(wall=2.05,ros=2010000000)
    monkeypatch.setattr(module.time,'monotonic',lambda:clock['wall'])
    transform=TransformStamped();transform.header.stamp.sec=2;transform.header.stamp.nanosec=20000000
    transform.transform.translation.x=.52;transform.transform.translation.z=.185
    transform.transform.rotation.x=1.;transform.transform.rotation.w=0.
    joints=JointState();joints.header.stamp.sec=2
    joints.name=observed()['feedback']['joint_names'];joints.position=observed()['feedback']['positions'];joints.velocity=[0.]*9
    node=NS(active=True,payload_recovery_measurements=NS(samples=[observed()['sample']]),
        latest_joint_state=joints,latest_joint_state_received_monotonic_s=2.,
        tf_buffer=NS(lookup_transform=lambda *args:transform),timers=[],destroyed=[])
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=clock['ros']))
    def create(period,callback,**kwargs):
        timer=NS(period=period,callback=callback,cancelled=False,clock=kwargs.get('clock'))
        timer.cancel=lambda:setattr(timer,'cancelled',True)
        node.timers.append(timer);return timer
    node.create_timer=create;node.destroy_timer=node.destroyed.append
    return node,clock


def test_observer_waits_for_real_clock_alignment_without_restamping(monkeypatch):
    node,clock=observer_node(monkeypatch);completed=[];failed=[]
    observe(node,'panda_link0',completed.append,failed.append)
    assert not completed and not failed and len(node.timers)==1
    clock.update(wall=2.06,ros=2030000000)
    node.timers[0].callback()
    assert len(completed)==1 and not failed
    assert completed[0]['tf_stamp_ns']==2020000000 and completed[0]['ros_now_ns']==2030000000
    assert completed[0]['feedback']['stamp_ns']==2000000000
    assert node.timers[0].cancelled and node.destroyed==node.timers
    node.timers[0].callback();assert len(completed)==1


def test_observer_cannot_wait_beyond_150ms(monkeypatch):
    from rclpy.clock import ClockType
    node,clock=observer_node(monkeypatch);completed=[];failed=[]
    observe(node,'panda_link0',completed.append,failed.append)
    assert node.timers[0].clock.clock_type==ClockType.STEADY_TIME
    clock['wall']=2.21;node.timers[0].callback()
    assert not completed and failed and node.timers[0].cancelled


def test_observer_cancels_without_callback_after_node_stops(monkeypatch):
    node,clock=observer_node(monkeypatch);completed=[];failed=[]
    observe(node,'panda_link0',completed.append,failed.append)
    node.active=False;node.timers[0].callback()
    assert not completed and not failed and node.timers[0].cancelled


@pytest.mark.parametrize('full_pose',[False,True])
def test_complete_new_contact_replay_is_frozen_to_manifest_dependencies(monkeypatch,full_pose):
    import hashlib,json,sys
    import panda_manipulation.attachment_calibration as current
    from panda_manipulation.shared_payload_contact import PHASES,python_readback_errors
    node,session,value,before,read,apply,calls=setup_session(monkeypatch)
    node.active=True;node.candidate.update(object_pose=pose(.76),
        desired_place_object_pose=pose(.76))
    session.phase=None;session.expected=None;session.events=[]
    server=scene('READY_WORLD')
    def service(client,request,success,failure,timeout_s):
        nonlocal server
        if client is apply:
            server=deepcopy(session.events[-1]['expected'])
            success(ApplyPlanningScene.Response(success=True))
        else:
            response=GetPlanningScene.Response();set_message_fields(response.scene,ros_scene_fields(server));success(response)
    node.call_place_precheck_service=service
    for phase in ('READY_WORLD','APPROACH_WORLD','ATTACHED_LIFT'):session.update(phase,lambda:None)
    # This measurement uses world coordinates; its actual hand offset is still 0.115 m.
    if full_pose:
        from test_measured_fk_sampling import full_pose_evidence
        value,observation=full_pose_evidence()
    else:
        observation=deepcopy(value['observation']);observation['hand_pose']=pose(.905,down=True)
        value=proposal(pose(.76),value['nominal_object_in_hand_pose'],value['reference'],observation,value['probe'])
    def committed():node.candidate['object_in_hand_pose']=deepcopy(value['measured_object_in_hand_pose'])
    session.calibrate_attachment(value,committed,lambda complete,failed:complete(deepcopy(observation)))
    for phase in ('ATTACHED_TRANSFER','ATTACHED_DESCENT','RELEASED_CLEARANCE','FINISHED_WORLD'):
        session.update(phase,lambda:None)
    result=dict(final_state='SUCCESS',payload_contact_policy='shared_payload_contacts_v1',
        payload_contact_events=session.events,owned_attachment_calibration_policy=value['policy'],owned_attachment_calibration_count=1,
        calibration_sampling_policy=observation.get('sampling_policy','none'))
    assert python_readback_errors(result)==[]
    modules=('geometry','execution_scene_readback','shared_hand_execution','payload_recovery','shared_recovery',
             'shared_payload_contact','attachment_calibration')
    if full_pose:modules+=('measured_fk_sampling',)
    blobs={f'src/panda_manipulation/panda_manipulation/{name}.py':
        (ROOT/f'src/panda_manipulation/panda_manipulation/{name}.py').read_bytes() for name in modules}
    manifest=dict(files={name:hashlib.sha256(blob).hexdigest() for name,blob in blobs.items()})
    sys.path.insert(0,str(ROOT/'scripts'))
    try:
        from archive_hand_execution_checks import frozen_contact_checker
        checker=frozen_contact_checker('owned_calibration_test',manifest,lambda commit,name:blobs[name],False)
        monkeypatch.setattr(current,'event_errors',lambda *args:pytest.fail('current verifier must not be imported by frozen replay'))
        if full_pose:
            import panda_manipulation.measured_fk_sampling as sampling
            monkeypatch.setattr(sampling,'proof_errors',lambda *args:pytest.fail('current FK proof must not be imported by frozen replay'))
            monkeypatch.setattr(sampling,'base_positions',lambda *args:pytest.fail('current FK projection must not be imported by frozen replay'))
        assert checker(result)==[]
        broken=deepcopy(result);broken['payload_contact_events'][3]['calibration']['translation_delta_m']=.1
        assert checker(broken)
        missing=dict(files={name:digest for name,digest in manifest['files'].items() if not name.endswith('attachment_calibration.py')})
        no_dependency=frozen_contact_checker('missing_calibration_test',missing,lambda commit,name:blobs[name],False)
        assert no_dependency(result)
    finally:sys.path.pop(0)


def test_transaction_wall_budget_includes_freshness_waits(monkeypatch):
    node,session,value,before,read,apply,calls=setup_session(monkeypatch);continued=[];refreshes=[]
    session.calibrate_attachment(value,lambda:continued.append(True),
        lambda complete,failed:refreshes.append(complete))
    reply(calls[0],before);refreshes[0](deepcopy(value['observation']))
    calls[1].success(ApplyPlanningScene.Response(success=True))
    reply(calls[2],deepcopy(session.events[-1]['expected']))
    current=deepcopy(value['observation']);node.test_clock['now']=8.3
    current.update(observed_monotonic_s=8.3,joint_received_monotonic_s=8.29)
    current['sample'].update(received_monotonic_s=8.25,sequence=3)
    refreshes[1](current)
    assert not continued and node.failures and session.events[-1]['elapsed_s']>6.15


@pytest.mark.parametrize('damage',['begin','finish','elapsed'])
def test_raw_transaction_clock_window_cannot_be_regraded(monkeypatch,damage):
    node,session,value,before,read,apply,calls=setup_session(monkeypatch)
    session.calibrate_attachment(value,lambda:None,lambda complete,failed:complete(deepcopy(value['observation'])))
    reply(calls[0],before);calls[1].success(ApplyPlanningScene.Response(success=True))
    reply(calls[2],deepcopy(session.events[-1]['expected']))
    event=deepcopy(session.events[-1]);assert event_errors(event,before)==[]
    if damage=='begin':event['started_monotonic_s']=2.06
    elif damage=='finish':event['completed_monotonic_s']=2.04
    else:event['elapsed_s']=1.
    assert event_errors(event,before)
