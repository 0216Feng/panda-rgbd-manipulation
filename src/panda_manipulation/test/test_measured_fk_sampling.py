from copy import deepcopy
from inspect import unwrap
from types import SimpleNamespace as NS
from pathlib import Path
import hashlib
import sys
import pytest
from moveit_msgs.srv import GetPositionFK
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from panda_manipulation.measured_fk_sampling import POLICY,LEGACY_POLICY,proof_errors,observe_fk,project_response,base_positions
from panda_manipulation.attachment_calibration import observation_errors,proposal,event_errors,calibrated_scene
from test_attachment_calibration import observed,evidence,owned_scene

ROOT=Path(__file__).resolve().parents[3]


def observation():
    value=observed()
    value.pop('tf_stamp_ns');value.pop('tf_request')
    value['sampling_policy']=POLICY
    feedback=value['feedback']
    hand=deepcopy(value['hand_pose']);hand['frame_id']='world';hand['position']['z']+=.72
    base=dict(frame_id='world',position=dict(x=0.,y=0.,z=.72),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    value['fk_sampling']=dict(policy=POLICY,service='/compute_fk',request_frame='world',
        request_state_is_diff=False,request_links=['panda_hand','panda_link0'],response_links=['panda_hand','panda_link0'],response_error_code=1,
        request_joint_names=deepcopy(feedback['joint_names']),request_positions=deepcopy(feedback['positions']),
        request_velocities=deepcopy(feedback['velocities']),request_stamp_ns=feedback['stamp_ns'],
        response_stamp_ns=0,response_stamps_ns=[0,0],response_model_frame='world',response_poses=[hand,base],
        response_pose=deepcopy(value['hand_pose']),started_monotonic_s=2.04,
        completed_monotonic_s=2.05,joint_received_monotonic_s=2.04,ros_now_ns=value['ros_now_ns'])
    return value


def full_pose_evidence(angle_degrees=19., base_yaw_degrees=0.):
    from math import radians
    from panda_manipulation.attachment_calibration import FULL_POSE_POLICY
    from panda_manipulation.geometry import pose_from_dict,PoseSpec,quaternion_from_euler,quaternion_multiply,compose_pose
    old=evidence();value=observation();proof=value['fk_sampling']
    base=pose_from_dict(proof['response_poses'][1])
    base=PoseSpec(base.frame_id,base.position,quaternion_from_euler(0.,0.,radians(base_yaw_degrees)))
    nominal=pose_from_dict(old['nominal_object_pose'])
    initial_world=compose_pose(base,nominal,'world')
    current_world=compose_pose(base,nominal.translated(0.,0.,.03),'world')
    current_world=PoseSpec('world',current_world.position,quaternion_multiply(
        quaternion_from_euler(radians(angle_degrees),0.,0.),initial_world.orientation).normalized())
    old['reference']['sample']['pose']=initial_world.as_dict()
    value['sample']['pose']=current_world.as_dict()
    proof['response_poses']=[compose_pose(base,pose_from_dict(value['hand_pose']),'world').as_dict(),base.as_dict()]
    probe=dict(initial_z=initial_world.position.z,current_z=current_world.position.z,
               delta_m=current_world.position.z-initial_world.position.z,minimum_lift_m=.015)
    result=proposal(old['nominal_object_pose'],old['nominal_object_in_hand_pose'],old['reference'],value,probe,
                    policy=FULL_POSE_POLICY)
    return result,value


@pytest.mark.parametrize('angle',[19.,-19.])
@pytest.mark.parametrize('base_yaw',[0.,90.])
def test_full_pose_calibration_and_placement_recompose_the_upright_object_goal(angle,base_yaw):
    from math import radians,sin,cos
    from panda_manipulation.attachment_calibration import proposal_errors,rotation_distance,FULL_POSE_POLICY
    from panda_manipulation.geometry import pose_from_dict,compose_pose,rotate_vector,Vector3
    from panda_manipulation.pick_plan_pipeline import object_aligned_place_pose
    value,observed_value=full_pose_evidence(angle,base_yaw)
    assert proposal_errors(value)==[] and value['policy']==FULL_POSE_POLICY
    assert value['source']=='simulator_pose_delta_plus_initial_orientation_prior' and value['visual_6d_pose'] is False
    measured=compose_pose(pose_from_dict(observed_value['hand_pose']),
        pose_from_dict(value['measured_object_in_hand_pose']),'panda_link0')
    up=rotate_vector(Vector3(0.,0.,1.),measured.orientation)
    expected=(-sin(radians(angle)),0.,cos(radians(angle))) if base_yaw else (0.,-sin(radians(angle)),cos(radians(angle)))
    assert (up.x,up.y,up.z)==pytest.approx(expected,abs=1e-12)
    desired=dict(frame_id='panda_link0',position=dict(x=.45,y=-.08,z=.041),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    hand=object_aligned_place_pose(desired,value['measured_object_in_hand_pose'])
    placed=compose_pose(pose_from_dict(hand),pose_from_dict(value['measured_object_in_hand_pose']),'panda_link0').as_dict()
    assert placed['position']==pytest.approx(desired['position'],abs=1e-12)
    assert rotation_distance(placed,desired)<1e-7


def test_default_calibration_keeps_its_original_orientation_prior():
    from panda_manipulation.geometry import pose_from_dict,compose_pose
    from panda_manipulation.attachment_calibration import rotation_distance
    full,value=full_pose_evidence()
    original=proposal(full['nominal_object_pose'],full['nominal_object_in_hand_pose'],full['reference'],value,full['probe'])
    measured=compose_pose(pose_from_dict(value['hand_pose']),pose_from_dict(original['measured_object_in_hand_pose']),'panda_link0').as_dict()
    assert original['source']=='simulator_translation_plus_nominal_orientation_prior'
    assert rotation_distance(measured,original['nominal_object_pose'])<1e-7
    assert 'orientation_delta_rad' not in original


@pytest.mark.parametrize('angle',[30.01,-30.01])
def test_full_pose_calibration_rejects_excessive_rotation(angle):
    with pytest.raises(ValueError,match='30 degree'):
        full_pose_evidence(angle)


@pytest.mark.parametrize('key',['orientation_delta_rad','maximum_orientation_delta_rad','maximum_observation_rotation_rad','source','visual_6d_pose'])
def test_full_pose_rotation_source_and_bounds_are_replayed(key):
    from panda_manipulation.attachment_calibration import proposal_errors
    value,_=full_pose_evidence()
    value[key]=True if key=='visual_6d_pose' else 'other' if key=='source' else value[key]+.01
    assert proposal_errors(value)


def test_full_pose_requires_shared_fk_and_rejects_rotating_payload_during_commit():
    from panda_manipulation.attachment_calibration import FULL_POSE_POLICY,unchanged_errors
    value,measurement=full_pose_evidence()
    old=evidence()
    with pytest.raises(ValueError,match='shared measured FK'):
        proposal(old['nominal_object_pose'],old['nominal_object_in_hand_pose'],old['reference'],observed(),old['probe'],policy=FULL_POSE_POLICY)
    from panda_manipulation.geometry import quaternion_from_euler,quaternion_multiply,pose_from_dict
    from math import radians
    changed=deepcopy(measurement)
    q=pose_from_dict(changed['sample']['pose']).orientation
    changed['sample']['pose']['orientation']=quaternion_multiply(quaternion_from_euler(radians(1.1),0.,0.),q).as_dict()
    assert any('rotated' in error for error in unchanged_errors(value,changed))
    same=deepcopy(measurement)
    same['sample']['pose']['orientation']={key:-component for key,component in same['sample']['pose']['orientation'].items()}
    assert unchanged_errors(value,same)==[]


@pytest.mark.parametrize('damage',['zero','nan'])
def test_full_pose_invalid_object_quaternion_fails_before_model_update(damage):
    from panda_manipulation.attachment_calibration import FULL_POSE_POLICY
    full,value=full_pose_evidence()
    value['sample']['pose']['orientation']=dict(x=0.,y=0.,z=0.,w=0.) if damage=='zero' else dict(x=float('nan'),y=0.,z=0.,w=1.)
    with pytest.raises(ValueError):
        proposal(full['nominal_object_pose'],full['nominal_object_in_hand_pose'],full['reference'],value,full['probe'],policy=FULL_POSE_POLICY)


def test_full_pose_transaction_requires_ack_and_exact_orientation_readback(monkeypatch):
    from test_attachment_calibration import setup_session,reply
    from moveit_msgs.srv import ApplyPlanningScene
    from panda_manipulation.attachment_calibration import event_errors
    value,measurement=full_pose_evidence()
    node,session,_,before,read,apply,calls=setup_session(monkeypatch)
    continued=[]
    session.calibrate_attachment(value,lambda:continued.append(True),lambda complete,failed:complete(deepcopy(measurement)))
    reply(calls[0],before)
    assert len(calls)==2 and not continued
    calls[1].success(ApplyPlanningScene.Response(success=True))
    assert len(calls)==3 and not continued
    expected=deepcopy(session.events[-1]['expected'])
    reply(calls[2],expected)
    assert continued==[True] and event_errors(session.events[-1],before)==[]
    wrong=deepcopy(session.events[-1]);wrong['observed']['robot_state']['attached_collision_objects'][0]['object']['pose']['orientation']=dict(x=1.,y=0.,z=0.,w=0.)
    assert event_errors(wrong,before)


@pytest.mark.parametrize('damage',[None,'policy','service','frame','links','code','names','position','velocity','stamp',
    'future','stale','budget','receipt','response_stamp','pose','orientation','diff','local_fk','open','moving','nan'])
def test_fk_proof_binds_frozen_joints_pose_original_clocks_and_budget(damage):
    value=observation();proof=value['fk_sampling'];feedback=value['feedback']
    if damage=='policy':proof['policy']='other'
    elif damage=='service':proof['service']='/other'
    elif damage=='frame':proof['request_frame']='camera'
    elif damage=='links':proof['response_links']=['panda_link8']
    elif damage=='code':proof['response_error_code']=-1
    elif damage=='names':proof['request_joint_names'].reverse()
    elif damage=='position':proof['request_positions'][0]+=.001
    elif damage=='velocity':proof['request_velocities'][0]+=.001
    elif damage=='stamp':proof['request_stamp_ns']-=1
    elif damage=='future':proof['ros_now_ns']=1900000000
    elif damage=='stale':proof['ros_now_ns']=2200000000
    elif damage=='budget':proof['started_monotonic_s']=1.8
    elif damage=='receipt':proof['joint_received_monotonic_s']=1.5
    elif damage=='response_stamp':proof['response_stamp_ns']=-1
    elif damage=='pose':proof['response_pose']['position']['z']+=.001
    elif damage=='orientation':proof['response_pose']['orientation']=dict(x=0.,y=0.,z=0.,w=1.)
    elif damage=='diff':proof['request_state_is_diff']=True
    elif damage=='local_fk':proof['local_fk_matrix_error']=1e-6
    elif damage=='open':feedback['positions'][7:]=[.04,.04];proof['request_positions']=deepcopy(feedback['positions'])
    elif damage=='moving':feedback['velocities'][0]=.021;proof['request_velocities']=deepcopy(feedback['velocities'])
    elif damage=='nan':proof['started_monotonic_s']=float('nan')
    errors=proof_errors(proof,feedback,value['hand_pose'])
    assert bool(errors)==(damage is not None)


def test_calibration_replay_accepts_shared_fk_without_any_tf_stamp():
    value=observation();assert observation_errors(value)==[]
    old=evidence();new=proposal(old['nominal_object_pose'],old['nominal_object_in_hand_pose'],old['reference'],value,old['probe'])
    assert abs(new['translation_delta_m']-.001)<1e-9
    value['sampling_policy']='unknown'
    assert observation_errors(value)


def node_fixture(monkeypatch):
    import panda_manipulation.measured_fk_sampling as module
    clock=dict(wall=2.05,ros=2010000000);monkeypatch.setattr(module.time,'monotonic',lambda:clock['wall'])
    joint=JointState();joint.header.stamp.sec=2;joint.header.frame_id='base_link'
    value=observed();joint.name=value['feedback']['joint_names'];joint.position=value['feedback']['positions'];joint.velocity=[0.]*9
    response=GetPositionFK.Response();response.error_code.val=1;response.fk_link_names=['panda_hand','panda_link0']
    pose=PoseStamped();pose.header.frame_id='world';pose.pose.position.x=.52;pose.pose.position.z=.905
    pose.pose.orientation.x=1.;pose.pose.orientation.w=0.
    base=PoseStamped();base.header.frame_id='world';base.pose.position.z=.72;base.pose.orientation.w=1.
    response.pose_stamped=[pose,base]
    state=dict(ready=False,cancelled=False);future=NS(done=lambda:state['ready'],result=lambda:response,
        cancel=lambda:state.update(cancelled=True))
    requests=[];removed=[]
    def call(request):requests.append(request);return future
    node=NS(active=True,latest_joint_state=joint,latest_joint_state_received_monotonic_s=2.04,
        payload_recovery_measurements=NS(samples=[value['sample']]),timers=[],destroyed=[],
        precheck_fk_client=NS(service_is_ready=lambda:True,call_async=call,remove_pending_request=removed.append))
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=clock['ros']))
    def timer(period,callback,**kwargs):
        item=NS(callback=callback,clock=kwargs['clock'],cancelled=False)
        item.cancel=lambda:setattr(item,'cancelled',True);node.timers.append(item);return item
    node.create_timer=timer;node.destroy_timer=node.destroyed.append
    return node,clock,state,response,requests,removed


def test_async_fk_uses_one_frozen_joint_input_without_restamping_or_tf(monkeypatch):
    from rclpy.clock import ClockType
    node,clock,state,response,requests,removed=node_fixture(monkeypatch);completed=[];failed=[]
    original=deepcopy(node.latest_joint_state)
    observe_fk(node,'panda_link0',completed.append,failed.append)
    assert len(requests)==1 and not completed and not failed
    request=requests[0]
    assert request.robot_state.joint_state.header==original.header and request.header.stamp==original.header.stamp
    assert request.robot_state.joint_state.position==original.position and not request.robot_state.is_diff
    assert node.timers[0].clock.clock_type==ClockType.STEADY_TIME
    node.latest_joint_state.position[0]=.0001
    clock.update(wall=2.06,ros=2020000000);state['ready']=True;node.timers[0].callback()
    assert len(completed)==1 and not failed and not removed
    value=completed[0];assert value['feedback']['positions'][0]==0. and 'tf_stamp_ns' not in value
    assert observation_errors(value)==[] and node.destroyed==node.timers


def test_post_action_fk_waits_for_both_fresh_receipts_before_submission(monkeypatch):
    node,clock,state,_,requests,_=node_fixture(monkeypatch);completed=[];failed=[]
    observe_fk(node,'panda_link0',completed.append,failed.append,after_monotonic_s=2.05)
    assert not requests
    clock.update(wall=2.07,ros=2030000000);node.latest_joint_state_received_monotonic_s=2.06
    node.timers[0].callback()
    assert not requests
    node.payload_recovery_measurements.samples[-1]['received_monotonic_s']=2.065
    state['ready']=True;node.timers[0].callback()
    assert len(requests)==len(completed)==1 and not failed
    assert observation_errors(completed[0])==[]


@pytest.mark.parametrize('fault',['timeout','inactive','response','stale','moving','open'])
def test_observer_does_not_continue_on_failed_or_late_fk(fault,monkeypatch):
    node,clock,state,response,requests,removed=node_fixture(monkeypatch);completed=[];failed=[]
    if fault=='moving':node.latest_joint_state.velocity[0]=.021
    if fault=='open':node.latest_joint_state.position[7]=node.latest_joint_state.position[8]=.04
    observe_fk(node,'panda_link0',completed.append,failed.append)
    if fault=='inactive':node.active=False
    elif fault=='response':state['ready']=True;response.error_code.val=-1
    elif fault=='stale':state['ready']=True;clock['ros']=2200000000
    else:clock['wall']=2.21
    node.timers[0].callback()
    assert not completed and bool(failed)==(fault!='inactive')
    assert all(t.cancelled for t in node.timers)
    if fault in ('timeout','inactive'):assert len(removed)==1 and state['cancelled']


def test_downstream_callback_exceptions_are_not_swallowed_as_sampling_failure(monkeypatch):
    node,clock,state,response,requests,removed=node_fixture(monkeypatch);failed=[]
    def downstream(value):raise RuntimeError('downstream')
    observe_fk(node,'panda_link0',downstream,failed.append)
    state['ready']=True
    with pytest.raises(RuntimeError,match='downstream'):node.timers[0].callback()
    assert not failed


def test_native_and_python_bind_the_same_sampling_contract():
    native=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    method=native.split('  std::unique_ptr<mtc::Task> plan_calibrated_suffix',1)[1].split('  void execute_solution',1)[0]
    assert 'measured_fk_request(feedback, original_joints->header)' in method
    assert 'remove_pending_request(future)' in method and '.15 - (receipt_clock() - sampling_started)' in method
    assert 'local_base.inverse()*state.getGlobalLinkTransform(tool)' in method and 'local_fk_error <= 1e-9' in method
    assert POLICY in method


@pytest.mark.parametrize('damage',[None,'missing_local','mismatched_time','reported_pose'])
def test_native_measurement_replay_binds_shared_fk_and_correct_model_frame(damage):
    from test_native_payload_calibration import measurement
    from panda_manipulation.native_payload_calibration import measurement_errors
    record=measurement();record['sampling_policy']=POLICY
    for key in ('hand_world','nominal_object_world'):
        record[key]['frame_id']='panda_link0';record[key]['position']['z']-=.72
    proof=deepcopy(observation()['fk_sampling']);proof['response_pose']=deepcopy(record['hand_world'])
    proof['local_fk_matrix_error']=0.;record['fk_sampling']=proof
    if damage=='missing_local':proof.pop('local_fk_matrix_error')
    elif damage=='mismatched_time':record['sampled_monotonic_s']+=.01
    elif damage=='reported_pose':proof['response_pose']['position']['x']+=.001
    assert bool(measurement_errors(record))==(damage is not None)


def test_v1_evidence_keeps_its_original_single_link_checks():
    value=observation();proof=value['fk_sampling'];proof.update(policy=LEGACY_POLICY,request_frame='panda_link0',
        request_links=['panda_hand'],response_links=['panda_hand'])
    for key in ('response_poses','response_model_frame','response_stamps_ns'):proof.pop(key)
    value['sampling_policy']=LEGACY_POLICY
    assert not proof_errors(proof,value['feedback'],value['hand_pose'])
    assert not observation_errors(value)


def test_mounting_transform_is_removed_and_world_translation_rotated_into_base():
    value=observation();proof=value['fk_sampling']
    assert abs(project_response(proof['response_poses'])['position']['z']-.185)<1e-12
    root=proof['response_poses'][1];root['orientation']=dict(x=0.,y=0.,z=2**-.5,w=2**-.5)
    first=deepcopy(value['sample']['pose']);second=deepcopy(first);second['position']['x']+=.003
    a,b=base_positions(proof,first,second)
    assert abs(b[0]-a[0])<1e-12 and abs(b[1]-a[1]+.003)<1e-12


@pytest.mark.parametrize('damage',['base_frame','base_translation','base_stamp'])
def test_paired_fk_projection_cannot_hide_changed_base_or_stamp(damage):
    value=observation();proof=value['fk_sampling']
    if damage=='base_frame':proof['response_poses'][1]['frame_id']='camera'
    elif damage=='base_translation':proof['response_poses'][1]['position']['z']+=.001
    else:proof['response_stamps_ns'][1]=-1
    assert proof_errors(proof,value['feedback'],value['hand_pose'])


def test_shared_fk_dependency_replays_only_frozen_source(monkeypatch):
    import panda_manipulation.measured_fk_sampling as current
    old=evidence();value=proposal(old['nominal_object_pose'],old['nominal_object_in_hand_pose'],old['reference'],observation(),old['probe'])
    before=owned_scene();after=calibrated_scene(before,value)
    event=dict(before=before,expected=after,observed=deepcopy(after),calibration=value,calibration_before=observation(),
        calibration_after=observation(),phase='ATTACHED_LIFT',apply_acknowledged=True,errors=[],elapsed_s=.02,
        started_monotonic_s=2.04,completed_monotonic_s=2.06)
    assert not event_errors(event,before)
    names=('geometry','execution_scene_readback','shared_hand_execution','payload_recovery','shared_recovery',
           'shared_payload_contact','attachment_calibration','measured_fk_sampling')
    blobs={f'src/panda_manipulation/panda_manipulation/{name}.py':
        (ROOT/f'src/panda_manipulation/panda_manipulation/{name}.py').read_bytes() for name in names}
    manifest=dict(files={name:hashlib.sha256(blob).hexdigest() for name,blob in blobs.items()})
    sys.path.insert(0,str(ROOT/'scripts'))
    try:
        from archive_hand_execution_checks import frozen_contact_checker
        checker=frozen_contact_checker('measured_fk_test',manifest,lambda commit,name:blobs[name],False)
        frozen=unwrap(checker).__globals__['_owned_attachment_event_checker']
        monkeypatch.setattr(current,'proof_errors',lambda *args:pytest.fail('live checker must not substitute frozen source'))
        assert not frozen(event,before)
        missing=dict(files={name:value for name,value in manifest['files'].items() if not name.endswith('measured_fk_sampling.py')})
        no_source=frozen_contact_checker('missing_fk_test',missing,lambda commit,name:blobs[name],False)
        assert unwrap(no_source).__globals__['_owned_attachment_event_checker'](event,before)
    finally:sys.path.pop(0)
