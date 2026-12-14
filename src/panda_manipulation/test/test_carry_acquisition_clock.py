from copy import deepcopy

import pytest
import yaml
from geometry_msgs.msg import TransformStamped

from panda_manipulation import loaded_transfer_watch as watch
from test_loaded_transfer_watch import context, evidence, pose, sample

BINDING = dict(frame_id='panda_table',world_sha256='a'*64)
CONTRACT = watch.clock_contract(watch.ACQUISITION_CLOCK,BINDING)


def stamped(stamp, parent='panda_table', child='target_cube'):
    value = TransformStamped()
    value.header.frame_id = parent
    value.child_frame_id = child
    value.header.stamp.sec, value.header.stamp.nanosec = divmod(stamp, 10**9)
    value.transform.translation.x = .1
    value.transform.rotation.w = 1.
    return value


def acquisition(sample_row, receipt_offset_ns=0):
    row = deepcopy(sample_row)
    row['receipt'].update(source_frame_id='panda_table', child_frame_id='target_cube',
                          received_ros_ns=row['receipt']['ros_ns']+receipt_offset_ns)
    return row


def test_acquisition_channel_keeps_header_even_if_clock_lags_on_receipt():
    buffer = watch.AcquiredPoseReceipts(BINDING)
    buffer.push_transform(stamped(0),0,1.)
    buffer.push_transform(stamped(2_000_000_000),1_999_000_000,1.1)
    assert buffer.after(0,1_999_000_000) is None
    row = buffer.after(0,2_000_000_000)
    assert row['ros_ns'] == 2_000_000_000 and row['received_ros_ns'] == 1_999_000_000
    assert row['pose'] == pose('world',.1)


@pytest.mark.parametrize('damage',['foreign_parent','foreign_child','regression','duplicate','bad_pose','zero'])
def test_malformed_acquisition_latches_and_never_falls_back(damage):
    buffer = watch.AcquiredPoseReceipts(BINDING)
    buffer.push_transform(stamped(2_000_000_000),2_000_000_000,1.)
    message = stamped(2_034_000_000)
    received_ns = 2_034_000_000
    if damage=='foreign_parent':message.header.frame_id='panda_link0'
    elif damage=='foreign_child':message.child_frame_id='different_object'
    elif damage=='regression':message.header.stamp.sec=1
    elif damage=='duplicate':message.header.stamp.nanosec=0
    elif damage=='bad_pose':message.transform.rotation.w=0.
    elif damage=='zero':message.header.stamp.sec=0;message.header.stamp.nanosec=0
    buffer.push_transform(message,received_ns,1.1)
    buffer.push_transform(stamped(2_100_000_000),2_100_000_000,1.2)
    with pytest.raises(ValueError):buffer.after(0,2_200_000_000)


@pytest.mark.parametrize('source,received',[(2_034_000_000,2_198_000_000),(2_200_000_000,2_034_000_000)])
def test_bad_transport_sample_invalidates_buffer_but_fresh_later_source_recovers(source,received):
    buffer = watch.AcquiredPoseReceipts(BINDING)
    buffer.push_transform(stamped(2_000_000_000),2_000_000_000,1.)
    buffer.push_transform(stamped(source),received,1.1)
    assert buffer.after(0,2_300_000_000) is None
    transport=buffer.transport_readback()
    assert transport['permanent_fault'] is None and transport['rejected_clock_skew']==1
    assert transport['last_clock_rejection']['skew_ns']==received-source
    buffer.push_transform(stamped(2_234_000_000),2_238_000_000,1.2)
    assert buffer.after(0,2_250_000_000)['sequence']==3
    result=dict(loaded_transfer_pose_clock='acquisition',loaded_transfer_pose_world_binding=BINDING,
                start_scene_admission=dict(world_sha256=BINDING['world_sha256']),
                loaded_transfer_pose_transport=buffer.transport_readback())
    assert watch.task_clock_binding(result)==('acquisition',BINDING)
    result['loaded_transfer_pose_transport']['last_clock_rejection']['skew_ns']=0
    with pytest.raises(ValueError,match='does not replay'):
        watch.task_clock_binding(result)


def test_receipt_counterfactual_can_disagree_without_overriding_acquisition_interlock():
    row = acquisition(sample(1,2.),receipt_offset_ns=15_000_000)
    row['ros_ns']+=20_000_000
    row['receipt_time_hand']=dict(hand=pose('world',yaw=2.),tf_ns=2_015_000_000)
    monitor = watch.TransferWatch(context(),lambda _:row,lambda:True,lambda:2.02,clock=watch.ACQUISITION_CLOCK,binding=BINDING)
    monitor.prepare()
    logged, = monitor.record['samples']
    assert logged['passed'] and not logged['receipt_time_counterfactual']['passed']
    with pytest.raises(ValueError):watch.replay_sample(context(),logged,watch.SPEC)
    logged['receipt_time_hand']['tf_ns']-=1
    with pytest.raises(ValueError):watch.replay_sample(context(),logged,CONTRACT)


def test_inflight_does_not_count_sample_acquired_before_command_even_if_received_after():
    now = [2.]
    inputs = [acquisition(sample(1,2.))]
    monitor = watch.TransferWatch(context(),lambda _:inputs.pop(0),lambda:True,lambda:now[0],
                                  clock=watch.ACQUISITION_CLOCK,binding=BINDING)
    monitor.prepare()
    monitor.sent_s = 2.04
    monitor.mark_acquisition_start(2_040_000_000)
    old = acquisition(sample(2,2.03),20_000_000)
    old['receipt']['steady_s']=2.05
    old['steady_s']=2.06
    old['ros_ns']=2_060_000_000
    now[0]=2.06
    inputs.append(old)
    assert monitor.tick() is None and len(monitor.record['samples'])==1
    inputs.append(acquisition(sample(3,2.10,yaw=2.)))
    now[0]=2.10
    assert monitor.tick()==watch.FAILURE+'drift'


def test_persistent_dropped_transport_cannot_hold_action_open():
    now=[2.]
    buffer=[acquisition(sample(1,2.))]
    monitor=watch.TransferWatch(context(),lambda _:buffer.pop(0) if buffer else None,lambda:True,lambda:now[0],
                                clock=watch.ACQUISITION_CLOCK,binding=BINDING)
    monitor.prepare()
    monitor.sent_s=2.
    monitor.mark_acquisition_start(2_000_000_000)
    now[0]=2.251
    assert monitor.tick()==watch.FAILURE+'pose observation gap'
    assert len(monitor.record['samples'])==1


@pytest.mark.parametrize('damage',[None,'contract','floor','receipt','counterfactual','world_hash'])
def test_independent_terminal_replay_requires_selected_clock_and_unchanged_evidence(damage):
    task = evidence(False)
    task['loaded_transfer_pose_clock']='acquisition'
    task['loaded_transfer_pose_world_binding']=BINDING.copy()
    task['start_scene_admission']=dict(world_sha256=BINDING['world_sha256'])
    record = task['arm_action_deadline_events'][0]['loaded_transfer_watch']
    record['contract']=CONTRACT.copy()
    record['acquisition_start_ros_ns']=2_000_000_000
    record['samples']=[acquisition(row) for row in record['samples']]
    tail=record['samples'][-1]
    tail['receipt_time_hand']=dict(hand=tail['hand'],tf_ns=tail['tf_ns'])
    tail.update(watch.replay_sample(record['context'],tail,CONTRACT))
    if damage=='contract':task['loaded_transfer_pose_clock']='receipt'
    elif damage=='floor':record['acquisition_start_ros_ns']=2_110_000_000
    elif damage=='receipt':tail['receipt']['received_ros_ns']+=1
    elif damage=='counterfactual':tail['receipt_time_counterfactual']['passed']=False
    elif damage=='world_hash':task['start_scene_admission']['world_sha256']='b'*64
    assert bool(watch.readback_errors(task)) is (damage is not None)


def test_bridge_is_opt_in_and_preserves_header_and_child_identity():
    from pathlib import Path
    package = Path(__file__).resolve().parents[1]
    bridge, = yaml.safe_load((package/'config/gazebo_acquisition_pose_bridge.yaml').read_text())
    assert bridge==dict(ros_topic_name=watch.ACQUISITION_TOPIC,gz_topic_name='/model/target_cube/pose',
        ros_type_name='geometry_msgs/msg/TransformStamped',gz_type_name='gz.msgs.Pose',direction='GZ_TO_ROS')
    launch=(package/'launch/gazebo_pick.launch.py').read_text()
    assert "DeclareLaunchArgument('loaded_transfer_pose_clock',default_value='receipt'" in launch
    assert "'override_timestamps_with_wall_time':False" in launch


def test_acquisition_parent_is_parsed_and_hashed_from_actual_sdf(tmp_path):
    from hashlib import sha256
    from pathlib import Path
    path = Path(__file__).resolve().parents[1]/'worlds/panda_table.sdf'
    data = path.read_bytes()
    actual = watch.gazebo_world_binding(path)
    assert actual==dict(frame_id='panda_table',world_sha256=sha256(data).hexdigest())
    renamed=tmp_path/'renamed.sdf'
    renamed.write_bytes(data.replace(b'<world name="panda_table">',b'<world name="calibration_scene">'))
    other=watch.gazebo_world_binding(renamed)
    assert other['frame_id']=='calibration_scene' and other['world_sha256']!=actual['world_sha256']
    buffer=watch.AcquiredPoseReceipts(other)
    buffer.push_transform(stamped(2_000_000_000),2_000_000_000,1.)
    with pytest.raises(ValueError,match='differs from bound'):
        buffer.after(0,2_000_000_000)
