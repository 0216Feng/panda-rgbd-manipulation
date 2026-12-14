"""No-motion DDS probe: let the tail receive while the task does not spin its clock."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Contact, Contacts
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from panda_manipulation.finger_contact_geometry import FLAT, collision_names
from panda_manipulation.held_dispatch import LiveInputs, TAIL_TOPIC, TARGET, select_contact_clock
from panda_manipulation.held_tail_receiver import HeldTailReceiver, clock_id, validate_receipt


def until(callback, debug=None):
    end = time.monotonic()+3.
    while time.monotonic()<end:
        if callback():
            return
        time.sleep(.002)
    raise AssertionError('DDS observation did not arrive' + (': '+repr(debug()) if debug else ''))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if not os.environ.get('ROS_DOMAIN_ID') or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST':
        parser.error('use an unused ROS_DOMAIN_ID with LOCALHOST discovery')
    for key in ('ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key,None)
    rclpy.init()
    prefix='/held_tail_clock_probe_'+uuid4().hex
    clock_topic=prefix+'/clock'
    contact_topic=prefix+'/contacts'
    tail_topic=prefix+'/tail'
    owner = rclpy.create_node('clock_order_probe_task',cli_args=['--ros-args','-r','/clock:='+clock_topic],
                              parameter_overrides=[Parameter('use_sim_time',value=True)])
    writer = rclpy.create_node('clock_order_probe_writer')
    executor = SingleThreadedExecutor()
    executor.add_node(owner)
    clock = writer.create_publisher(Clock,clock_topic,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    pub = writer.create_publisher(Contacts,contact_topic,10)
    raw=[]
    wire=writer.create_subscription(String,tail_topic,lambda msg:raw.append(msg.data),10)
    tap=SingleThreadedExecutor()
    tap.add_node(writer)
    journal = LiveInputs(contact_profile=FLAT)
    receiver = None
    native = None

    def publish_clock(ns):
        msg=Clock()
        msg.clock.sec,msg.clock.nanosec=divmod(ns,1_000_000_000)
        clock.publish(msg)

    def clock_confirmed(ns):
        executor.spin_once(timeout_sec=.005)
        return owner.get_clock().now().nanoseconds==ns

    def publish_contact(ns):
        msg=Contacts()
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(ns,1_000_000_000)
        for finger in collision_names(FLAT):
            pair=Contact()
            pair.collision1.name=TARGET;pair.collision2.name=finger
            msg.contacts.append(pair)
        pub.publish(msg)

    def tail_seen(ns):
        tap.spin_once(timeout_sec=.001)
        journal.refresh_tail()
        return bool(journal.contacts and journal.contacts[-1]['stamp_ns']==ns)

    def tail_debug():
        return dict(receipt=journal.tail_snapshot_receipt,faults=list(journal.tail_fault_records)[-3:],
                    last=journal.contacts[-1] if journal.contacts else None,raw=raw[-1:])

    def current():
        receipt=journal.refresh_tail(confirm_clock=True)
        validate_receipt(receipt)
        last=journal.contacts[-1]
        at=time.monotonic_ns()
        assert 0<=at-last['wall_ns']<=50_000_000
        assert last['bilateral']
        return select_contact_clock(owner.get_clock().now().nanoseconds,last,receipt,issuer,at)

    try:
        executable=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/held_state_reader'
        receiver=HeldTailReceiver(owner,journal,topic=tail_topic)
        native=subprocess.Popen([str(executable),'--ros-args','-p','tail_only:=true','-p','flat_pad_only:=true',
                                 '-r','/clock:='+clock_topic,'-r','/gazebo/target_cube/contacts:='+contact_topic,
                                 '-r',TAIL_TOPIC+':='+tail_topic],
                                start_new_session=True)
        until(lambda:pub.get_subscription_count()==1 and clock.get_subscription_count()==2)
        issuer=clock_id(owner,clock_topic)
        until(lambda:len(owner.get_publishers_info_by_topic(tail_topic))==1 and
              len(owner.get_subscriptions_info_by_topic(tail_topic))==2 and wire.get_publisher_count()==1)
        time.sleep(4.)
        initial=3_000_000_000
        publish_clock(initial)
        until(lambda:clock_confirmed(initial))
        for i in range(8):
            warm=initial-20_000_000+i*1_000_000
            publish_contact(warm)
            tap.spin_once(timeout_sec=.004)
            journal.refresh_tail()
            if journal.contacts:break
        if not journal.contacts:
            raise AssertionError('receiver missed the DDS warmup: '+repr(tail_debug()))
        stamp=initial+1_000_000
        publish_contact(stamp)
        until(lambda:tail_seen(stamp),tail_debug)
        ahead,ahead_decision=current()
        assert ahead==ahead_decision
        stamp+=1_000_000
        publish_clock(stamp)
        time.sleep(.005)
        publish_contact(stamp)
        until(lambda:tail_seen(stamp),tail_debug)
        still_future,aligned=current()
        assert still_future['age_ns']==-2_000_000 and aligned['decision']=='CONFIRMED'
        until(lambda:clock_confirmed(stamp))
        _,confirmed=current()
        stale_stamp=stamp+151_000_000
        publish_clock(stale_stamp)
        until(lambda:clock_confirmed(stale_stamp))
        task_stale,stale=current()
        assert stale==task_stale
        assert [(x['decision'],x['age_ns']) for x in (ahead,confirmed,stale)]==[
            ('FUTURE',-1_000_000),('CONFIRMED',0),('STALE',151_000_000)]
        assert journal.tail_fault_snapshot(0)==(0,[])
        publish_clock(stamp)
        time.sleep(.005)
        publish_contact(stamp+1_000_000)
        until(lambda:tail_seen(stamp+1_000_000),tail_debug)
        assert journal.tail_snapshot_receipt['clock_invalid'] and journal.tail_snapshot_receipt['clock'] is None
        report=dict(motion=False,formal_slots=0,clock_readings=[ahead,confirmed,stale],
                    task_during_alignment=still_future,native_alignment=aligned,clock_rollback_latched=True)
    finally:
        if receiver is not None:receiver.close()
        if native is not None:
            native.send_signal(signal.SIGINT)
            try:
                if native.wait(timeout=2.)!=0:raise RuntimeError('native witness exited abnormally')
            except subprocess.TimeoutExpired:
                native.kill();native.wait(timeout=2.)
                raise
        executor.shutdown()
        tap.shutdown()
        owner.destroy_node();writer.destroy_node()
        rclpy.try_shutdown()
    if args.output is not None:
        with args.output.open('x') as stream:
            json.dump(report,stream,indent=2)
    print(json.dumps(report))


if __name__=='__main__':
    main()
