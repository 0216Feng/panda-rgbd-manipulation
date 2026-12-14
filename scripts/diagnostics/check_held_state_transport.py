"""Exercise the real read-only service using isolated, remapped synthetic sensor messages."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.held_state_window import coherent_snapshot,decode_receipts,require
from panda_manipulation.held_dispatch import LiveInputs
from panda_manipulation.postplan_hold import TARGET,FINGERS
from panda_manipulation.resumable_experiment import atomic


def run(out):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from ros_gz_interfaces.msg import Contact,Contacts
    from geometry_msgs.msg import TransformStamped
    from std_srvs.srv import Trigger

    out=out.resolve()
    require(out.parent==ROOT/'artifacts/runs','new private output required')
    out.mkdir()
    base='/test_hold_'+uuid.uuid4().hex
    paths=('/gazebo/target_cube/contacts','/gazebo/target_pose_acquired','/read_held_state','/read_held_state_compact')
    contact,pose,service,compact_service=[base+key for key in paths]
    domain=str(135+os.getpid()%25)
    for key in ('ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key,None)
    os.environ.update(ROS_DOMAIN_ID=domain,ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    cmd=[str(ROOT/'build/panda_manipulation_cpp/held_state_reader'),'--ros-args']
    for key in paths:cmd+=['-r',key+':='+base+key]
    with (out/'launch.log').open('x') as log:
        child=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        context=rclpy.Context();rclpy.init(context=context,domain_id=int(domain))
        from rclpy.executors import SingleThreadedExecutor
        node=rclpy.create_node('held_receipt_transport_test',context=context)
        foreign=rclpy.create_node('held_receipt_foreign_writer',context=context)
        executor=SingleThreadedExecutor(context=context);executor.add_node(node)
        try:
            cpub=node.create_publisher(Contacts,contact,qos_profile_sensor_data)
            ppub=node.create_publisher(TransformStamped,pose,qos_profile_sensor_data)
            impostor=foreign.create_publisher(Contacts,contact,qos_profile_sensor_data)
            client=node.create_client(Trigger,service)
            compact_client=node.create_client(Trigger,compact_service)
            local=LiveInputs()
            node.create_subscription(Contacts,contact,local.contact,qos_profile_sensor_data)
            deadline=time.monotonic()+10
            while (min(p.get_subscription_count() for p in (cpub,impostor))<2 or ppub.get_subscription_count()<1
                   or not client.service_is_ready() or not compact_client.service_is_ready()):
                require(child.poll() is None and time.monotonic()<deadline,'isolated reader did not become available')
                executor.spin_once(timeout_sec=.05)
            candidate=Contacts(contacts=[Contact() for _ in range(16)])
            for c,finger in zip(candidate.contacts,FINGERS*8,strict=True):
                c.collision1.name=TARGET;c.collision2.name=finger
            target=TransformStamped(child_frame_id='target_cube')
            target.header.frame_id='panda_table';target.transform.rotation.w=1.
            def publish(p,msg):
                msg.header.stamp=node.get_clock().now().to_msg()
                p.publish(msg);time.sleep(.007)
            def readback(target,compressed):
                future=target.call_async(Trigger.Request());executor.spin_until_future_complete(future,timeout_sec=.07)
                require(future.done() and future.result().success,'held-state service did not return')
                message=future.result().message
                return decode_receipts(message,compact=compressed),len(message.encode('utf-8'))
            reports={}
            for mode in ('single_writer','foreign_writer'):
                start=time.monotonic_ns()
                for _ in range(3):publish(cpub,candidate)
                stable=node.get_clock().now().nanoseconds
                publish(ppub,target)
                # Identical content from another writer must not be treated as continued contact.
                if mode=='foreign_writer':publish(impostor,candidate)
                for _ in range(3):publish(cpub,candidate)
                raw,full_bytes=readback(client,False);wall=time.monotonic_ns();now=node.get_clock().now().nanoseconds
                alternate,compact_bytes=readback(compact_client,True)
                require(all(raw[k]==alternate[k] for k in raw if k not in ('read_ns','encode_ns')),
                        'compact encoding changed a contact, pose or original receipt')
                require(0<compact_bytes<full_bytes,'compact encoding did not shrink on the full grasp packet')
                # Match the unique scheduled producer and stamp, not the most recent packet's identity.
                expected={}
                for kind,topic in (('contact',contact),('pose',pose)):
                    endpoint,=[info for info in node.get_publishers_info_by_topic(topic) if info.node_name==node.get_name()]
                    expected[kind]=bytes(endpoint.endpoint_gid).hex()
                kw=dict(began_ns=start,read_ns=wall,ros_ns=now,stable_joint_ns=stable,
                        source_frame='panda_table',expected_publishers=expected)
                atomic(out/(mode+'.json'),dict(raw=raw,kwargs=kw))
                try:
                    evidence=coherent_snapshot(raw,**kw)
                    require(mode=='single_writer','foreign writer was accepted')
                    anchor=raw['contacts'][-1]
                    while (not local.contacts or local.contacts[-1]['stamp_ns'] < anchor['stamp_ns']) and time.monotonic_ns()-wall<20_000_000:
                        executor.spin_once(timeout_sec=.002)
                    tail=local.tail(anchor,raw['read_ns'],time.monotonic_ns())
                    require(tail is not None,'Python listener did not bind the native DDS contact anchor')
                    reports[mode]=dict(accepted=True,contacts=evidence['contact_count'],commands_sent=0,
                        cross_reader_anchor_bound=True,full_bytes=full_bytes,compact_bytes=compact_bytes,
                        original_receipts_equal=True)
                except ValueError as error:
                    require(mode=='foreign_writer' and 'foreign' in str(error) and 'was accepted' not in str(error),
                            'single writer or rejection check failed: '+str(error))
                    reports[mode]=dict(accepted=False,reason=str(error),commands_sent=0,
                        full_bytes=full_bytes,compact_bytes=compact_bytes,original_receipts_equal=True)
        finally:
            executor.remove_node(node);executor.shutdown(timeout_sec=2.)
            node.destroy_node();foreign.destroy_node();rclpy.try_shutdown(context=context)
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGKILL);child.wait();raise
    require(child.returncode==0,'reader exited abnormally')
    v=dict(rows=reports,scope='real ROS transport, synthetic payload; no Gazebo or action publishers')
    atomic(out/'result.json',v);print(json.dumps(v))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
    run(p.parse_args().output)
