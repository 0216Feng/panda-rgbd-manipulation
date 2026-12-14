"""Bounded ROS transport check using private remaps. Never launch a simulator or a controller."""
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
from panda_manipulation.native_pulse_stream import CHANNELS,decode,require
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import NAMES


def run(out):
    import rclpy
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import Pose
    from ros_gz_interfaces.msg import Contacts
    from std_msgs.msg import String
    out=out.resolve();out.mkdir()
    capture=out/'witness.jsonl';base='/test_'+uuid.uuid4().hex
    os.environ['ROS_DOMAIN_ID']=str(25+os.getpid()%120)
    cmd=[str(ROOT/'build/panda_manipulation_cpp/pulse_stream_witness'),'--ros-args','-p','output:='+str(capture)]
    for name,_ in CHANNELS:cmd+=['-r',name+':='+base+name]
    with (out/'observer.log').open('xb') as log:
        proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        rclpy.init();node=rclpy.create_node('native_witness_check')
        try:
            pub=[node.create_publisher(cls,base+key[0],10) for key,cls in zip(CHANNELS,(JointState,Contacts,Pose,String))]
            other=node.create_publisher(Contacts,base+CHANNELS[1][0],10)
            deadline=time.monotonic()+12
            while min(p.get_subscription_count() for p in [*pub,other])<1:
                if proc.poll() is not None or time.monotonic()>deadline:raise ValueError('observer subscriptions unavailable')
                rclpy.spin_once(node,timeout_sec=.05)
            js=JointState(name=NAMES,position=[0.]*9,velocity=[0.]*9);js.header.stamp.sec=1
            c=Contacts();c.header.stamp.sec=1
            pose=Pose();pose.orientation.w=1.
            for i in range(4):
                if i==1:pub[3].publish(String(data='{"fixture":true}'))
                pub[0].publish(js);pub[1].publish(c);other.publish(c);pub[2].publish(pose)
                time.sleep(.04)
            deadline=time.monotonic()+8
            while True:
                if capture.exists() and b'"last_overflow_ns"' in capture.read_bytes():break
                if proc.poll() is not None or time.monotonic()>deadline:raise ValueError('observer did not seal the CDR')
                time.sleep(.05)
        finally:
            node.destroy_node();rclpy.shutdown()
            if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL);proc.wait();raise
    require(proc.returncode==0,'observer failed shutdown')
    cap,poses,events,ids=decode(capture)
    require([len(s) for s in ids]==[1,2,1,1] and len(events)==1 and events[0]['data']==dict(fixture=True),
            'identical contact messages from different writers were not distinguished')
    for gid in ids[1]:
        rows=[r for r in cap.contacts if r['gid']==gid]
        require(len(rows)>=3 and all(r['pairs']==[] and r['stamp']==10**9 for r in rows) and
                all(b['seq']==a['seq']+1 for a,b in zip(rows,rows[1:])),'contact stream did not replay')
    require(cap.joints and poses and not cap.counts['joint']['invalid'],'joint/pose decode failed')
    result=dict(publishers=[len(s) for s in ids],contact_messages=len(cap.contacts),exit_code=proc.returncode,
                scope='isolated remapped ROS publishers; two writers with identical contact payload; no physical credit')
    atomic(out/'result.json',result);print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);a=p.parse_args();run(a.output)
