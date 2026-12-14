"""Post-stop Gazebo-only test injection. No arm or hand action, and no estimator input."""
from copy import deepcopy
from math import dist,radians
import time
import rclpy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic
from check_live_transit import await_future
from panda_manipulation.start_scene_admission import joint_record
from audit_ranked_pregrasp_pair import require


OFFSETS={'positive_x':(.004,0.),'negative_x':(-.004,0.),'positive_y':(0.,.004),'negative_y':(0.,-.004),'restored':(0.,0.)}


def inject(node,latest,truth,receipts,out,final,*,case='positive_x',origin=None):
    require(case in OFFSETS and ((case=='positive_x')==(origin is None)),'unknown shift fixture or origin')
    def fresh_pair():
        began=time.monotonic();floor=node.get_clock().now().nanoseconds
        while time.monotonic()-began<2.:
            rclpy.spin_once(node,timeout_sec=.01)
            require(not receipts.fault,'invalid simulator observation')
            msg,received=latest['joint_observation'];now=time.monotonic();ros=node.get_clock().now().nanoseconds
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if (not truth or truth[-1]['sequence']!=receipts.sequence or min(received,truth[-1]['steady_s'])<=began
                    or not floor<stamp<=ros or not floor<truth[-1]['ros_ns']<=ros or
                    max(ros-stamp,ros-truth[-1]['ros_ns'])>150_000_000 or
                    not all(0<=now-v<=.15 for v in (received,truth[-1]['steady_s']))):continue
            j=joint_record(msg,ros*1e-9,now-received,check_home=False,steady_now_s=now)
            require(all(abs(q-final['positions'][k])<.001 for k,q in zip(j['names'],j['positions'])) and
                    all(abs(q-.04)<.00005 for k,q in zip(j['names'],j['positions']) if k.startswith('panda_finger')),
                    'arm or open hand changed before injection')
            return deepcopy(truth[-1]),j
        raise ValueError('fresh post-I/O joint and object pair unavailable')
    client=node.create_client(SetEntityPose,'/world/panda_table/set_pose')
    try:
        require(client.wait_for_service(timeout_sec=3.),'simulator displacement service absent')
        before,current=fresh_pair();reference=before['pose'] if origin is None else origin
        desired=deepcopy(reference);dx,dy=OFFSETS[case]
        desired['position']['x']+=dx;desired['position']['y']+=dy
        req=SetEntityPose.Request(entity=Entity(name='target_cube',type=Entity.MODEL))
        set_message_fields(req.pose,{k:desired[k] for k in ('position','orientation')})
        atomic(out/'shift_request.json',dict(before=before,desired=desired,origin=reference,case=case,offset_xy_m=[dx,dy],
            axis='world_x' if case=='positive_x' else case,delta_m=(dx*dx+dy*dy)**.5,arm_stationary=current))
        new,joint=fresh_pair()
        require(dist(new['pose']['position'].values(),before['pose']['position'].values())<=.0001 and
                rotation_distance(new['pose'],before['pose'])<=.001,'object moved while recording injection')
        check=dict(object=new,joint=joint,monotonic_s=time.monotonic(),ros_ns=node.get_clock().now().nanoseconds)
        require(await_future(node,client.call_async(req),5.).success,'shift service refused')
        atomic(out/'shift_dispatch_check.json',check)
    finally:node.destroy_client(client)
    floor=node.get_clock().now().nanoseconds;until=time.monotonic()+4.;seen=[];last=floor
    while time.monotonic()<until and len(seen)<3:
        rclpy.spin_once(node,timeout_sec=.02)
        if not truth or truth[-1]['ros_ns']<=last:continue
        s=truth[-1];last=s['ros_ns']
        if (dist(s['pose']['position'].values(),desired['position'].values())<=.0005 and
                rotation_distance(s['pose'],desired)<=radians(1.)):seen.append(s)
        else:seen.clear()
    require(len(seen)==3 and not receipts.fault,'shift did not settle within declared envelope')
    atomic(out/'shift_truth.json',dict(samples=seen,after_ack_ros_ns=floor,used_for_control=False))
    return reference
