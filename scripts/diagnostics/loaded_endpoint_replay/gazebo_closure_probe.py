"""Explicit one-shot Gazebo hand closure, with independent contact readback."""
import time
from collections import deque
from math import isfinite

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectoryPoint

from approach_rgbd_observation import stamp
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS, command


FINGERS = {'panda_leftfinger','panda_rightfinger'}


def contact_fingers(contacts):
    found = set()
    for pair in contacts:
        a,b = (set(pair[key]['name'].split('::')) for key in ('collision1','collision2'))
        if 'target_cube' in a:
            found |= b & FINGERS
        if 'target_cube' in b:
            found |= a & FINGERS
    return found


class ClosureProbe:
    def __init__(self,node,latest):
        self.node,self.latest = node,latest
        self.client = ActionClient(node,FollowJointTrajectory,'/panda_hand_controller/follow_joint_trajectory')
        self.rows = deque(maxlen=500)
        self.floor = None
        self.contact_counters = dict(callbacks=0,nonempty=0,zero_stamp=0,stamped_after_dispatch=0)
        self.first_contact_header = None
        self.sub = node.create_subscription(Contacts,'/gazebo/target_cube/contacts',
                                            self.receive,qos_profile_sensor_data)

    def recent_contacts(self,now):
        return [row for row in self.rows if 0<=now-row['stamp_ns']<=200_000_000]

    def receive(self,msg):
        if self.floor is None:
            return
        ns = stamp(msg)
        contacts = message_to_ordereddict(msg)['contacts']
        self.contact_counters['callbacks'] += 1
        self.contact_counters['nonempty'] += bool(contacts)
        self.contact_counters['zero_stamp'] += ns==0
        self.contact_counters['stamped_after_dispatch'] += ns>self.floor
        if contacts and self.first_contact_header is None:
            self.first_contact_header = dict(stamp_ns=ns,
                collision_names=[{key:pair[key]['name'] for key in ('collision1','collision2')}
                                 for pair in contacts[:8]])
        if ns>self.floor and contacts:
            self.rows.append(dict(stamp_ns=ns,contacts=contacts))

    def close(self,out,context,online):
        online.tick()
        if (online.lease.state!='CANDIDATE' or context['status']!='geometry_verified'
                or not self.client.server_is_ready()):
            raise ValueError('Gazebo closure probe lacks a current verified endpoint')
        feedback = context['final_joint_feedback']
        q = dict(zip(feedback['names'],feedback['positions'],strict=True))
        def preflight():
            online.tick()
            now = self.node.get_clock().now().nanoseconds
            age = now-feedback['joint_stamp_ns']
            if (online.lease.state!='CANDIDATE' or not 0<=age<=250_000_000
                    or not 0<=time.monotonic()-context['target_readback']['after']['received_monotonic_s']<=.25):
                raise ValueError('candidate or stopped feedback expired before command')
            wall = time.monotonic_ns()-online.last_update_wall
            if now>=context['expires_ns'] or wall>=500_000_000:
                raise ValueError('candidate expired at dispatch')
            return dict(ros_ns=now,wall_since_candidate_ns=wall,expires_ns=context['expires_ns'])
        return self.close_checked(out,q,preflight)

    def close_checked(self,out,q,preflight):
        if self.floor is not None or not self.client.server_is_ready():
            raise ValueError('hand goal already issued or controller unavailable')
        goal = FollowJointTrajectory.Goal()
        # The controller helper admits up to 1 um of numerical overshoot.
        spec = command([min(q[name],.04) if .04<q[name]<=.040001 else q[name] for name in JOINTS],.024)
        goal.trajectory.joint_names = spec['joint_names']
        for row in spec['points']:
            goal.trajectory.points.append(JointTrajectoryPoint(positions=row['positions'],
                time_from_start=Duration(sec=int(row['time_from_start_s']),nanosec=100_000_000)))
        goal.goal_time_tolerance = Duration(sec=4)
        for key in ('path_tolerance','goal_tolerance'):
            setattr(goal,key,[JointTolerance(**entry) for entry in spec[key]])
        atomic(out/'gazebo_close_goal.json',message_to_ordereddict(goal))
        receipt=preflight()
        self.floor = receipt['ros_ns']
        ticket = self.client.send_goal_async(goal)
        atomic(out/'gazebo_close_dispatch.json',dict(**receipt,simulation_only=True))
        rclpy.spin_until_future_complete(self.node,ticket,timeout_sec=2.)
        handle = ticket.result() if ticket.done() else None
        if handle is None or not handle.accepted:
            raise ValueError('Gazebo hand goal not accepted')
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node,future,timeout_sec=15.)
        if not future.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node,cancel,timeout_sec=2.)
            raise ValueError('Gazebo hand goal timed out')
        reply = future.result()
        stop = time.monotonic()+.5
        while time.monotonic()<stop:
            rclpy.spin_once(self.node,timeout_sec=.02)
        ns = self.node.get_clock().now().nanoseconds
        recent = self.recent_contacts(ns)
        count = len({row['stamp_ns'] for row in recent if contact_fingers(row['contacts'])==FINGERS})
        message,received = self.latest.get('joint_observation',(None,0.))
        q = dict(zip(message.name,message.position,strict=True)) if message else {}
        fingers = [q.get(name) for name in JOINTS]
        fresh = (message is not None and 0<=ns-stamp(message)<=250_000_000
                 and 0<=time.monotonic()-received<=.25)
        verified = (reply.status==4 and reply.result.error_code==0 and count>=3 and fresh
                    and all(x is not None and isfinite(x) and abs(x-.024)<=.004 for x in fingers))
        atomic(out/'gazebo_close_result.json',dict(action_status=reply.status,action_error=reply.result.error_code,
            finger_positions_m=fingers,fresh_joint_feedback=fresh,observed_ros_ns=ns,
            bilateral_samples=count,contact_verified=verified,contacts=recent,
            contact_counters=self.contact_counters,first_contact_header=self.first_contact_header,
            lift_commanded=False,physical_grasp=False,qualification=False))
        return verified
