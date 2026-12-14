"""Timing witness for online fitting; this observer has no motion consumer."""
import time
import subprocess
from hashlib import sha256

import numpy as np
import rclpy

from approach_rgbd_observation import stamp
from audit_live_silhouette import SIZE_M, TOP_PLANE_M, compare, witness
from audit_silhouette_visibility import visibility
from panda_manipulation.resumable_experiment import atomic
from reference_lease import ReferenceLease, baseline_from_audit
from side_rgbd_metric import fit


def refusal_matches(status,stamp_ns,frame,digest):
    if status is None:
        return False
    lineage = status.get('input_lineage',{})
    guard = status.get('top_visibility',{})
    ratio = guard.get('area_ratio')
    return (status.get('state')=='LOW_VISIBLE_AREA' and lineage.get('rgb_stamp_ns')==stamp_ns
        and lineage.get('rgb_frame')==frame and lineage.get('rgb_data_sha256')==digest
        and lineage.get('pose_publication_stamp_ns')==0 and lineage.get('points_stamp_ns')==0
        and guard.get('accepted') is False and guard.get('minimum_ratio')==.5
        and type(ratio) in (int,float) and 0.<=ratio<.5)


class LiveLease:
    def __init__(self,node,*,pause_world=False,joint_witness=None):
        self.node = node
        self.reference = None
        self.pause_world = pause_world
        self.bridge_outage = None
        self.joint_witness = joint_witness
        self.candidate_feedback = None
        self.closure_check = None
        self.closure_checked = False
        self.refusal_source = None
        self.stop_after_closure_check = False

    def matching_refusal(self,image):
        if self.refusal_source is None:
            return None
        source = self.refusal_source.visibility_refusals.get(stamp(image))
        if source and refusal_matches(source,stamp(image),image.header.frame_id,sha256(bytes(image.data)).hexdigest()):
            return source
        return None

    def prime(self,out,depth,pairing):
        rgb,_,_ = witness(out,'pre_approach',dict(pairing=pairing),None)
        self.reference = baseline_from_audit(compare(rgb,depth['pairs'],[],[]))

    def start(self,floor):
        self.floor = floor
        self.wall_start = time.monotonic_ns()
        self.lease = ReferenceLease(enabled=True)
        self.lease.start(self.reference,floor)
        self.last_update_wall = None
        self.rows = []
        self.record('start',floor)

    def record(self,event,now,**fields):
        self.rows.append(dict(event=event,ros_ns=now,wall_ns=time.monotonic_ns()-self.wall_start,
                              **fields,**self.lease.snapshot(now)))

    def tick(self):
        before = self.lease.state
        now = self.node.get_clock().now().nanoseconds
        self.lease.tick(now)
        # An advanced wall clock must not keep an observation alive on paused /clock.
        if self.lease.state=='CANDIDATE' and time.monotonic_ns()-self.last_update_wall>=500_000_000:
            self.lease.observe(now,None,None,overhead_refused=False)
            self.record('wall_expiry',now,wall_since_update_ns=time.monotonic_ns()-self.last_update_wall)
            return
        if self.lease.state!=before:
            self.record('tick',now)

    def revoke_moved_target(self,receipt):
        self.lease.tick(receipt['ros_ns'])
        if receipt['inside_candidate_lifetime'] and self.lease.state=='CANDIDATE':
            self.lease.revoke_physical_movement()
            self.record('physical_target_moved',receipt['ros_ns'])

    def observe(self,cameras,messages,rgb,reference,bridge,*,refusal=None):
        from fuse_side_depth import fuse

        self.tick()
        image,info,translation,rotation = rgb
        started = time.monotonic_ns()
        region = visibility(bridge.imgmsg_to_cv2(image,desired_encoding='bgr8'),SIZE_M,
            np.asarray(info.k).reshape(3,3),np.asarray(translation),np.asarray(rotation),TOP_PLANE_M)
        fits = []
        for camera,message in zip(cameras,messages,strict=True):
            points,top,_ = camera.select(message,reference)
            fits.append(fit(points,reference,top,partial=True))
        center = fuse(*fits,reference).get('center_m')
        self.tick()
        ns = self.node.get_clock().now().nanoseconds
        stamps = [stamp(image),*(stamp(message) for message in messages)]
        refused = region.get('reason')=='incomplete_or_incompatible_silhouette'
        if self.refusal_source is not None:
            if refusal is None or refusal!=self.matching_refusal(image):
                raise ValueError('dual-view handover lacks the matching RGB-D refusal')
        self.lease.observe(ns,stamps,center,overhead_refused=refused)
        if self.lease.state=='CANDIDATE' and self.joint_witness is not None and self.candidate_feedback is None:
            message,received = self.joint_witness.get('joint_observation',(None,0.))
            if message is not None:
                self.candidate_feedback = dict(candidate_ros_ns=ns,joint_stamp_ns=stamp(message),
                    receipt_age_s=time.monotonic()-received,names=list(message.name),
                    positions=list(message.position),velocities=list(message.velocity))
        self.last_update_wall = time.monotonic_ns()
        self.record('observation',ns,stamps_ns=stamps,center_m=center,overhead_refused=refused,
                    processing_wall_ns=time.monotonic_ns()-started,
                    **({'estimator_refusal':refusal} if refusal is not None else {}))
        if self.closure_check and not self.closure_checked and self.lease.state=='CANDIDATE':
            self.closure_checked = True
            try:
                self.closure_check(self)
            except (ValueError,RuntimeError,OSError,KeyError,subprocess.SubprocessError) as error:
                self.closure_error = f'{type(error).__name__}: {error}'
            self.tick()

    def finish(self,out):
        if self.pause_world:
            try:
                self.verify_paused_clock()
            except (ValueError,RuntimeError,OSError,subprocess.SubprocessError) as error:
                atomic(out/'pause_failure.json',dict(error=str(error),events=self.rows,
                       used_for_control=False,closure_authorized=False))
                raise ValueError(f'paused-clock diagnostic failed: {error}') from error
        if self.bridge_outage:
            from owned_depth_outage import verify_outage
            verify_outage(self,*self.bridge_outage)
        # Deliberately stop feeding the observer.
        deadline = time.monotonic()+4.
        while self.lease.state in ('PENDING','CANDIDATE') and time.monotonic()<deadline:
            rclpy.spin_once(self.node,timeout_sec=.02)
            self.tick()
        self.record('stop',self.node.get_clock().now().nanoseconds)
        atomic(out/'live_reference_lease.json',dict(reference_m=self.reference,events=self.rows,
               used_for_control=False,closure_authorized=False))
        if self.joint_witness is not None:
            atomic(out/'candidate_joint_feedback.json',dict(feedback=self.candidate_feedback,
                   closure_authorized=False))
        if getattr(self,'closure_error',None):
            atomic(out/'live_closure_refusal.json',dict(reason=self.closure_error,closure_authorized=False))

    def set_world_paused(self,paused):
        result = subprocess.run(['gz','service','-s','/world/panda_table/control',
            '--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean',
            '--timeout','1500','--req',f'pause: {str(paused).lower()}'],
            capture_output=True,text=True,timeout=3,check=True)
        if result.stdout.strip()!='data: true':
            raise ValueError('Gazebo did not acknowledge pause or resume')

    def verify_paused_clock(self):
        if self.lease.state!='CANDIDATE':
            raise ValueError('pause experiment requires an active candidate')
        now = lambda:self.node.get_clock().now().nanoseconds
        try:
            self.set_world_paused(True)
            # Drain clock messages already in flight before recording the plateau.
            deadline = time.monotonic()+.08
            while time.monotonic()<deadline:
                rclpy.spin_once(self.node,timeout_sec=.01)
            frozen = now()
            self.record('pause_ack',frozen)
            deadline = time.monotonic()+1.
            while self.lease.state=='CANDIDATE' and time.monotonic()<deadline:
                rclpy.spin_once(self.node,timeout_sec=.02)
                self.tick()
            if (now()!=frozen or self.rows[-1]['event']!='wall_expiry'
                    or self.rows[-1]['ros_ns']!=frozen):
                raise ValueError('paused simulation did not produce a wall-clock revocation')
        finally:
            self.set_world_paused(False)
        deadline = time.monotonic()+2.
        while now()<=frozen and time.monotonic()<deadline:
            rclpy.spin_once(self.node,timeout_sec=.02)
        if now()<=frozen:
            raise ValueError('simulation clock did not resume')
        self.record('resume_ack',now())
