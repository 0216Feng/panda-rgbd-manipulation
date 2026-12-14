"""Evaluate the closure sweep online; never issue controller goals."""
import time
import subprocess
from math import dist, isfinite

import rclpy
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import identity
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.set_message import set_message_fields

from audit_closure_sweep import grade
from audit_overhead_reference import digest, read
from check_measured_contact import measured_arm
from check_standoff import arm, object_pose, save_request
from execute_live_transit import scene, scene_authority, service
from simulator_target_shift import displace, position


def verdict(finished_ns, expires_ns, wall_ns, same_scene, passed):
    if finished_ns>=expires_ns or wall_ns>=500_000_000:
        return 'reference_expired'
    if not same_scene:
        return 'scene_changed'
    return 'geometry_verified' if passed else 'contact_refused'


def target_verdict(before, after):
    moved = dist(position(before['pose']),position(after['pose']))
    rotated = rotation_distance(before['pose'],after['pose'])
    if not all(isfinite(value) for value in (moved,rotated)):
        raise ValueError('physical target feedback is not finite')
    return moved,rotated,moved<=.002 and rotated<=.017453292519943295


def movement_refusal(before, after, *, now_ns, wall_since_candidate_ns, received_at_s, expires_ns):
    moved,rotated,stable = target_verdict(before,after)
    age = received_at_s-after['received_monotonic_s']
    if stable or not 0<=age<=.25 or wall_since_candidate_ns<0:
        raise ValueError('expected a fresh changed physical target')
    return dict(status='physical_target_moved',sample=after,ros_ns=now_ns,
                wall_since_candidate_ns=wall_since_candidate_ns,receipt_age_s=age,
                translation_m=moved,rotation_rad=rotated,
                inside_candidate_lifetime=now_ns<expires_ns and wall_since_candidate_ns<500_000_000,
                closure_authorized=False)


class PreparedChecker:
    def __init__(self,binary,params,folder):
        self.folder = folder
        folder.mkdir()
        self.log = folder/'sweep.log'
        with self.log.open('x') as stream:
            self.process = subprocess.Popen([str(binary),str(folder),'-','--closure-sweep',
                '--ros-args','--params-file',str(params)], stdin=subprocess.PIPE,
                stdout=stream,stderr=subprocess.STDOUT,text=True)

    def ready(self):
        return self.process.poll() is None and 'CHECKER_READY' in self.log.read_text().splitlines()

    def run(self):
        if not self.ready():
            raise ValueError('prepared contact checker unavailable')
        (self.folder/'sweep.txt').write_text('0 1\n')
        self.process.communicate('CHECK\n',timeout=.45)
        if self.process.returncode:
            raise ValueError('prepared contact checker failed')
        return self.log.read_text()

    def close(self):
        if self.process.poll() is None:
            self.process.kill()
        self.process.communicate()


def observe_closure(out, motion, binary, params, online, installed, terminal, *,
                    observe_target=None, target_before=None, inject_shift=False, prepared=None,
                    gazebo_close=None, gazebo_lift=False, place_center=None,pitch=None):
    event = online.rows[-1]
    started = time.monotonic_ns()
    estimator_binding = None
    if online.refusal_source is not None:
        refusal = event.get('estimator_refusal')
        if (not refusal or event['event']!='observation' or event['state']!='CANDIDATE'
                or event['accepted_triples']!=3 or not event['overhead_refused']
                or online.lease.state!='CANDIDATE'):
            raise ValueError('closure also requires the first estimator-bound candidate')
        estimator_binding = dict(stamps_ns=event['stamps_ns'],refusal_sha256=identity(refusal),
                                 candidate_event_sha256=identity(event))
    source = motion/'2-1-1-0-1-0.cdr'
    prior = read(motion/'result.json')['paths']['2-1-1-0']['sections']['1'][0]
    expected_sha = prior['request_sha256']
    parameters_sha = read(motion/'plan.json')['parameters_sha256']
    if pitch:
        evidence,source = pitch
        expected_sha = evidence['grasp_sha256']
        parameters_sha = evidence['payload_parameters_sha256']
    if (digest(source)!=expected_sha or prior['collision'] or not prior['admitted']
            or digest(params)!=parameters_sha):
        raise ValueError('closure check inputs differ from the audited model')
    record = read(out/'live_corrected_scene.json')
    feedback = online.candidate_feedback
    joints = measured_arm(feedback,event,terminal)
    request = deserialize_message(source.read_bytes(),Query.Request)
    request.phase = 'ATTACHED_DESCENT'
    set_message_fields(request.waypoints[0],record['corrected_hand_endpoint'])
    arm(request,joints)
    if (event['candidate_m']!=record['corrected_center_m']
            or dist(list(object_pose(request).position.as_dict().values()),event['candidate_m'])>1e-8):
        raise ValueError('closure check target geometry differs from the live candidate')
    first = scene(online.node)
    if scene_authority(first)!=scene_authority(installed):
        raise ValueError('closure scene changed before geometry check')
    folder = out/'live_closure'
    if prepared is None:
        folder.mkdir()
    (folder/'scene-1.cdr').write_bytes(bytes(serialize_message(first)))
    request_hash = save_request(folder,'0',request)
    if prepared is None:
        from check_corrected_contact import checker
        text = checker(binary,params,folder,['0 1'],'--closure-sweep','sweep',timeout=.45)
    else:
        text = prepared.run()
    graded = grade(text)
    target_readback = None
    if observe_target is not None:
        if inject_shift:
            def latch(sample):
                observed_s = time.monotonic()
                receipt = movement_refusal(target_before,sample,
                    now_ns=online.node.get_clock().now().nanoseconds,
                    wall_since_candidate_ns=time.monotonic_ns()-online.last_update_wall,
                    received_at_s=observed_s,expires_ns=event['expires_ns'])
                # Later corroboration and fresh sensor frames must not revive this candidate.
                online.revoke_moved_target(receipt)
                atomic(out/'first_movement_refusal.json',receipt)
            target_after = displace(online.node,out,target_before,feedback,observe_target,service,
                                    on_first_verified=latch)
        else:
            target_after = observe_target(time.monotonic())
        moved,rotated,stable = target_verdict(target_before,target_after)
        target_readback = dict(before=target_before,after=target_after,translation_m=moved,
                               rotation_rad=rotated,stable=stable,injected_shift=inject_shift)
    second = scene(online.node)
    # Process queued clock and joint callbacks before grading freshness.
    for _ in range(12):
        rclpy.spin_once(online.node,timeout_sec=0.)
    finished = online.node.get_clock().now().nanoseconds
    wall = time.monotonic_ns()-online.last_update_wall
    if target_readback is not None:
        target_readback['receipt_age_s'] = time.monotonic()-target_after['received_monotonic_s']
    message,received = online.joint_witness.get('joint_observation',(None,0.))
    from approach_rgbd_observation import stamp
    settled = None
    if message is not None:
        settled = dict(candidate_ros_ns=finished,joint_stamp_ns=stamp(message),
                       names=list(message.name),positions=list(message.position),
                       velocities=list(message.velocity),receipt_age_s=time.monotonic()-received)
    same_joints = False
    if settled:
        try:
            readback = measured_arm(settled,dict(ros_ns=finished),terminal)
            same_joints = all(abs(a-b)<=.0001 for a,b in zip(joints,readback,strict=True))
        except ValueError:
            pass
    status = verdict(finished,event['expires_ns'],wall,scene_authority(first)==scene_authority(second),
                     graded['passed'])
    timing_reason = status if status=='reference_expired' else None
    if status=='geometry_verified' and not same_joints:
        status = 'stationary_readback_refused'
    if target_readback is not None and not target_readback['stable']:
        status = 'physical_target_moved'
    elif status=='geometry_verified' and target_readback is not None and (
            not 0<=target_readback['receipt_age_s']<=.25):
        status = 'physical_readback_stale'
    (folder/'scene-after.cdr').write_bytes(bytes(serialize_message(second)))
    atomic(out/'live_closure_result.json',dict(policy='live_observation_closure_sweep_v1',
        status=status,candidate_ros_ns=event['ros_ns'],finished_ros_ns=finished,
        expires_ns=event['expires_ns'],wall_since_candidate_ns=wall,
        **({'estimator_binding':estimator_binding} if estimator_binding else {}),
        same_scene=scene_authority(first)==scene_authority(second),same_joints=same_joints,
        final_joint_feedback=settled,
        **({'target_readback':target_readback} if target_readback is not None else {}),
        timing_refusal=timing_reason,
        check_wall_ns=time.monotonic_ns()-started,geometry=graded,
        request_sha256=request_hash,scene_sha256=digest(folder/'scene-1.cdr'),
        scene_after_sha256=digest(folder/'scene-after.cdr'),
        log_sha256=digest(folder/'sweep.log'),checker_sha256=digest(binary),parameters_sha256=digest(params),
        closure_authorized=False,physical_grasp=False,qualification=False))
    if gazebo_close is not None and status=='geometry_verified':
        verified = gazebo_close.close(out,read(out/'live_closure_result.json'),online)
        if gazebo_lift and verified:
            from gazebo_probe_lift import run_lift
            run_lift(out,gazebo_close,installed,observe_target,target_before,place_center=place_center)
