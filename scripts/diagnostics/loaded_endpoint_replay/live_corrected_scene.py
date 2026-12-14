"""Install a fresh observation-derived box in the isolated open-only diagnostic."""
from copy import deepcopy
from math import dist, isfinite

from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rosidl_runtime_py.convert import message_to_ordereddict

from execute_live_transit import scene, scene_authority, service
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_payload_contact import phase_errors
from audit_overhead_reference import read


def correction(old, fresh):
    if (fresh is None or len(fresh)!=3 or not all(isfinite(x) for x in fresh)
            or not .002<dist(old,fresh)<=.006):
        raise ValueError('missing or out-of-envelope fresh target correction')
    return [b-a for a,b in zip(old,fresh,strict=True)]


def install(node,out,obj,inserted,reference,endpoint,*,endpoint_reference=None):
    now = node.get_clock().now().nanoseconds
    rows = read(out/'pre_approach_silhouette_witness.json')['rows']
    depth = read(out/'pre_approach_fused_depth.json')['pairs']
    from audit_live_silhouette import sync
    pairs = list(sync(rows,depth))
    latest = max((min(rgb['stamp_ns'],*pair['stamps_ns']) for rgb,pair in pairs),default=0)
    if latest<=0 or not 0<=now-latest<500_000_000:
        raise ValueError('fresh reference window expired before scene correction')
    updated = deepcopy(obj)
    old = [getattr(obj.pose.position,k) for k in 'xyz']
    delta = correction(old,reference)
    for axis,value in zip('xyz',reference,strict=True):
        setattr(updated.pose.position,axis,value)
    expected = deepcopy(endpoint)
    endpoint_delta = delta if endpoint_reference is None else [
        b-a for a,b in zip(endpoint_reference,reference,strict=True)]
    if dist([0.,0.,0.],endpoint_delta)>.006:
        raise ValueError('screened endpoint correction outside diagnostic envelope')
    for axis,change in zip('xyz',endpoint_delta,strict=True):
        expected['position'][axis] += change
    patch = PlanningScene(is_diff=True)
    patch.robot_state.is_diff = True
    patch.world.collision_objects = [updated]
    if not service(node,ApplyPlanningScene,'/apply_planning_scene',
                   ApplyPlanningScene.Request(scene=patch),3.).success:
        raise ValueError('live corrected scene refused')
    after = scene(node)
    snapshot = scene_snapshot(after)
    other = lambda s:[o for o in s.world.collision_objects if o.id!=obj.id]
    if (scene_authority(inserted)[:5]!=scene_authority(after)[:5] or other(inserted)!=other(after)
            or phase_errors(snapshot,'READY_WORLD')):
        raise ValueError('live correction changed scene authority')
    target, = [o for o in after.world.collision_objects if o.id==obj.id]
    p = [getattr(target.pose.position,k) for k in 'xyz']
    frame = target.header.frame_id
    if frame=='world':
        p[2] -= .72
    old_target, = [o for o in inserted.world.collision_objects if o.id==obj.id]
    if (frame not in ('world','panda_link0') or dist(p,reference)>1e-9
            or target.primitives!=old_target.primitives or target.primitive_poses!=old_target.primitive_poses
            or target.pose.orientation!=old_target.pose.orientation):
        raise ValueError('corrected target did not round-trip')
    atomic(out/'live_corrected_scene.json',dict(position_before_m=old,corrected_center_m=reference,
        translation_m=delta,latest_acquisition_ns=latest,admitted_ros_ns=now,
        corrected_hand_endpoint=expected, scene=message_to_ordereddict(after),
        closure_authorized=False))
    return updated,after,snapshot,expected
