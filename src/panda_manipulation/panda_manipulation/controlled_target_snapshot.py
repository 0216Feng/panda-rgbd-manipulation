"""Explicit static-world RGB-D control snapshot; never a fresh detection replay."""
from copy import deepcopy
import hashlib
import json
from math import isfinite, sqrt, dist
from pathlib import Path
import re

from .geometry import PoseSpec, Vector3, Quaternion,pose_from_dict,relative_pose

POLICY = 'controlled_rgbd_target_snapshot_v1'
MAX_DRIFT_M = .005


def canonical_id(body):
    return hashlib.sha256(json.dumps(body, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def validate_snapshot(value):
    if not isinstance(value, dict) or set(value) != {'snapshot_id', 'body'}:
        raise ValueError('controlled snapshot envelope differs')
    body = value['body']
    if value['snapshot_id'] != canonical_id(body):
        raise ValueError('controlled snapshot identity differs')
    if (body['policy'] != POLICY or body['schema_version'] != 1 or type(body['schema_version']) is not int
            or body['source'] != 'captured_rgbd_markerless' or body['fresh_detection_claimed'] is not False
            or body['orientation_source'] != 'known_upright_box_prior'
            or re.fullmatch('[0-9a-f]{64}', body['world_sha256']) is None
            or re.fullmatch('[0-9a-f]{40}', body['source_commit']) is None):
        raise ValueError('controlled snapshot policy or provenance differs')
    samples = body['samples']
    publisher=body['publisher']
    if (not isinstance(publisher,list) or len(publisher)!=1
            or publisher[0]['node_name']!='rgbd_target_pose_estimator'
            or publisher[0]['topic_type']!='geometry_msgs/msg/PoseStamped'
            or not publisher[0]['endpoint_gid'] or body['manipulation_action_commanded'] is not False):
        raise ValueError('controlled source publisher or no-manipulation provenance missing')
    if not isinstance(samples, list) or len(samples) != 10:
        raise ValueError('controlled snapshot requires ten original observations')
    for sample in samples:
        pose = sample['pose']
        header = sample['publication_header']
        lineage = sample['detection']['input_lineage']
        stamp = header['stamp_ns']
        if (pose['frame_id'] != 'panda_link0' or header['frame_id'] != pose['frame_id']
                or type(stamp) is not int or stamp <= 0 or lineage['pose_publication_stamp_ns'] != stamp
                or lineage['policy'] != 'rgbd_pose_input_lineage_v1' or lineage['base_frame'] != pose['frame_id']
                or lineage['pose_stamp_is_acquisition_stamp'] is not False
                or sample['detection']['state'] != 'DETECTED' or sample['detection']['source'] != 'rgbd_markerless'
                or sample['detection']['position'] != pose['position']):
            raise ValueError('snapshot lacks matching original pose publication and RGB-D source lineage')
        for key in ('rgb_stamp_ns', 'points_stamp_ns', 'maximum_rgb_age_ns'):
            if type(lineage[key]) is not int or lineage[key] <= 0:
                raise ValueError('RGB-D acquisition stamp/bound missing')
        if abs(lineage['rgb_stamp_ns']-lineage['points_stamp_ns']) > lineage['maximum_rgb_age_ns']:
            raise ValueError('snapshot RGB/depth acquisition mismatch')
        for key in ('rgb_data_sha256', 'points_data_sha256'):
            if re.fullmatch('[0-9a-f]{64}', lineage[key]) is None:
                raise ValueError('snapshot raw sensor digest missing')
        if lineage['rgb_x_bias_m'] != -.00465 or lineage['rgb_y_bias_m'] != -.00050 or lineage['object_height_m'] != .08:
            raise ValueError('snapshot calibration differs from the declared control source')
        nums = [pose['position'][k] for k in ('x','y','z')] + [pose['orientation'][k] for k in ('x','y','z','w')]
        if any(type(n) not in (int,float) or not isfinite(n) for n in nums) or abs(sqrt(sum(n*n for n in nums[3:]))-1)>1e-4:
            raise ValueError('snapshot target pose is malformed')
        if not 0 <= sample['header_age_s'] <= .5 or not isfinite(sample['received_monotonic_s']):
            raise ValueError('snapshot source observation was stale')
    if any(a['publication_header']['stamp_ns'] >= b['publication_header']['stamp_ns']
           or a['received_monotonic_s'] >= b['received_monotonic_s'] for a,b in zip(samples,samples[1:])):
        raise ValueError('snapshot observation ordering differs')
    if samples[-1]['received_monotonic_s']-samples[0]['received_monotonic_s'] < .2:
        raise ValueError('snapshot observed span too short')
    points = [tuple(s['pose']['position'][k] for k in ('x','y','z')) for s in samples]
    if max(dist(a,b) for a in points for b in points) > .001:
        raise ValueError('snapshot source target was not stable')
    if body['selected_pose'] != samples[-1]['pose']:
        raise ValueError('controlled target does not bind the selected actual observation')
    return deepcopy(value)


def load_snapshot(path):
    return validate_snapshot(json.loads(Path(path).read_text()))


def target_pose(value):
    pose = validate_snapshot(value)['body']['selected_pose']
    return PoseSpec(pose['frame_id'], Vector3(**pose['position']), Quaternion(**pose['orientation']))


def native_parameters(value):
    value = validate_snapshot(value)
    p = value['body']['selected_pose']['position']
    return dict(controlled_target_snapshot_json=json.dumps(value, sort_keys=True, allow_nan=False),
                controlled_target_xyz=[p[k] for k in ('x','y','z')])


def live_guard_record(message, ros_now_s, received_age_s, snapshot):
    # Keep original live stamps; this guard never publishes or restamps a replay.
    p, q = message.pose.position, message.pose.orientation
    live = PoseSpec(message.header.frame_id, Vector3(p.x,p.y,p.z), Quaternion(q.x,q.y,q.z,q.w))
    stamp_ns = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
    stamp = stamp_ns*1e-9
    age = ros_now_s-stamp
    frozen = target_pose(snapshot)
    if live.frame_id != frozen.frame_id or not 0 <= age <= .5 or not 0 <= received_age_s <= .5:
        raise ValueError('controlled target live guard is missing, future or stale')
    drift = dist(tuple(live.position.as_dict().values()), tuple(frozen.position.as_dict().values()))
    if not isfinite(drift) or drift > MAX_DRIFT_M:
        raise ValueError('controlled snapshot target moved beyond existing 5 mm guard')
    return dict(policy=POLICY, snapshot_id=snapshot['snapshot_id'], live_pose=live.as_dict(),
                live_stamp_ns=message.header.stamp.sec*1000000000+message.header.stamp.nanosec,
                ros_now_s=ros_now_s, header_age_s=age, receipt_age_s=received_age_s,
                drift_m=drift, maximum_drift_m=MAX_DRIFT_M, publication_rewritten=False,
                input_is_fresh_detection=False)


def validate_live_guard(guard, snapshot):
    frozen=target_pose(snapshot)
    if (guard['policy']!=POLICY or guard['snapshot_id']!=snapshot['snapshot_id']
            or guard['publication_rewritten'] is not False or guard['input_is_fresh_detection'] is not False
            or guard['maximum_drift_m']!=MAX_DRIFT_M or type(guard['live_stamp_ns']) is not int):
        raise ValueError('controlled live guard provenance differs')
    live=guard['live_pose']
    if live['frame_id']!=frozen.frame_id:
        raise ValueError('controlled live frame differs')
    delta=dist(tuple(live['position'][k] for k in ('x','y','z')),tuple(frozen.position.as_dict().values()))
    age=guard['ros_now_s']-guard['live_stamp_ns']*1e-9
    if (not isfinite(delta) or delta!=guard['drift_m'] or delta>MAX_DRIFT_M
            or age!=guard['header_age_s'] or not 0<=age<=.5 or not 0<=guard['receipt_age_s']<=.5):
        raise ValueError('controlled live guard is stale or drifted')


def native_readback_errors(result, snapshot):
    try:
        snapshot=validate_snapshot(snapshot)
        attempt=result.get('native_recovery_attempt',0)
        if type(attempt) is not int or attempt not in (0,1):raise ValueError('unsupported recovery target attempt')
        if attempt==1:
            original=result['native_recovery_original']
            if (not isinstance(original,dict) or original.get('native_recovery_attempt')!=0
                    or original.get('native_recovery_original') is not None or native_readback_errors(original,snapshot)):
                raise ValueError('original frozen visual adoption before recovery is not bound')
            if (result['controlled_target_snapshot']!=snapshot or result['detected_center_verified'] is not False
                    or result['controlled_live_guard_verified'] is not True
                    or result['target_effective_source']!='supported_world_recovery_admission'
                    or result['controlled_live_guard']!=original['controlled_live_guard']):
                raise ValueError('recovery mislabeled measured target as fresh visual input')
            from .execution_scene_readback import _pose
            projection=result['native_recovery_target_projection']
            if (projection['policy']!='supported_recovery_target_projection_v1'
                    or projection['world_from_base']['frame_id']!='world' or projection['target_world']['frame_id']!='world'
                    or projection['target_base']['frame_id']!='panda_link0'):
                raise ValueError('supported recovery projection frame/policy differs')
            for key in ('world_from_base','target_world','target_base'):_pose(projection[key])
            admitted=result['native_recovery_refresh']['canonical_pose']
            _pose(admitted)
            if admitted['frame_id']!='world' or dist(tuple(admitted['position'][k] for k in ('x','y','z')),
                    tuple(projection['target_world']['position'][k] for k in ('x','y','z')))>1e-9:
                raise ValueError('recovery projection is not the refreshed supported target')
            expected=relative_pose(pose_from_dict(projection['world_from_base']),pose_from_dict(projection['target_world']),'panda_link0').as_dict()
            for actual,reference in ((projection['target_world'],admitted),(projection['target_base'],expected)):
                if dist(tuple(actual['position'][k] for k in ('x','y','z')),tuple(reference['position'][k] for k in ('x','y','z')))>1e-9:
                    raise ValueError('recovery target translation does not project')
                a=actual['orientation'];b=reference['orientation']
                if min(sum((a[k]-sign*b[k])**2 for k in a) for sign in (-1,1))>1e-16:
                    raise ValueError('recovery target orientation does not project')
            if result['target_position_input']!=[float(f"{expected['position'][k]:.9f}") for k in ('x','y','z')]:
                raise ValueError('recovery planned target does not bind measured projection')
            return []
        if (result['controlled_target_snapshot']!=snapshot or result['controlled_live_guard_verified'] is not True
                or result['detected_center_verified'] is not False
                or result['target_effective_source']!='controlled_rgbd_control_snapshot'):
            raise ValueError('native snapshot adoption is unbound or falsely called fresh detection')
        guard=result['controlled_live_guard']
        selected=snapshot['body']['selected_pose']
        delta=dist(tuple(guard['position'][k] for k in ('x','y','z')),
                   tuple(selected['position'][k] for k in ('x','y','z')))
        if (guard['frame_id']!='panda_link0' or type(guard['stamp_ns']) is not int or guard['stamp_ns']<=0
                or not 0<=guard['header_age_s']<=.5 or not 0<=guard['receipt_age_s']<=.5
                or delta!=guard['drift_m'] or delta>MAX_DRIFT_M
                or guard['publication_rewritten'] is not False or guard['input_is_fresh_detection'] is not False):
            raise ValueError('native live detection guard missing, stale or drifted')
        # Existing public vector is rounded to 9 places; snapshot object binds full exact doubles.
        if result['target_position_input'] != [float(f"{selected['position'][k]:.9f}") for k in ('x','y','z')]:
            raise ValueError('native planned target differs from frozen source position')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['native controlled target: '+str(error)]


def python_readback_errors(result, snapshot):
    try:
        snapshot=validate_snapshot(snapshot)
        if (result['controlled_target_snapshot']!=snapshot or result['controlled_input_is_fresh_detection'] is not False
                or result['controlled_execution_guarded'] is not True):
            raise ValueError('Python snapshot adoption is unbound or falsely fresh')
        validate_live_guard(result['controlled_live_guard'],snapshot)
        center=result['shared_grasp_contract']['target_center']
        if center['position']!=snapshot['body']['selected_pose']['position'] or center['frame_id']!='panda_link0':
            raise ValueError('Python candidate center differs from exact source snapshot')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['Python controlled target: '+str(error)]


def static_joint_input_skews(joint_stamp_ns,sample):
    """Compare static joint feedback with acquisition clocks, not just pose publication."""
    lineage=sample['detection']['input_lineage']
    stamps={key:lineage[key] for key in ('rgb_stamp_ns','points_stamp_ns','pose_publication_stamp_ns')}
    if (type(joint_stamp_ns) is not int or joint_stamp_ns<=0
            or any(type(v) is not int or v<=0 for v in stamps.values())
            or lineage['pose_stamp_is_acquisition_stamp'] is not False
            or stamps['pose_publication_stamp_ns']!=sample['publication_header']['stamp_ns']
            or max(stamps.values())!=stamps['pose_publication_stamp_ns']):
        raise ValueError('invalid static joint/RGB-D clock lineage')
    differences={k:joint_stamp_ns-v for k,v in stamps.items()}
    if any(abs(v)>500_000_000 for v in differences.values()):
        raise ValueError('static joint/RGB-D observations exceed 500 ms skew')
    return differences
