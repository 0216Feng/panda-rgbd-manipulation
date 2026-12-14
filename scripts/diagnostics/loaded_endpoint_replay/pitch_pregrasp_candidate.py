"""Bind the plan-only pregrasp to the fully screened 12.5-degree branch."""
from math import dist

from audit_grasp_pitch import audit
from audit_overhead_reference import digest, read
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from check_standoff import arm, object_pose, spec
from panda_manipulation.attachment_calibration import rotation_distance


def load_candidate(run,source,geometry):
    checked = audit(run,source)
    if 12.5 not in checked['sampled_geometry_candidates_deg']:
        raise ValueError('12.5-degree branch did not pass sampled geometry')
    row = next(row for row in read(run/'result.json')['rows'] if row['nominal_tilt_deg']==12.5)
    return from_screen_row(run,run/str(row['reduction_deg']),row,geometry,12.5)


def from_screen_row(run,directory,row,geometry,tilt_deg,*,depth_offset_mm=None,world_y_offset_mm=None):
    pregrasp, grasp = directory/'1-80.cdr', directory/'0.cdr'
    if (digest(pregrasp)!=row['approach']['requests']['1-80']
            or digest(grasp)!=row['grasp_request_sha256']):
        raise ValueError('pitch branch request changed')
    start,end = (deserialize_message(path.read_bytes(),Query.Request) for path in (pregrasp,grasp))
    box = object_pose(end)
    q = dict(zip(start.start_state.joint_state.name,start.start_state.joint_state.position,strict=True))
    if (start.phase!='READY_WORLD' or start.start_state.attached_collision_objects
            or any(q.get(name)!=.035 for name in ('panda_finger_joint1','panda_finger_joint2'))
            or dist(box.position.as_dict().values(),geometry['candidate_center_m'])>1e-8
            or rotation_distance(spec(start.waypoints[0]).as_dict(),spec(end.waypoints[0]).as_dict())>1e-7):
        raise ValueError('pitch branch differs from corrected target or approach')
    seed = tuple(float(x) for x in arm(start))
    receipt = dict(tilt_deg=tilt_deg,screen_sha256=digest(run/'result.json'),
                   pregrasp_sha256=digest(pregrasp),grasp_sha256=digest(grasp),
                   pregrasp_joints_rad=list(seed),expected_pregrasp=spec(start.waypoints[0]).as_dict(),
                   expected_grasp=spec(end.waypoints[0]).as_dict(),commands=False)
    if depth_offset_mm is not None:
        receipt['depth_offset_mm'] = depth_offset_mm
    if world_y_offset_mm is not None:
        receipt['world_y_offset_mm'] = world_y_offset_mm
    return seed,end.waypoints[0],receipt
