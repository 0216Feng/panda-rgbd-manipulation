"""Recompute lift-time slip onset and bind it to the terminal measurement."""
import argparse
from math import dist, isfinite
from pathlib import Path

from audit_gazebo_probe_lift import audit as audit_lift
from audit_overhead_reference import digest, read
from lift_motion_trace import attitude_grade, summarize
from gazebo_probe_lift import GENTLE_LIFT_ACCELERATION
from audit_lift_contact_distribution import contact_frame
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic


def first_violation_context(rows,summary,reference):
    first = {}
    checks = {
        'first_lateral_over_5mm_ns': lambda row: dist(
            [row['pose']['position'][axis] for axis in 'xy'],
            [reference['position'][axis] for axis in 'xy'])>.005,
        'first_rotation_over_5deg_ns': lambda row: rotation_distance(reference,row['pose'])>.08727,
    }
    for key,violates in checks.items():
        timing = summary.get(key)
        if timing is not None:
            row = next(row for row in rows if row['elapsed_ns']==timing and violates(row))
            first[key] = dict(elapsed_ns=timing,fingers_m=row.get('fingers_m'),
                              recent_finger_labels=row['recent_finger_labels'])
    return first


def audit(run):
    lift = audit_lift(run)
    path = run/'gazebo_lift_motion_trace.json'
    if not path.exists():
        return dict(status='motion_trace_unavailable',lift=lift,
                    plan_sha256=digest(run/'plan.json'),qualification=False)
    trace = read(path)
    result = read(run/'gazebo_lift_result.json')
    plan = read(run/'plan.json')
    request = read(run/'gazebo_lift_prediction_request.json')
    acceleration = GENTLE_LIFT_ACCELERATION if plan.get('gentle_lift') else .03
    if request['acceleration_scaling']!=acceleration or request['velocity_scaling']!=.03:
        raise ValueError('lift experiment timing parameters differ')
    pitch = None
    if 'pitch_candidate_sha256' in plan:
        file = run/'pitch_candidate.json'
        pitch = read(file)
        scene = read(run/'live_corrected_scene.json')
        endpoint = scene['corrected_hand_endpoint']
        wanted = pitch['expected_grasp']
        translated = [wanted['position'][k]+b-a for k,a,b in zip(
            'xyz',pitch['reference_center_m'],scene['corrected_center_m'],strict=True)]
        candidate_ok = screened_branch_allowed(plan,pitch)
        if (digest(file)!=plan['pitch_candidate_sha256'] or not candidate_ok
                or plan['goals'][0]['joints']!=pitch['pregrasp_joints_rad']
                or rotation_distance(wanted,endpoint)>1e-7
                or dist(translated,[endpoint['position'][k] for k in 'xyz'])>1e-9):
            raise ValueError('physical run did not use the screened grasp branch')
    summary = summarize(trace['samples'],trace['object_reference']['pose'])
    if (trace['qualification'] or summary!=trace['summary']
            or trace['object_reference']!=result['object_before'] or trace['dispatch_ns']!=result['dispatch_ns']):
        raise ValueError('trace is not bound to the lift')
    last = result['object_before']['received_monotonic_s']
    last_contact = trace['dispatch_ns']
    contact_timeline = []
    for row in trace['samples']:
        now = trace['dispatch_ns']+row['elapsed_ns']
        if (not last<row['received_monotonic_s']<result['object_after']['received_monotonic_s']
                or now>result['observed_ns'] or not set(row['recent_finger_labels'])<={
                    'panda_leftfinger','panda_rightfinger'}):
            raise ValueError('lift trace timing or contact labels differ')
        if 'joint_stamp_ns' in row and (not 0<=now-row['joint_stamp_ns']<=250_000_000
                or len(row['arm_positions_rad'])!=7 or len(row['fingers_m'])!=2
                or not all(isfinite(v) for v in (*row['arm_positions_rad'],*row['fingers_m']))):
            raise ValueError('lift joint trace malformed or stale')
        last = row['received_monotonic_s']
        if 'contact_witness' in row:
            witness = row['contact_witness']
            stamp_ns = witness['stamp_ns']
            if (not plan.get('trace_lift_contact') or not last_contact<stamp_ns<=now
                    or now-stamp_ns>200_000_000 or contact_frame(witness)!=row['contact_distribution']):
                raise ValueError('contact distribution is stale, reused or inconsistent')
            last_contact = stamp_ns
            metrics = row['contact_distribution']
            if metrics is not None:
                contact_timeline.append(dict(elapsed_ns=row['elapsed_ns'],stamp_ns=stamp_ns,**metrics))
    attitude = None
    if 'attitude' in result:
        attitude = attitude_grade(trace['samples'],result['object_before']['pose'],result['object_after']['pose'],
            dispatch_ns=trace['dispatch_ns'],terminal_ns=trace['terminal_ns'],
            endpoint_ns=result['endpoint_readback_ns'])
        if attitude!=result['attitude'] or not trace['terminal_ns']<=result['observed_ns']:
            raise ValueError('sampled attitude verification differs')
    nearest = None
    crossing = summary.get('first_rotation_over_5deg_ns')
    if crossing is not None and contact_timeline:
        earlier = [item for item in contact_timeline if item['elapsed_ns']<=crossing]
        if earlier:
            nearest = dict(earlier[-1],sample_distance_to_crossing_ns=crossing-earlier[-1]['elapsed_ns'])
    return dict(status='lift_trace_recorded',motion=summary,lift=lift,
                **({'pitch_candidate_sha256':plan['pitch_candidate_sha256'],'nominal_tilt_deg':pitch['tilt_deg']}
                   if pitch else {}),
                **({'depth_offset_mm':pitch['depth_offset_mm']} if pitch and 'depth_offset_mm' in pitch else {}),
                **({'world_y_offset_mm':pitch['world_y_offset_mm']} if pitch and 'world_y_offset_mm' in pitch else {}),
                **({'attitude':attitude,'acceleration_scaling':acceleration} if attitude else {}),
                first_violation_context=first_violation_context(trace['samples'],summary,trace['object_reference']['pose']),
                **({'contact_timeline':contact_timeline,'contact_at_or_before_first_rotation_violation':nearest}
                   if plan.get('trace_lift_contact') else {}),
                final_coupling_error_m=dist(result['hand_delta_m'],result['object_delta_m']),
                final_rotation_rad=rotation_distance(result['object_before']['pose'],result['object_after']['pose']),
                trace_sha256=digest(path),qualification=False)


def screened_branch_allowed(plan,pitch):
    fields = [field for field in ('depth_offset_mm','world_y_offset_mm') if field in pitch]
    if not fields:
        return pitch['tilt_deg']==12.5
    if len(fields)!=1 or pitch['tilt_deg']!=20:
        return False
    if fields[0]=='depth_offset_mm':
        return pitch['depth_offset_mm'] in (-1.5,-3.) and 'live_depth_plan_sha256' in plan
    return (pitch['world_y_offset_mm'] in (-6.,3.) and 'live_world_y_plan_sha256' in plan
            and plan.get('trace_lift_contact') is True and plan.get('prepared_closure_checker') is True
            and not any(plan.get(key) for key in ('gazebo_lift_hold','gentle_lift'))
            and (not plan.get('gazebo_transfer_probe') or
                 pitch['world_y_offset_mm']==-6. and has_repeat_binding(plan)))


def has_repeat_binding(plan):
    binding = plan.get('world_y_transfer_repeat_binding')
    if not isinstance(binding,dict) or binding.get('plan_sha256')!=plan.get('live_world_y_plan_sha256'):
        return False
    for field in ('results_sha256','traces_sha256'):
        hashes = binding.get(field)
        if not isinstance(hashes,list) or len(hashes)!=3 or not all(
                isinstance(value,str) and len(value)==64 and all(c in '0123456789abcdef' for c in value)
                for value in hashes) or len(set(hashes))!=3:
            return False
    return True


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run)
    atomic(args.output,result)
    print({k:v for k,v in result.items() if k!='lift'})
