"""Bound old sampled clearance after a position-only target correction."""
import argparse
from math import dist, isfinite
from pathlib import Path

from audit_live_transit import inspect
from audit_online_reference import audit as audit_online
from audit_overhead_reference import digest, read
from panda_manipulation.planning_world import collision_world_scene
from panda_manipulation.resumable_experiment import atomic
from reference_lease import GATE_M


CLEARANCE_M = .005


def xyz(pose):
    return [pose['position'][axis] for axis in 'xyz']


def bound_clearance(old_center,new_center,gap):
    if (len(old_center)!=3 or len(new_center)!=3 or not all(
            type(x) in (float,int) and isfinite(x) for x in (*old_center,*new_center,gap))
            or gap<CLEARANCE_M):
        raise ValueError('invalid verified clearance or position')
    shift = dist(old_center,new_center)
    lower = gap-shift
    return dict(translation_m=shift, original_clearance_m=gap, sampled_lower_bound_m=lower,
                sampled_clearance_floor_preserved=lower>=CLEARANCE_M,
                remaining_above_floor_m=lower-CLEARANCE_M,
                hypothetical_extra_translation_m=GATE_M,
                sampled_lower_bound_with_extra_translation_m=lower-GATE_M,
                extra_translation_is_verified_error_bound=False)


def target(object_list):
    candidates = [o for o in object_list if o['id']=='target_cube']
    if len(candidates)!=1:
        raise ValueError('expected exactly one unattached target box')
    obj = candidates[0]
    if (obj['pose']['orientation']!=dict(x=0.,y=0.,z=0.,w=1.)
            or len(obj['primitives'])!=1 or obj['primitives'][0]['type']!=1
            or obj['primitives'][0]['dimensions']!=[.05,.05,.08]
            or len(obj['primitive_poses'])!=1 or xyz(obj['primitive_poses'][0])!=[0.,0.,0.]
            or obj['primitive_poses'][0]['orientation']!=obj['pose']['orientation']
            or any(obj[field] for field in ('meshes','planes','mesh_poses','plane_poses'))):
        raise ValueError('target is not the validated single axis-aligned box')
    return obj


def regrade(run,source,survey,edge):
    motion = inspect(run,survey,edge)
    observed = audit_online(run,source)
    result = motion['result']
    if not result['execution']['approach']['reached'] or not result['strict_shutdown']:
        raise ValueError('expected measured open endpoint and clean exit')
    first = next((e for e in observed['events'] if e['state']=='CANDIDATE'),None)
    base = dict(online_audit_sha256=observed['record_sha256'],result_sha256=digest(run/'result.json'),
                source_world_sha256=digest(source), target_displacement_m=observed['target_displacement_m'])
    if first is None:
        return dict(base,verdict='NO_CANDIDATE',reason=observed['summary']['reason'],
                    used_for_control=False,closure_authorized=False,qualification=False)

    old = target(read(run/'goal-1.json')['planning_options']['planning_scene_diff']['world']['collision_objects'])
    if old['header']['frame_id']!='panda_link0':
        raise ValueError('planning target must be in panda_link0')
    center = xyz(old['pose'])
    candidate = first['candidate_m']
    mount = Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro')
    offset = collision_world_scene(source,mount)['base_translation_world']
    clearances = {}
    for phase,file in (('transit','retime.json'),('approach','approach_retime.json')):
        witness = read(run/file)
        scope = witness['source_scope']
        if scope['robot_state']['attached_collision_objects']:
            raise ValueError('translation bound is only for an unattached target')
        audited = target(scope['world']['collision_objects'])
        frame = audited['header']['frame_id']
        if frame not in ('panda_link0','world'):
            raise ValueError('unknown target frame in command clearance')
        p = xyz(audited['pose'])
        if frame=='world':
            p = [x-y for x,y in zip(p,offset,strict=True)]
        if dist(p,center)>1e-9:
            raise ValueError('planned and sampled clearance targets differ')
        clearance = bound_clearance(center,candidate,witness['minimum_world_clearance_m'])
        clearances[phase] = dict(clearance,source_sha256=digest(run/file),
                                checked_samples=witness['clearance_samples'])

    request = read(run/'approach_plan_request.json')
    old_goal = xyz(request['waypoints'][-1])
    delta = [b-a for a,b in zip(center,candidate,strict=True)]
    # Preserve the original hand-to-box transform only as a plan request candidate.
    corrected_goal = [a+b for a,b in zip(old_goal,delta,strict=True)]
    return dict(base,verdict='CORRECTED_GOAL_REQUIRES_REVALIDATION',planned_center_m=center,
                candidate_center_m=candidate,position_correction_m=delta,
                sampled_clearance=clearances,old_hand_endpoint_m=old_goal,
                unvalidated_hand_endpoint_m=corrected_goal,
                original_waypoints_sha256=digest(run/'approach_plan_request.json'),
                candidate_expired=observed['summary']['terminal']=='REVOKED',
                closure_geometry_validated=False,used_for_control=False,closure_authorized=False,
                qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','survey','edge','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = regrade(args.run,args.source,args.survey,args.edge)
    atomic(args.output,report)
    print(report['verdict'],report.get('sampled_clearance',report.get('reason')))
