"""Compare same-world physical lift attempts without dropping refused trials."""
import argparse
from pathlib import Path

from audit_lift_motion_trace import audit as audit_trace
from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic


def support_timeline(trace, crossing_ns):
    samples = trace['samples']
    table_pair = frozenset(('target_cube::target_link::collision', 'work_table::table_top::collision'))
    table_witnesses = []
    for sample in samples:
        witness = sample.get('contact_witness')
        if witness is not None and any(
            frozenset(contact[key]['name'] for key in ('collision1', 'collision2')) == table_pair
            for contact in witness['contacts']
        ):
            table_witnesses.append(sample['elapsed_ns'])
    crossing = next((s for s in samples if s['elapsed_ns'] == crossing_ns), None)
    reference_z = trace['object_reference']['pose']['position']['z']
    return dict(
        table_contact_witnesses=len(table_witnesses),
        last_observed_table_contact_sample_ns=max(table_witnesses, default=None),
        rotation_crossing_sample_ns=crossing_ns,
        rise_at_rotation_crossing_m=crossing['pose']['position']['z']-reference_z if crossing else None,
    )


def initial_contact_midpoint(trace):
    from audit_lift_contact_axis import contact_geometry

    for sample in trace['samples']:
        geometry = contact_geometry(sample)
        if geometry is not None:
            a,b = geometry['reconstructed_object_local_centroids_m']
            return dict(sample_ns=sample['elapsed_ns'],
                        object_local_position_m=[(x+y)/2. for x,y in zip(a,b,strict=True)],
                        contact_age_ns=trace['dispatch_ns']+sample['elapsed_ns']-sample['contact_witness']['stamp_ns'])
    return None


def verify_world_lineage(run,plan,source_hash):
    parent = source_hash
    for binding,world in (('side_world_binding.json','side_metric_world.sdf'),
                          ('near_top_binding.json','dual_camera_world.sdf')):
        receipt = read(run/binding)
        if (receipt['source_sha256']!=parent or receipt['derived_sha256']!=digest(run/world)
                or receipt['collision_geometry_unchanged'] is not True):
            raise ValueError('live sensor world does not descend from the screened world')
        parent = receipt['derived_sha256']
    if parent!=plan['world_sha256']:
        raise ValueError('live world hash differs from the final sensor world')


def audit(candidate,control,plan_run,*,axis='depth',offset=-3.):
    offset_field,plan_field = {
        'depth':('depth_offset_mm','live_depth_plan_sha256'),
        'world-y':('world_y_offset_mm','live_world_y_plan_sha256'),
    }[axis]
    from audit_corrected_plan import audit as audit_plan

    p,c = (read(run/'plan.json') for run in (candidate,control))
    candidate_record = candidate/'pitch_candidate.json'
    branch = read(candidate_record)
    plan_record = audit_plan(plan_run)['pitch_candidate']
    source_world = read(plan_run/'plan.json')['world_sha256']
    for run,plan in ((candidate,p),(control,c)):
        verify_world_lineage(run,plan,source_world)
    for name in ('gazebo_close_probe','gazebo_lift_probe','trace_lift_contact','prepared_closure_checker'):
        if p.get(name) is not True or c.get(name) is not True:
            raise ValueError(f'expected matched diagnostic option {name}')
    if (any(p[key]!=c[key] for key in ('world_sha256','survey_sha256','source_commit'))
            or p[plan_field]!=digest(plan_run/'corrected_plan_result.json')
            or p['pitch_candidate_sha256']!=digest(candidate_record)
            or any(branch[key]!=value for key,value in plan_record.items())
            or branch[offset_field]!=offset
            or 'pitch_candidate_sha256' in c
            or any(plan.get(key) for plan in (p,c)
                   for key in ('gazebo_transfer_probe','gentle_lift','gazebo_lift_hold'))):
        raise ValueError('physical grasp comparison is not bound to matched evidence')
    checker_fingerprints = [
        tuple(read(run/'live_closure_result.json')[key] for key in ('checker_sha256','parameters_sha256'))
        for run in (candidate,control) if (run/'live_closure_result.json').exists()
    ]
    if len(set(checker_fingerprints))>1:
        raise ValueError('closure checker or parameter hashes differ')
    results = []
    for run,offset in ((candidate,offset),(control,0.)):
        trace = audit_trace(run)
        result = read(run/'result.json')
        if (not result['strict_shutdown'] or result['qualification']
                or any((run/f'gazebo_{name}_goal.json').exists() for name in ('transfer','release'))):
            raise ValueError('expected clean lift-only shutdown')
        shape = trace.get('attitude')
        closure = trace['lift']['closure']
        if (run/'gazebo_lift_prediction_request.json').exists():
            request = read(run/'gazebo_lift_prediction_request.json')
            if request['acceleration_scaling']!=.03 or request['velocity_scaling']!=.03:
                raise ValueError('compared lift does not use the fixed timing scales')
        trajectory_trace = run/'gazebo_lift_motion_trace.json'
        motion = trace.get('motion')
        archived_trace = read(trajectory_trace) if motion else None
        results.append(dict(offset_mm=offset,status=trace['status'],
            lift_started=(run/'gazebo_lift_goal.json').exists(),
            translation_verified=trace['lift'].get('verified',False),
            attitude_status=shape['status'] if shape else None,
            peak_rotation_rad=shape['peak_rotation_rad'] if shape else None,
            coupling_error_m=trace.get('final_coupling_error_m'),
            contact_witnesses=len(trace.get('contact_timeline',[])),
            first_contact=next(iter(trace.get('contact_timeline',[])),None),
            contact_at_first_rotation_limit=trace.get('contact_at_or_before_first_rotation_violation'),
            sampled_support_timeline=support_timeline(archived_trace,
                motion.get('first_rotation_over_5deg_ns')) if motion else None,
            bilateral_close_verified=closure['contact_verified'],
            trace_sha256=trace.get('trace_sha256'),result_sha256=digest(run/'result.json'),
            stop_reason=trace['lift'].get('reason'),
            **(dict(run_errors=result['errors'], closure_status=closure['status'],
                    lift_gates_passed=trace['lift'].get('verified',False) and shape is not None
                        and shape['status']=='sampled_attitude_verified',
                    first_bilateral_contact_midpoint=initial_contact_midpoint(archived_trace) if motion else None)
               if axis=='world-y' else {})))
    return dict(policy=('same_scene_axial_depth_physical_comparison_v1' if axis=='depth'
                        else 'same_scene_world_y_physical_comparison_v1'),attempts=results,
                matched_world_sha256=p['world_sha256'],matched_survey_sha256=p['survey_sha256'],
                source_head_at_capture=p['source_commit'],
                **{('existing_depth_plan_result_sha256' if axis=='depth'
                    else 'existing_world_y_plan_result_sha256'):p[plan_field]},physical_transfer=False,
                **(dict(screened_source_world_sha256=source_world) if axis=='world-y' else {}),
                **(dict(matched_closure_checker_sha256=checker_fingerprints[0][0],
                        matched_closure_parameters_sha256=checker_fingerprints[0][1])
                   if axis=='world-y' and len(checker_fingerprints)==2 else {}),
                causal_claim=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('candidate','control','plan-run','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--world-y-offset-mm',type=float,choices=(-6.,3.))
    args = parser.parse_args()
    options = {} if args.world_y_offset_mm is None else dict(axis='world-y',offset=args.world_y_offset_mm)
    result = audit(args.candidate,args.control,args.plan_run,**options)
    atomic(args.output,result)
    print(result['attempts'])
