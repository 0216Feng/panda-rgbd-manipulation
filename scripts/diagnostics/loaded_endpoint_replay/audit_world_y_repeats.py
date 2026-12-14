"""Grade the three preregistered minus-6 mm Gazebo lift repeats."""
import argparse
from pathlib import Path

from audit_corrected_plan import audit as audit_plan
from audit_lift_motion_trace import audit as audit_lift, screened_branch_allowed
from audit_live_depth_comparison import initial_contact_midpoint, verify_world_lineage
from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic


REPETITIONS = (1, 2, 3)


def tally(attempts):
    if tuple(row['repeat'] for row in attempts) != REPETITIONS:
        raise ValueError('all three fixed repeat slots must be retained')
    passes = sum(row['lift_passed'] for row in attempts)
    return dict(total=len(REPETITIONS), lift_passes=passes, all_lifts_passed=passes==len(REPETITIONS))


def audit(root, plan_run):
    candidate = audit_plan(plan_run)['pitch_candidate']
    if candidate.get('world_y_offset_mm') != -6.:
        raise ValueError('expected the screened minus-6 mm candidate')
    plan_sha = digest(plan_run/'corrected_plan_result.json')
    source_world = read(plan_run/'plan.json')['world_sha256']
    rows = []
    cohort = set()
    checkers = set()
    for trial in REPETITIONS:
        run = root/f'negative_y_live_world_y_minus6_repeat_{trial}_v1'
        if not (run/'result.json').exists():
            rows.append(dict(repeat=trial,status='terminal_evidence_missing',lift_passed=False))
            continue
        plan = read(run/'plan.json')
        result = read(run/'result.json')
        branch = read(run/'pitch_candidate.json')
        verify_world_lineage(run,plan,source_world)
        if (plan['live_world_y_plan_sha256']!=plan_sha
                or plan['pitch_candidate_sha256']!=digest(run/'pitch_candidate.json')
                or any(branch[key]!=value for key,value in candidate.items())
                or not screened_branch_allowed(plan,branch)
                or plan.get('gazebo_close_probe') is not True or plan.get('gazebo_lift_probe') is not True
                or plan.get('gazebo_transfer_probe') or 'world_y_transfer_repeat_binding' in plan
                or result['qualification'] or not result['strict_shutdown']
                or any((run/f'gazebo_{phase}_goal.json').exists() for phase in ('transfer','release'))):
            raise ValueError(f'invalid lift-only evidence in repeat {trial}')
        cohort.add(tuple(plan[key] for key in ('source_commit','world_sha256','survey_sha256')))
        if (run/'live_closure_result.json').exists():
            closure = read(run/'live_closure_result.json')
            checkers.add(tuple(closure[k] for k in ('checker_sha256','parameters_sha256')))
        measured = audit_lift(run)
        attitude = measured.get('attitude') or {}
        translation_ok = measured['lift'].get('verified',False)
        attitude_ok = attitude.get('status')=='sampled_attitude_verified'
        trace = run/'gazebo_lift_motion_trace.json'
        rows.append(dict(repeat=trial,status=measured['status'],
            bilateral_close=measured['lift']['closure']['contact_verified'],
            closure_status=measured['lift']['closure']['status'],
            lift_passed=translation_ok and attitude_ok, translation_verified=translation_ok,
            attitude_status=attitude.get('status'), peak_rotation_rad=attitude.get('peak_rotation_rad'),
            object_rise_m=measured['lift'].get('object_delta_m',[None]*3)[2],
            coupling_error_m=measured.get('final_coupling_error_m'),
            first_contact_midpoint=initial_contact_midpoint(read(trace)) if measured.get('motion') else None,
            errors=result['errors'], stop_reason=measured['lift'].get('reason'),
            result_sha256=digest(run/'result.json'), trace_sha256=measured.get('trace_sha256')))
    if len(cohort)>1 or len(checkers)>1:
        raise ValueError('cohort world, code head, survey, or closure settings differ')
    counts = tally(rows)
    if counts['all_lifts_passed'] and (len(cohort)!=1 or len(checkers)!=1):
        raise ValueError('passing repeats require bound world and closure fingerprints')
    return dict(policy='fixed_negative_y_minus6_lift_repeats_v1',world_y_offset_mm=-6.,
                plan_sha256=plan_sha, cohort=sorted(cohort), closure_fingerprints=sorted(checkers),
                **counts, attempts=rows, full_task_verified=False, qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('root','plan-run','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.root,args.plan_run)
    atomic(args.output,report)
    print(tally(report['attempts']))
