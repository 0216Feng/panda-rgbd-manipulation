"""Bind the one-shot minus-6 mm transfer to the fixed lift cohort."""
import argparse
from pathlib import Path

from audit_lift_motion_trace import audit as audit_lift, screened_branch_allowed
from audit_overhead_reference import digest, read
from audit_transfer_attitude import audit as audit_transfer
from audit_world_y_repeats import audit as audit_repeats
from panda_manipulation.resumable_experiment import atomic


def audit(run,root,plan_run):
    repeats = audit_repeats(root,plan_run)
    plan = read(run/'plan.json')
    result = read(run/'result.json')
    branch_file = run/'pitch_candidate.json'
    branch = read(branch_file)
    plan_branch = read(plan_run/'pitch_candidate.json')
    binding = dict(plan_sha256=repeats['plan_sha256'],
                   results_sha256=[row.get('result_sha256') for row in repeats['attempts']],
                   traces_sha256=[row.get('trace_sha256') for row in repeats['attempts']])
    if (not repeats['all_lifts_passed'] or plan.get('world_y_transfer_repeat_binding')!=binding
            or plan.get('pitch_candidate_sha256')!=digest(branch_file)
            or any(branch.get(key)!=value for key,value in plan_branch.items())
            or not screened_branch_allowed(plan,branch) or plan.get('gazebo_transfer_probe') is not True
            or plan.get('gentle_transfer') or result['qualification'] or not result['strict_shutdown']
            or (plan['world_sha256'],plan['survey_sha256'])!=tuple(repeats['cohort'][0][1:])
            or (run/'gazebo_release_goal.json').exists()):
        raise ValueError('world-Y transfer did not match the independently verified lift cohort')
    file = run/'live_closure_result.json'
    if file.exists():
        closure = read(file)
        fingerprint = tuple(closure[key] for key in ('checker_sha256','parameters_sha256'))
        if fingerprint!=tuple(repeats['closure_fingerprints'][0]):
            raise ValueError('world-Y transfer changed the closure settings')
    lift = audit_lift(run)
    transfer = audit_transfer(run)
    started = (run/'gazebo_transfer_goal.json').exists()
    lift_passed = lift['lift'].get('verified',False) and (
        lift.get('attitude',{}).get('status')=='sampled_attitude_verified')
    if started and not lift_passed:
        raise ValueError('transfer was dispatched without passing both live lift gates')
    return dict(policy='negative_y_minus6_guarded_transfer_v1',repeat_binding=binding,
                result_sha256=digest(run/'result.json'),run_errors=result['errors'],
                live_lift_passed=lift_passed,lift_trace_sha256=lift.get('trace_sha256'),
                transfer_started=started,transfer_audit=transfer,
                release_verified=False,full_task_verified=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','root','plan-run','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    output = audit(args.run,args.root,args.plan_run)
    atomic(args.output,output)
    print(output['live_lift_passed'], output['transfer_started'], output['transfer_audit']['status'])
