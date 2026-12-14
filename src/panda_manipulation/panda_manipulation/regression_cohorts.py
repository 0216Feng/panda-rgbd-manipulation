"""Preregistered bounded cohorts; planned denominators cannot shrink after failure."""
from copy import deepcopy
from dataclasses import asdict
from hashlib import sha256
import json
import random
from math import sqrt
from .physics_benchmark import CHALLENGE_SCENARIOS

POLICY='release_candidate_regression_v1'
SPEC=dict(policy=POLICY,scope='candidate_source_prerequisites_not_complete_release_acceptance',
    seed=20261015,fixed_per_backend=10,fixed_required=9,random_per_backend=30,random_required=27,
    random_per_stratum=10,random_stratum_required=9,obstacle_per_backend=30,obstacle_per_family=10,
    obstacle_family_required=9,stop_per_backend=10,stop_required=10,
    minimum_lift_m=.05,maximum_place_error_m=.05,maximum_final_tilt_deg=15.,
    maximum_unexplained_controller_failures=0,maximum_unverified_cleanup=0,
    outer_trial_timeout_s=240.,computation_allowance_s=40.,
    required_command_clearance_policy='phase_world_clearance_v1',
    no_replacements=True,no_mid_cohort_source_changes=True,omit_unrun_from_gate_denominator=False,
    fixed_world_sha256='4ec0d0655175adbd74f6203c230cc47f0ae76a474d40a4589f745496606b3edd',
    fixed_snapshot_id='afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519')


def matrix(family):
    cases=[];rng=random.Random(SPEC['seed'])
    def add(repetition,scenario,target,obstacle=None,offset=0):
        backends=('native','python') if (repetition+offset)%2 else ('python','native')
        for backend in backends:
            cases.append(dict(case_id=f'{family}.{scenario}.{repetition:02d}.{backend}',backend=backend,
                repetition=repetition,scenario=scenario,target_xy=list(target),
                obstacle=json.loads(json.dumps(obstacle,allow_nan=False)) if obstacle is not None else None))
    if family in ('fixed','stop'):
        for i in range(1,11):add(i,'nominal',(.52,0.))
    elif family=='random':
        for i in range(1,11):
            for j,(name,low,high) in enumerate((('negative_y',-.06,-.02),('center_y',-.02,.02),('positive_y',.02,.06))):
                add(i,name,(round(rng.uniform(.48,.56),6),round(rng.uniform(low,high),6)),offset=j)
    elif family=='obstacle':
        for i in range(1,11):
            for j,scenario in enumerate(CHALLENGE_SCENARIOS):
                add(i,scenario.name,(scenario.target_x,scenario.target_y),asdict(scenario),j)
    else:raise ValueError('unknown regression cohort')
    return cases


def protocol_manifest():
    body=dict(spec=deepcopy(SPEC),order={family:matrix(family) for family in ('fixed','random','obstacle','stop')},
        planner='RRTConnectkConfigDefault',ompl_rng_seed_claimed=False,
        random_and_obstacle_adapters_ready=False,
        input_acquisition='action-free RGB-D snapshot per changed world before paired executions; no ground-truth pose shortcut')
    return dict(manifest_id=sha256(json.dumps(body,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest(),body=body)


def wilson(successes,total):
    if type(successes) is not int or type(total) is not int or not 0<=successes<=total:raise ValueError('invalid sample counts')
    if not total:return None
    z=1.959963984540054;p=successes/total;denom=1+z*z/total
    center=(p+z*z/(2*total))/denom;half=z*sqrt(p*(1-p)/total+z*z/(4*total*total))/denom
    return [max(0.,center-half),min(1.,center+half)]


def fixed_summary(rows):
    expected=matrix('fixed');by_id={row['case_id']:row for row in rows}
    if len(by_id)!=len(rows) or not set(by_id)<=set(v['case_id'] for v in expected):raise ValueError('duplicate or undeclared cohort trial')
    result={}
    for backend in ('native','python'):
        selected=[by_id[v['case_id']] for v in expected if v['backend']==backend and v['case_id'] in by_id]
        if any(type(v['passed']) is not bool or type(v['controller_failure']) is not bool or type(v['integrity_verified']) is not bool for v in selected):
            raise ValueError('cohort verdict types differ')
        successes=sum(v['passed'] for v in selected);complete=len(selected)==10
        safety=all(v['integrity_verified'] and not v['controller_failure'] for v in selected)
        result[backend]=dict(planned=10,completed=len(selected),unrun=10-len(selected),successes=successes,
            failures=len(selected)-successes,gate=('PASS' if successes>=9 and safety else 'FAIL') if complete else 'INCOMPLETE',
            success_rate_completed=successes/len(selected) if selected else None,success_fraction_planned=successes/10,
            wilson_95_completed=wilson(successes,len(selected)))
    return result
