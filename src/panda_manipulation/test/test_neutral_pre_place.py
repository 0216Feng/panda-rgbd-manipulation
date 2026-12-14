from copy import deepcopy

import pytest

from panda_manipulation.home_feedback import HOME
from panda_manipulation.neutral_pre_place import ARM, FINGERS, FIELD, LIFT_SEED, readback_errors, verified
from panda_manipulation.execution_profiles import readback_errors as formal_errors


def evidence():
    names = list(ARM + FINGERS)
    lift = [.1, -.6, .2, -2., .3, 1.6, .4, .024, .024]
    solved = [.2, .6, -.8, -1.6, .3, 1.9, .03, .024, .024]
    goal = dict(frame_id='panda_link0', position=dict(x=.5, y=-.3, z=.26),
                orientation=dict(x=1., y=0., z=0., w=0.))
    payload = dict(id='target_cube', header=dict(frame_id='panda_hand'))
    source = dict(source_phase='APPROACH_WORLD', source_expected={'scene': 1}, executed=False)
    ik = dict(sequence=1, mode=0, phase='ATTACHED_DESCENT', fraction=1.,
        errors=[], source_validation_errors=[], source_acquisition_report=dict(valid=True),
        neutral_ik_solution=dict(name=names[:], position=solved[:]), **source)
    ik['request'] = dict(mode=0, phase=ik['phase'], source_phase=ik['source_phase'],
        start_state=dict(joint_state=dict(name=names[:], position=HOME + lift[7:])),
        header=dict(frame_id=goal['frame_id']), payload=deepcopy(payload),
        waypoints=[dict(position=deepcopy(goal['position']), orientation=deepcopy(goal['orientation']))])
    start = dict(joint_state=dict(name=names[:], position=lift[:]))
    constraints = dict(position_constraints=[], orientation_constraints=[], visibility_constraints=[],
        joint_constraints=[dict(joint_name=n, position=p, tolerance_above=.002, tolerance_below=.002)
                           for n,p in zip(ARM,solved)])
    plan = dict(sequence=2, mode=2, phase='ATTACHED_TRANSFER', **source)
    plan['request'] = dict(mode=2, phase=plan['phase'], source_phase=plan['source_phase'],
        payload=deepcopy(payload), start_state=deepcopy(start),
        motion_plan_request=dict(start_state=deepcopy(start), goal_constraints=[constraints]))
    report = dict(stage='transfer', executed=False, nominal_payload_attached=True,
        private_prediction_sequence=2, success=True)
    report[FIELD] = dict(private_prediction_sequence=1, lift_joint_names=names[:],
        lift_joint_positions=lift[:], goal=goal, success=True, joint_goal=solved[:7])
    return report, [ik, plan]


@pytest.mark.parametrize('damage',[None,'seed','goal','reply','fingers','start','payload','constraint','executed'])
def test_neutral_transfer_cannot_substitute_home_for_the_loaded_lift_state(damage):
    report, events = evidence()
    ik, plan = events
    if damage == 'seed':
        ik['request']['start_state']['joint_state']['position'][0] = .1
    elif damage == 'goal':
        ik['request']['waypoints'][0]['position']['x'] += .01
    elif damage == 'reply':
        ik['neutral_ik_solution']['position'][0] += .1
    elif damage == 'fingers':
        ik['neutral_ik_solution']['position'][-1] = .035
    elif damage == 'start':
        plan['request']['start_state']['joint_state']['position'][:7] = HOME
    elif damage == 'payload':
        plan['request']['payload']['id'] = 'other'
    elif damage == 'constraint':
        plan['request']['motion_plan_request']['goal_constraints'][0]['joint_constraints'][0]['tolerance_above'] = .02
    elif damage == 'executed':
        plan['executed'] = True
    assert verified(report,events) is (damage is None)


def test_geometric_ik_refusal_can_advance_but_not_an_unrelated_failure():
    report, events = evidence()
    report.pop('private_prediction_sequence')
    report['success'] = report[FIELD]['success'] = False
    ik = events[0]
    ik.update(source_acquisition_report=dict(valid=False,failure_stage='ik'),
        diagnostic_validation_errors=[],goal_clearance_validation_errors=[],wall_time_s=.02,
        errors=['private collision-aware IK failed'])
    assert verified(report,events)
    ik['errors'] = ['bad scene']
    assert not verified(report,events)


def test_tight_neutral_goal_rejects_a_loose_plan_but_can_read_archived_requests():
    report, events = evidence()
    assert verified(report,events)
    report[FIELD]['goal_tolerance_rad'] = .0005
    assert not verified(report,events)
    for joint in events[1]['request']['motion_plan_request']['goal_constraints'][0]['joint_constraints']:
        joint['tolerance_above'] = joint['tolerance_below'] = .0005
    assert verified(report,events)


def test_retry_ik_seed_is_the_measured_lift_and_is_calibrated_only():
    from panda_manipulation.calibrated_suffix import SERVICE
    report, events = evidence()
    report[FIELD]['seed_policy'] = LIFT_SEED
    for event in events:
        event.update(service=SERVICE, source_phase='ATTACHED_TRANSFER')
        event['request']['source_phase'] = 'ATTACHED_TRANSFER'
    assert not verified(report, events, calibrated=True)
    events[0]['request']['start_state']['joint_state']['position'] = report[FIELD]['lift_joint_positions'][:]
    assert verified(report, events, calibrated=True)
    assert not verified(report, events)
    events[0]['request']['start_state']['joint_state']['position'][-1] = .035
    assert not verified(report, events, calibrated=True)


def test_readback_requires_coverage_without_promoting_diagnostic_to_formal_cohort():
    report, events = evidence()
    task = dict(enable_neutral_pre_place=True,enable_tilted_grasp_standoff=True,
        enable_continuous_loaded_descent=True,private_prediction_events=events,
        grasp_candidate_prevalidation_results=[
            dict(candidate_id='shared_palm_v1_pitch-20_yaw00',loaded_path_checks=[report])])
    assert readback_errors(task,True) == []
    assert 'neutral pre-place' in formal_errors({},task,'python')[0]
    report.pop(FIELD)
    assert readback_errors(task,True)
    assert readback_errors({},False) == []


@pytest.mark.parametrize('damage',[None,'home','service','proof','policy','source'])
def test_reachable_seed_is_nominal_only_and_bound_to_lift_and_service(damage):
    from panda_manipulation.neutral_pre_place import REACHABLE,REACHABLE_SERVICE,REACHABLE_PROOF
    report,events=evidence()
    meta=report[FIELD];ik=events[0]
    meta['seed_policy']=REACHABLE
    ik.update(service=REACHABLE_SERVICE,service_reason=REACHABLE_PROOF)
    ik['request']['start_state']['joint_state']['position']=meta['lift_joint_positions'][:]
    if damage=='home':ik['request']['start_state']['joint_state']['position'][:7]=HOME
    if damage=='service':ik.pop('service')
    if damage=='proof':ik.pop('service_reason')
    if damage=='policy':meta.pop('seed_policy')
    if damage=='source':ik['source_phase']='ATTACHED_TRANSFER'
    assert verified(report,events) is (damage is None)
    assert not verified(report,events,calibrated=True)


@pytest.mark.parametrize('damage',[None,'service','phase','stage','fraction','reason','ik_callback','no_scene'])
def test_reachable_seed_refusal_is_not_an_ik_callback_or_permission_to_move(damage):
    from panda_manipulation.neutral_pre_place import REACHABLE,REACHABLE_SERVICE
    report,events=evidence()
    report.pop('private_prediction_sequence')
    proof=report[FIELD];proof.update(success=False,seed_policy=REACHABLE)
    report['success']=False
    ik=events[0]
    ik.update(service=REACHABLE_SERVICE,errors=['bounded pre-place contact: obstacle/panda_link3'],fraction=0.,
              diagnostic_validation_errors=[],goal_clearance_validation_errors=[],ik_diagnostic_validation_errors=[],
              ik_diagnostics=dict(available=False),wall_time_s=.02,
              source_acquisition_report=dict(source_acquisition='authoritative_scene_snapshot_v1',
                  source_snapshot_received=True,source_is_diff=False,source_components=1023,
                  source_acquisition_wall_s=.001,planning_budget_s=0.,valid=False,failure_stage='pre_place_seed'))
    ik['request']['start_state']['joint_state']['position']=proof['lift_joint_positions'][:]
    if damage=='service':ik.pop('service')
    if damage=='phase':ik['source_phase']='ATTACHED_TRANSFER'
    if damage=='stage':ik['source_acquisition_report']['failure_stage']='ik'
    if damage=='fraction':ik['fraction']=1.
    if damage=='reason':ik['errors']=['timed out']
    if damage=='ik_callback':ik['ik_diagnostics']['available']=True
    if damage=='no_scene':ik['source_acquisition_report']['source_snapshot_received']=False
    assert verified(report,events) is (damage is None)
