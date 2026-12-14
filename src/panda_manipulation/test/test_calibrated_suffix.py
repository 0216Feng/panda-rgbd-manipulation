from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import calibrated_suffix as calibrated
from panda_manipulation import neutral_pre_place, nominal_release_clearance
from panda_manipulation.execution_profiles import readback_errors as formal_errors
from panda_manipulation.transfer_dispatch_guard import POLICY as TRANSFER_GUARD


def fixture(monkeypatch):
    # These contracts have their own request/response validation tests.
    monkeypatch.setattr(neutral_pre_place, 'verified', lambda row, events, *, calibrated: calibrated)
    monkeypatch.setattr(nominal_release_clearance, 'errors', lambda event: [])
    names = list(neutral_pre_place.ARM + neutral_pre_place.FINGERS)
    source = {'owner': 'held'}
    initial = [0.] * 7 + [.024] * 2
    audit = dict(policy=calibrated.POLICY, anchor=dict(
        feedback=dict(joint_names=names, positions=initial, velocities=[0.]*9,
                      header_age_s=.02, receipt_age_s=.01, stamp_ns=2),
        place={}, pre_place={}, source_expected=source, source_event_sequence=4),
        checks=[], preview_passed=True, input_trajectory_sha256='a' * 64, transfer_endpoint=[.01] * 7)
    events = []
    prior = initial[:]
    for i, (stage, phase, mode) in enumerate(calibrated.PHASES, 1):
        if stage == 'retreat':
            audit['checks'].append(dict(stage='release_state', success=True, executed=False))
            prior[-2:] = [.035] * 2
        endpoint = [v + .01 for v in prior[:7]] + prior[7:]
        request = dict(mode=mode, phase=phase, source_phase='ATTACHED_TRANSFER',
                       start_state=dict(joint_state=dict(name=names, position=prior[:])))
        event = dict(sequence=i, service=calibrated.SERVICE, mode=mode, phase=phase, request=request,
                     executed=False, source_phase='ATTACHED_TRANSFER', source_expected=deepcopy(source),
                     source_scene_event_sequence=4, errors=[], source_validation_errors=[], fraction=1.,
                     source_acquisition_report=dict(valid=True),
                     calibrated_suffix_path_sha256='a' * 64,
                     calibrated_suffix_endpoint=dict(name=names, position=endpoint[:]))
        if stage == 'retreat':
            event[nominal_release_clearance.STAGE] = dict(distance_m=.007)
        events.append(event)
        audit['checks'].append(dict(stage=stage, success=True, executed=False, private_prediction_sequence=i,
                                    joint_path_length_rad=.3, trajectory_quality=dict(duration_s=1.)))
        prior = endpoint
    return audit, events


@pytest.mark.parametrize('damage', [None, 'service', 'owner', 'epoch', 'wrong_start', 'fake_transfer',
                                   'low_clearance', 'unsafe_length', 'missing_home', 'executed_preview'])
def test_preview_requires_a_connected_read_only_suffix(monkeypatch, damage):
    audit, events = fixture(monkeypatch)
    if damage == 'service':
        events[1]['service'] = '/evaluate_continuous_loaded_descent'
    elif damage == 'owner':
        events[1]['source_expected'] = {}
    elif damage == 'epoch':
        events[1]['source_scene_event_sequence'] += 1
    elif damage == 'wrong_start':
        events[1]['request']['start_state']['joint_state']['position'][0] += .001
    elif damage == 'fake_transfer':
        audit['input_trajectory_sha256'] = 'b' * 64
    elif damage == 'low_clearance':
        events[-2][nominal_release_clearance.STAGE]['distance_m'] = .004
    elif damage == 'unsafe_length':
        audit['checks'][0]['joint_path_length_rad'] = 4.51
    elif damage == 'missing_home':
        audit['checks'].pop()
    elif damage == 'executed_preview':
        events[-1]['executed'] = True
    assert calibrated.verified(audit, events) is (damage is None)


def test_no_controller_dispatch_from_an_incomplete_preview(monkeypatch):
    audit, events = fixture(monkeypatch)
    audit.update(retimed_confirmation=deepcopy(audit['anchor']), retimed_endpoint=[.01]*7,
                 pre_transfer_attachment_check={'passed':True},arm_timing_sequence=7,
                 retimed_feedback_wait=dict(outcome='ACCEPTED',reason=None,maximum_wait_s=.15,
                     started_monotonic_s=1.,ended_monotonic_s=1.1,attempts=[
                         dict(monotonic_s=1.,wait='stale_joint_feedback'),dict(monotonic_s=1.1,wait=None)]))
    command = dict(sequence=7, phase='ATTACHED_TRANSFER', step=calibrated.STEP,
                   controller_commanded=True, input_trajectory_sha256='a' * 64,
                   source_expected=audit['anchor']['source_expected'],
                   transfer_dispatch_guard=dict(policy=TRANSFER_GUARD,duration_ns=10**9,joint_path_rad=.3))
    task = dict(final_state='FAILED', enable_calibrated_suffix=True, calibrated_suffix_audit=audit,
                private_prediction_events=events, arm_timing_events=[command])
    assert calibrated.readback_errors(task,True) == []
    assert 'calibrated suffix' in formal_errors({},task,'python')[0]
    command['input_trajectory_sha256'] = 'b' * 64
    assert calibrated.readback_errors(task,True)
    command['input_trajectory_sha256'] = 'a' * 64
    audit['retimed_confirmation']['feedback']['positions'][0] += .002
    assert calibrated.readback_errors(task,True)
    audit['retimed_confirmation'] = deepcopy(audit['anchor'])
    audit['retimed_feedback_wait']['ended_monotonic_s'] = 1.2
    assert calibrated.readback_errors(task,True)
    audit['retimed_feedback_wait']['ended_monotonic_s'] = 1.1
    audit['preview_passed'] = False
    assert calibrated.readback_errors(task,True)


@pytest.mark.parametrize('damage',[None,'stale','predicted','lost_owner','missing_retreat'])
def test_after_transfer_preview_has_measured_start_and_fresh_predictions(monkeypatch,damage):
    audit,events=fixture(monkeypatch)
    audit['checks']=audit['checks'][1:]
    audit['prediction_floor']=1
    audit['anchor']['feedback']['positions']=events[0]['calibrated_suffix_endpoint']['position'][:]
    if damage=='stale':audit['prediction_floor']=2
    elif damage=='predicted':audit['anchor']['feedback']['positions'][0]+=.001
    elif damage=='lost_owner':events[1]['source_scene_event_sequence']+=1
    elif damage=='missing_retreat':audit['checks'].pop(-2)
    assert calibrated.verified(audit,events,after_transfer=True) is (damage is None)


def test_transfer_retry_requires_same_owned_unsent_refusal_and_lift_seed(monkeypatch):
    from panda_manipulation import low_attitude_transfer
    from panda_manipulation.neutral_pre_place import FIELD, LIFT_SEED
    monkeypatch.setattr(neutral_pre_place, 'verified', lambda row, events, *, calibrated: calibrated)
    monkeypatch.setattr(low_attitude_transfer, 'checked',
                        lambda row, events, *, rejected: rejected and row.get('executed') is False)
    anchor = dict(pre_place={'x': .5}, source_event_sequence=3, source_expected={'id': 'held'})
    first = dict(success=False, executed=False, private_prediction_sequence=1)
    first[FIELD] = dict(goal=anchor['pre_place'], lift_joint_names=['arm'], lift_joint_positions=[.2])
    events = [dict(source_expected=anchor['source_expected'], source_scene_event_sequence=3), {}]
    second = deepcopy(first)
    second[FIELD].update(seed_policy=LIFT_SEED, private_prediction_sequence=2)
    audit = dict(transfer_seed_retry=first, checks=[second], anchor=anchor, preview_passed=False)
    assert calibrated.retry_evidence(audit, events)
    for key, value in (('goal', {}), ('private_prediction_sequence', 1), ('lift_joint_positions', [.3])):
        mutated = deepcopy(audit)
        mutated['checks'][0][FIELD][key] = value
        assert not calibrated.retry_evidence(mutated, events)
    first['executed'] = True
    assert not calibrated.retry_evidence(audit, events)


def test_calibrated_preview_replans_at_most_once_and_never_dispatches_a_refusal(monkeypatch):
    from panda_manipulation import loaded_path_precheck, private_loaded_reverse
    attempts, failures, verified_anchors = [], [], []
    monkeypatch.setattr(private_loaded_reverse, 'verify_anchor', lambda node, anchor: verified_anchors.append(anchor))
    monkeypatch.setattr(loaded_path_precheck, 'LoadedPathPrecheck',
                        lambda node, candidate, state, complete, **kwargs: NS(checks=[], complete=complete))
    monkeypatch.setattr(calibrated, 'retryable_transfer', lambda *args: True)
    def probe(trial, *, lift_seed=False):
        attempts.append(lift_seed)
        trial.complete(False, [{'stage': 'transfer', 'success': False}], 'over limit')
    monkeypatch.setattr(neutral_pre_place, 'probe', probe)
    operation = calibrated.Execution.__new__(calibrated.Execution)
    operation.node = NS(active=True, candidate={}, private_prediction_events=[],
        enable_low_attitude_transfer=True, finish_failed=failures.append, computation_budget=NS(check=lambda: None))
    operation.prefix, operation.state = None, {}
    operation.anchor, operation.audit = dict(place={}, pre_place={}), {}
    operation.preview()
    assert attempts == [False, True] and len(verified_anchors) == 2
    assert failures == ['calibrated suffix preview: over limit']
    assert operation.audit['transfer_seed_retry'] == {'stage': 'transfer', 'success': False}


@pytest.mark.parametrize('failure',[None,'worker','guard','dispatch_limit','duration'])
def test_calibrated_projection_never_bypasses_the_independent_guard(monkeypatch,failure):
    from panda_manipulation import shared_arm_timing, transfer_dispatch_guard, transfer_spline_projection
    reference,candidate,constraints=object(),object(),object()
    errors=[];sent=[];checked=[]
    operation=calibrated.Execution.__new__(calibrated.Execution)
    operation.node=NS(active=True,enable_flat_transfer_spline_projection=True)
    event=dict(source_expected={'identity':'owned'})

    def project(node,source,accepted,failed,*,calibrated_rest):
        assert node is operation.node and source is reference and calibrated_rest is True
        if failure=='worker':failed('projection refused')
        else:accepted(candidate,dict(source_sha256='a'*64,duration_ns=41_000_000_000 if failure=='duration' else 39_000_000_000))

    def verify(node,value,required_constraints,scope,accepted,failed):
        assert node is operation.node and value is candidate and required_constraints is constraints
        assert scope==event['source_expected']
        checked.append(True)
        if failure=='guard':failed('spline audit refused')
        else:accepted(dict(command_sha256='b'*64))

    monkeypatch.setattr(transfer_spline_projection,'project_async',project)
    monkeypatch.setattr(transfer_spline_projection,'verify_async',verify)
    monkeypatch.setattr(transfer_dispatch_guard,'record_path',lambda row,path: ['path refused'] if failure=='dispatch_limit' else [])
    monkeypatch.setattr(shared_arm_timing,'trajectory_digest',lambda value:'a'*64)
    operation.await_retimed=lambda row,path,ready,failed: sent.append(path)
    operation.schedule_retimed(event,reference,constraints,None,errors.append)
    assert bool(checked) is (failure not in ('duration','worker'))
    assert sent==([candidate] if failure is None else [])
    assert bool(errors) is (failure is not None)
    assert ('spline_guard' in event) is (failure is None)


def test_decoding_projected_command_does_not_mutate_json_evidence():
    import json
    from rosidl_runtime_py.convert import message_to_ordereddict
    from test_carry_time_law import fixture as time_law_fixture
    original=time_law_fixture()
    value=json.loads(json.dumps(message_to_ordereddict(original)))
    before=deepcopy(value)
    assert calibrated.decode_projected_command(value)==original
    assert value==before
    assert json.dumps(value)==json.dumps(before)
