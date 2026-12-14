from copy import deepcopy
from math import hypot
from types import SimpleNamespace

import pytest

from panda_manipulation.carry_time_law import geometry_digest, time_ns, trajectory_inputs
from panda_manipulation.loaded_transfer_duration import confirm
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation import transfer_spline_projection as projection
from panda_manipulation.transfer_spline_guard import response_evidence
from test_transfer_spline_guard import fixture


def example():
    request, response, scene = fixture()
    reference = deepcopy(request.trajectory)
    reference.joint_trajectory.points[-1].time_from_start.sec = 1
    candidate = request.trajectory
    proof = dict(policy=projection.POLICY, source_sha256=trajectory_digest(reference),
                 command_sha256=trajectory_digest(candidate), geometry_sha256=geometry_digest(candidate),
                 duration_ns=time_ns(candidate.joint_trajectory.points[-1]))
    guard = response_evidence(request, response, scene)
    return reference, candidate, proof, guard


def test_selected_command_requires_fresh_matching_reference_and_exact_cache():
    reference, candidate, proof, _ = example()
    cache = dict(trajectory=candidate, projection=proof)
    selected = dict(spline_projection=deepcopy(proof))
    assert projection.approved_command(cache, reference, selected) == (candidate, proof)
    reference.joint_trajectory.points[-1].time_from_start.nanosec = 1
    with pytest.raises(ValueError, match='fresh retiming differs'):
        projection.approved_command(cache, reference, selected)
    reference.joint_trajectory.points[-1].time_from_start.nanosec = 0
    candidate.joint_trajectory.points[-1].velocities[0] = .001
    with pytest.raises(ValueError, match='cached projected command changed'):
        projection.approved_command(cache, reference, selected)


def test_calibrated_seed_changes_only_initial_derivatives_within_analytic_bound():
    from test_carry_time_law import fixture as time_law_fixture
    reference=time_law_fixture()
    velocities=[-.0000495323,-.0000254705,.000075,.0000131817,-.0000144824,.000119134,.000129945]
    reference.joint_trajectory.points[0].velocities=velocities
    original=deepcopy(reference)
    with pytest.raises(ValueError,match='initial derivative'):
        trajectory_inputs(reference)
    seed,proof=projection.calibrated_rest_seed(reference)
    assert reference==original and geometry_digest(seed)==geometry_digest(original)
    assert proof['reference_velocities']==velocities
    assert proof['first_interval_ns']==20_000_001
    assert proof['geometry_bound_rad']==pytest.approx(.4*.020000001*hypot(*velocities))
    assert list(seed.joint_trajectory.points[0].velocities)==[0.]*7
    assert seed.joint_trajectory.points[1:]==reference.joint_trajectory.points[1:]


@pytest.mark.parametrize('velocities,interval', [([.001]*7,20_000_000), ([float('nan')]*7,20_000_000), ([0.]*7,0)])
def test_calibrated_rest_rejects_large_or_invalid_reference_change(velocities,interval):
    with pytest.raises(ValueError):
        projection.calibrated_rest_proof(velocities,interval)


@pytest.mark.parametrize('damage', [None, 'reference', 'guard_digest', 'guard_timing', 'guard_floor', 'missing_final_guard'])
def test_confirmation_requires_both_spline_checks(damage):
    _, _, proof, guard = example()
    branch = dict(seed_index=2, passed=True, duration_screen=dict(outcome='ACCEPTED', input_sha256='a' * 64,
        retimed_sha256=proof['command_sha256'], duration_ns=proof['duration_ns'], constraints={},
        spline_projection=deepcopy(proof), spline_guard=deepcopy(guard)))
    audit = dict(selected_seed_index=2, branches=[branch])
    event = dict(input_trajectory_sha256='a' * 64, retimed_trajectory_sha256=proof['command_sha256'],
                 loaded_transfer_orientation=dict(constraints={}), clearance=dict(minimum_world_clearance_m=.007),
                 spline_projection=deepcopy(proof), spline_guard=deepcopy(guard))
    event['spline_guard']['wall_time_s'] = .03
    if damage == 'reference':
        event['spline_projection']['source_sha256'] = 'b' * 64
    elif damage == 'guard_digest':
        event['spline_guard']['command_sha256'] = 'b' * 64
    elif damage == 'guard_timing':
        event['spline_guard']['retimed'] = True
    elif damage == 'guard_floor':
        event['spline_guard']['clearance']['minimum_world_clearance_m'] = .005
    elif damage == 'missing_final_guard':
        event.pop('spline_guard')
    if damage:
        with pytest.raises((ValueError, KeyError)):
            confirm(audit, event, proof['duration_ns'])
    else:
        confirm(audit, event, proof['duration_ns'])


@pytest.mark.parametrize('damage', [None, 'missing_attempt', 'earlier_success', 'unknown_joint', 'duration'])
def test_bounded_search_records_first_feasible_profile(damage):
    source_ns = 37_000_000_000
    stretched_ns = round(source_ns * 1.045)
    duration = stretched_ns + round(stretched_ns * .01)
    search = dict(stretch_milli=1045, attempts=[dict(stretch_milli=1025, infeasible_joint='panda_joint2'),
        dict(stretch_milli=1035, infeasible_joint='panda_joint2'), dict(stretch_milli=1045, infeasible_joint=None)])
    if damage == 'missing_attempt':
        search['attempts'].pop(0)
    elif damage == 'earlier_success':
        search['attempts'][0]['infeasible_joint'] = None
    elif damage == 'unknown_joint':
        search['attempts'][0]['infeasible_joint'] = 'not_an_arm_joint'
    elif damage == 'duration':
        duration -= 100
    if damage:
        with pytest.raises(ValueError):
            projection.validate_search(search, source_ns, duration)
    else:
        projection.validate_search(search, source_ns, duration)


@pytest.mark.parametrize('fault', ['joint', 'payload', 'timeout', 'drift'])
def test_post_guard_wait_accepts_only_new_fresh_anchor(monkeypatch, fault):
    from panda_manipulation import private_loaded_reverse as loaded
    from panda_manipulation.attachment_calibration import CalibrationReferenceStale

    now = [1.]
    timers, accepted, failed = [], [], []
    monkeypatch.setattr(projection.time, 'monotonic', lambda: now[0])

    def verify(node, anchor):
        assert anchor == 'same held anchor'
        if fault == 'drift':
            raise ValueError('held payload moved')
        if now[0] == 1.:
            if fault == 'joint':
                raise loaded.LoadedFeedbackStale(dict(header_age_s=.16, receipt_age_s=.16))
            raise CalibrationReferenceStale(.18)

    def create_timer(period, callback, **kwargs):
        assert period == .005 and kwargs['clock'] is not None
        value = SimpleNamespace(callback=callback, cancel=lambda: None)
        timers.append(value)
        return value

    monkeypatch.setattr(loaded, 'verify_anchor', verify)
    node = SimpleNamespace(active=True, computation_budget=SimpleNamespace(check=lambda: None),
                           create_timer=create_timer, destroy_timer=lambda timer: None)
    record = {}
    projection.await_guarded_anchor(node, 'same held anchor', record, lambda: accepted.append(True), failed.append)
    if fault == 'drift':
        assert not timers and not accepted and failed == ['held payload moved']
        return
    assert len(timers) == 1 and not accepted and not failed
    now[0] += .151 if fault == 'timeout' else .02
    timers[0].callback()
    if fault == 'timeout':
        assert not accepted and 'exceeded 150 ms' in failed[0]
        return
    assert accepted == [True] and not failed
    assert record['attempts'][0]['wait'] == f'stale_{fault}_feedback'
    projection.validate_anchor_wait(record)
    record['maximum_wait_s'] = .2
    with pytest.raises(ValueError):
        projection.validate_anchor_wait(record)


@pytest.mark.parametrize('projected,calibrated,clock,waits', [
    (False, False, 'receipt', False), (True, False, 'receipt', True),
    (False, True, 'acquisition', True), (False, True, 'receipt', False),
])
def test_final_dispatch_wait_recognizes_only_guarded_stale_payload(monkeypatch, projected, calibrated, clock, waits):
    from panda_manipulation import private_loaded_reverse as loaded
    from panda_manipulation.attachment_calibration import CalibrationReferenceStale

    node = SimpleNamespace(enable_flat_transfer_spline_projection=projected,
                           enable_calibrated_suffix=calibrated,loaded_transfer_pose_clock=clock,
                           computation_budget=SimpleNamespace(check=lambda: None))

    def stale(*args):
        raise CalibrationReferenceStale(.16)

    monkeypatch.setattr(loaded, 'verify_anchor', stale)
    if waits:
        assert loaded.dispatch_anchor_pending(node, {}) == 'waiting for fresh loaded payload feedback: receipt=0.160000s'
    else:
        with pytest.raises(CalibrationReferenceStale):
            loaded.dispatch_anchor_pending(node, {})

    def changed(*args):
        raise ValueError('held payload moved')

    monkeypatch.setattr(loaded, 'verify_anchor', changed)
    with pytest.raises(ValueError, match='held payload moved'):
        loaded.dispatch_anchor_pending(node, {})
