import pytest

from panda_manipulation.calibrated_bridge_probe import PASSED, STEP, TAIL, arm, slow_bridge, verify_record, verify_slow_bridge
from panda_manipulation.neutral_pre_place import ARM, FINGERS


def test_feedback_uses_canonical_arm_order_without_rewriting_fingers():
    names=list(reversed(ARM+FINGERS))
    positions=list(reversed([float(i) for i in range(7)]+[.024,.024]))
    assert arm(dict(joint_names=names,positions=positions))==list(range(7))


@pytest.mark.parametrize('task,reason', [
    (dict(final_state='SUCCESS',arm_timing_events=[]),'normal calibrated placement'),
    (dict(final_state='FAILED',failure_reason=PASSED,arm_timing_events=[]),'completed stop reason'),
    (dict(final_state='FAILED',arm_timing_events=[dict(phase='ATTACHED_TRANSFER',controller_commanded=True,
         step='ompl_to_pre_place')]),'different carry'),
])
def test_bridge_cannot_promote_a_refusal_or_command_the_frozen_suffix(task,reason):
    audit=dict(bridge_probe=dict(state='REFUSED'),preview_passed=False,checks=[])
    with pytest.raises(ValueError,match=reason):verify_record(task,audit)


def test_refusal_without_a_bridge_command_remains_a_diagnostic_terminal():
    audit=dict(bridge_probe=dict(state='REFUSED'),preview_passed=False,checks=[])
    assert verify_record(dict(final_state='FAILED',arm_timing_events=[]),audit) is None


@pytest.mark.parametrize('execute,admitted,terminal',[(True,False,'SUCCESS'),(False,True,'FAILED'),(True,True,'FAILED')])
def test_placement_flag_cannot_authorize_an_unverified_bridge(execute,admitted,terminal):
    audit=dict(bridge_probe=dict(state='REFUSED',execute_placement=execute,placement_admitted=admitted),
               preview_passed=False,checks=[])
    with pytest.raises(ValueError):
        verify_record(dict(final_state=terminal,arm_timing_events=[]),audit)


def test_slower_bridge_replays_exact_geometry_and_rejects_changed_digest():
    from panda_manipulation.carry_time_law import geometry_digest, time_ns
    from panda_manipulation.shared_arm_timing import trajectory_digest
    from test_carry_time_law import fixture
    original=fixture(); slower,proof=slow_bridge(original)
    geom=geometry_digest(original)
    assert geometry_digest(slower)==geom and proof['law']['ratio']==[6,5]
    projection=dict(geometry_sha256=geom,command_sha256=trajectory_digest(original))
    duration=time_ns(slower.joint_trajectory.points[-1])
    verify_slow_bridge(proof,projection,trajectory_digest(slower),duration)
    with pytest.raises(ValueError,match='does not replay'):
        verify_slow_bridge(proof,projection,trajectory_digest(slower),duration+1)


def test_general_readers_do_not_treat_bridge_stage_label_as_authority():
    from panda_manipulation import low_attitude_transfer, transfer_dispatch_guard
    task=dict(final_state='SUCCESS',enable_transfer_duration_guard=True,enable_low_attitude_transfer=True,
        private_prediction_events=[dict(service=low_attitude_transfer.SERVICE)],
        calibrated_suffix_audit=dict(bridge_probe=dict(state='REFUSED'),preview_passed=False,checks=[]),
        arm_timing_events=[dict(step=STEP,phase='ATTACHED_TRANSFER',controller_commanded=True)])
    for reader in (low_attitude_transfer,transfer_dispatch_guard):
        assert 'cannot claim normal calibrated placement' in reader.readback_errors(task,True)[0]


@pytest.mark.parametrize('fault',[None,'digest','clearance','stage','retimed'])
def test_frozen_command_needs_its_own_exact_spline_proof(fault):
    from panda_manipulation.shared_arm_timing import python_command_errors
    from panda_manipulation.transfer_spline_guard import POLICY
    digest='b'*64
    clearance=dict(policy='phase_world_clearance_v1',scope='active_arm_world_effective_phase_acm',
        sampling_rule='transfer_spline_knots_and_midpoints_v1',minimum_world_clearance_m=.026,
        samples=33,sample_index=1,robot_body='panda_hand',world_object='test_box',wall_time_s=.2)
    guard=dict(policy=POLICY,phase='ATTACHED_TRANSFER',command_sha256=digest,duration_ns=25_000_000_000,
        validated_samples=33,clearance=clearance,wall_time_s=.3,sampled_scene_only=True,retimed=False)
    event=dict(step=TAIL,phase='ATTACHED_TRANSFER',controller_commanded=True,errors=[],
        retimed_trajectory_sha256=digest,execution_trajectory_sha256=digest,frozen_spline_guard=guard)
    if fault=='digest':event['execution_trajectory_sha256']='a'*64
    elif fault=='clearance':clearance['minimum_world_clearance_m']=.004
    elif fault=='stage':event['step']=STEP
    elif fault=='retimed':guard['retimed']=True
    assert bool(python_command_errors(event)) is bool(fault)
