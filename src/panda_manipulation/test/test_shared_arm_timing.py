"""Shared final-command time law, not a matched-planning or physical assertion."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import pytest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from panda_manipulation.shared_arm_timing import (
    POLICY,PHASE_SCALES,PARAMETERS,validate_policy,trajectory_digest,response_timing_errors,response_timing_report,
    python_readback_errors,native_readback_errors,
)


def fixture(phase='ATTACHED_TRANSFER'):
    trajectory=RobotTrajectory()
    trajectory.joint_trajectory.joint_names=[f'panda_joint{i}' for i in range(1,8)]
    first=JointTrajectoryPoint(positions=[0.]*7,velocities=[.00001]*7)
    last=JointTrajectoryPoint(positions=[.1]*7,velocities=[0.]*7)
    last.time_from_start.sec=2
    trajectory.joint_trajectory.points=[first,last]
    request=SimpleNamespace(arm_timing_policy=POLICY,phase=phase,trajectory=trajectory)
    response=SimpleNamespace(valid=True,reason='',wall_time_s=.01,validated_samples=30,
        trajectory=deepcopy(trajectory),arm_timing_policy=POLICY,timing_phase=phase,timing_applied=True,
        timing_velocity_scaling=PHASE_SCALES[phase],timing_acceleration_scaling=PHASE_SCALES[phase],
        timing_path_tolerance=PARAMETERS['path_tolerance'],timing_resample_dt=PARAMETERS['resample_dt'],
        timing_min_angle=PARAMETERS['min_angle'],timing_raw_start_velocities=[.00001]*7,
        timing_raw_end_velocities=[1e-12]*7)
    return request,response


@pytest.mark.parametrize('phase',PHASE_SCALES)
def test_all_contact_phases_have_identical_service_contract(phase):
    request,response=fixture(phase)
    assert not response_timing_errors(request,response)
    assert response_timing_report(response)['timing_raw_start_velocities']==[.00001]*7


@pytest.mark.parametrize('damage',['policy','phase','scale','tolerance','dt','angle','start','end','valid','budget','samples'])
def test_retiming_failure_or_unproven_parameters_cannot_reach_execution(damage):
    request,response=fixture()
    if damage=='policy':response.arm_timing_policy='legacy'
    elif damage=='phase':response.timing_phase='READY_WORLD'
    elif damage=='scale':response.timing_velocity_scaling=.15
    elif damage=='tolerance':response.timing_path_tolerance=.001
    elif damage=='dt':response.timing_resample_dt=.1
    elif damage=='angle':response.timing_min_angle=.001
    elif damage=='start':response.trajectory.joint_trajectory.points[0].velocities=[0.]*7
    elif damage=='end':response.trajectory.joint_trajectory.points[-1].velocities=[.001]*7
    elif damage=='valid':response.valid=False
    elif damage=='budget':response.wall_time_s=6.2
    elif damage=='samples':response.validated_samples=0
    assert response_timing_errors(request,response)


def test_actual_command_digest_binds_time_and_velocity_not_only_endpoint():
    request,response=fixture()
    before=trajectory_digest(response.trajectory)
    response.trajectory.joint_trajectory.points[-1].time_from_start.nanosec=1
    assert trajectory_digest(response.trajectory)!=before


def test_legacy_timing_policy_is_preserved_and_unknown_policy_rejected():
    assert validate_policy('none')=='none'
    with pytest.raises(ValueError):validate_policy('fast')


def test_shared_retiming_precedes_start_guard_and_controller_dispatch():
    root=Path(__file__).resolve().parents[3]
    source=(root/'src/panda_manipulation/panda_manipulation/pick_plan_pipeline.py').read_text()
    method=source.split('def handle_successful_trajectory(',1)[1].split('def on_execute_goal_response',1)[0]
    assert method.index('self.retime_arm_command(')<method.index('start_check = self.execution_start_check(')<method.index('send_goal_async(goal)')
    backend=source.split('def ompl_was_executed_by_move_group(self)',1)[1].split('def ',1)[0]
    assert "getattr(self,'arm_timing_policy','none')=='none'" in backend
    server=(root/'src/panda_manipulation_cpp/src/payload_prediction_server.cpp').read_text()
    method=server.split('void retime(',1)[1].split('moveit_msgs::msg::PlanningScene source_snapshot',1)[0]
    assert 'scene->isStateColliding(point)' in method
    assert '4096' in method and 'std::chrono::seconds(6)' in method


def test_native_and_service_use_same_header_implementation():
    root=Path(__file__).resolve().parents[3]
    for name in ('mtc_manipulation_smoke.cpp','payload_prediction_server.cpp'):
        source=(root/'src/panda_manipulation_cpp/src'/name).read_text()
        assert 'apply_shared_arm_timing(' in source


@pytest.mark.parametrize('damage',[None,'digest','action','phase','source'])
def test_python_actual_command_provenance_is_not_only_configuration(damage):
    from test_payload_prediction import fixture as prediction_fixture
    from panda_manipulation.payload_contact_session import scene_snapshot
    _,_,original=prediction_fixture('APPROACH_WORLD')
    scene=scene_snapshot(original.source_scope)
    _,response=fixture('APPROACH_WORLD')
    event=dict(sequence=1,step='cartesian_approach',phase='APPROACH_WORLD',errors=[],executed=True,
        controller_commanded=True,action_status=4,error_code=1,wall_time_s=.01,validated_samples=30,
        timing=response_timing_report(response),source_expected=scene,source_observed=deepcopy(scene),
        input_trajectory_sha256='a'*64,retimed_trajectory_sha256='b'*64,execution_trajectory_sha256='b'*64)
    if damage=='digest':event['execution_trajectory_sha256']='c'*64
    elif damage=='action':event['executed']=False
    elif damage=='phase':event['phase']='ATTACHED_TRANSFER'
    elif damage=='source':event['source_observed']['world']['collision_objects'][0]['pose']['position']['x']+=.1
    errors=python_readback_errors(dict(arm_timing_policy=POLICY,arm_timing_events=[event]))
    assert bool(errors)==(damage is not None)


@pytest.mark.parametrize('damage',[None,'order','phase','start','duration'])
def test_native_report_is_bound_to_actual_controller_points(damage):
    timing=dict(event='shared_arm_timing',stage='move to pick',phase='READY_WORLD',velocity=.1,acceleration=.1,
        **PARAMETERS,raw_start_velocities=[.00001]*7,raw_end_velocities=[1e-12]*7,timed_waypoints=2,duration_s=2.)
    command=dict(event='controller_command',stage='move to pick',joint_names=[f'panda_joint{i}' for i in range(1,8)],
        points=[dict(velocities=[.00001]*7,time_from_start_s=0.),dict(velocities=[0.]*7,time_from_start_s=2.)])
    events=[timing,command]
    if damage=='order':events.reverse()
    elif damage=='phase':timing['phase']='ATTACHED_TRANSFER'
    elif damage=='start':command['points'][0]['velocities']=[0.]*7
    elif damage=='duration':command['points'][-1]['time_from_start_s']=3.
    errors=native_readback_errors(dict(arm_timing_policy=POLICY,execution_retiming=POLICY,execution_events=events))
    assert bool(errors)==(damage is not None)
