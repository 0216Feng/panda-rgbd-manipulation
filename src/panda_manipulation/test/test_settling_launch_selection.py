"""Execute actual argument declarations without starting nodes or physics."""
import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('filename',['gazebo_pick.launch.py','mtc_gazebo_execution.launch.py','mtc_plan_smoke.launch.py'])
@pytest.mark.parametrize('policy',[None,'none','shared_payload_settling_v1','shared_payload_settling_reset_v2','unknown'])
def test_actual_launch_declaration_admits_both_policies_but_rejects_unknown_without_sdk(monkeypatch,filename,policy):
    monkeypatch.setattr(Node,'execute',lambda *args:pytest.fail('argument test must not start a node'))
    spec=importlib.util.spec_from_file_location('settling_launch_test',ROOT/'launch'/filename)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    description=module.generate_launch_description()
    actions=[action for action in description.entities if isinstance(action,DeclareLaunchArgument)
             and action.name=='payload_settling_policy']
    assert len(actions)==1
    context=LaunchContext()
    if policy is not None:context.launch_configurations['payload_settling_policy']=policy
    if policy=='unknown':
        with pytest.raises(RuntimeError):actions[0].execute(context)
    else:
        actions[0].execute(context)
        assert context.launch_configurations['payload_settling_policy']==(policy or 'none')


@pytest.mark.parametrize('filename',['gazebo_pick.launch.py','mtc_gazebo_execution.launch.py'])
@pytest.mark.parametrize('profile',[None,'none','settling_x025n_050ms_v1','settling_hand_y025n_050ms_v1','unknown'])
def test_fault_profile_declaration_is_default_off_and_explicit(filename,profile):
    spec=importlib.util.spec_from_file_location('settling_launch_profile_test',ROOT/'launch'/filename)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    actions=[a for a in module.generate_launch_description().entities if isinstance(a,DeclareLaunchArgument)
             and a.name=='settling_disturbance_profile']
    assert len(actions)==1;context=LaunchContext()
    if profile is not None:context.launch_configurations['settling_disturbance_profile']=profile
    if profile=='unknown':
        with pytest.raises(RuntimeError):actions[0].execute(context)
    else:
        actions[0].execute(context)
        assert context.launch_configurations['settling_disturbance_profile']==(profile or 'none')
