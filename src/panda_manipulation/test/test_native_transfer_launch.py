"""Verify nested launch parameters without starting Gazebo or MTC."""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

from panda_manipulation.regression_scene import PACED_055


LAUNCH = Path(__file__).resolve().parents[1]/'launch'
PROFILE = 'native_transfer_wall_fit_profile'
INNER = 'mtc_plan_smoke.launch.py'


def load(filename):
    spec = importlib.util.spec_from_file_location('transfer_launch_test', LAUNCH/filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def declare(module, context):
    desc = module.generate_launch_description()
    for action in desc.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return desc


@pytest.fixture(autouse=True)
def disallow_node_start(monkeypatch):
    monkeypatch.setattr(Node, 'execute', lambda *args: pytest.fail('do not start launch processes in this test'))


def world_with_factors(tmp_path, factors):
    world = tmp_path/'panda.sdf'
    physics = ''.join(f'<physics><real_time_factor>{factor}</real_time_factor></physics>' for factor in factors)
    world.write_text(f'<sdf><world>{physics}</world></sdf>', encoding='ascii')
    return str(world)


def test_paced_request_passes_through_registered_include(tmp_path):
    outer = LaunchContext()
    outer.launch_configurations.update({PROFILE:PACED_055, 'fixed_pad_scene':'fixed.nominal.01',
                                       'world':world_with_factors(tmp_path, ('0.55',))})
    description = declare(load('mtc_gazebo_execution.launch.py'), outer)
    includes = [a for a in description.entities if isinstance(a, IncludeLaunchDescription)]
    for action in includes:
        action.launch_description_source.get_launch_description(outer)
    include, = (a for a in includes if Path(a.launch_description_source.location).name == INNER)

    def resolve(value):
        return perform_substitutions(outer, normalize_to_list_of_substitutions(value))

    inner = load(INNER)
    context = LaunchContext()
    context.launch_configurations.update({resolve(k):resolve(v) for k,v in include.launch_arguments})
    declare(inner, context)
    assert inner.native_transfer_parameters(context) == {PROFILE:PACED_055}


def test_effective_mtc_node_params_include_the_resolved_block(monkeypatch):
    inner = load(INNER)
    context = LaunchContext()
    declare(inner, context)
    node = inner.launch_nodes(context)[-1]
    assert all(PROFILE not in block for block in evaluate_parameters(context, node._Node__parameters))
    monkeypatch.setattr(inner, 'native_transfer_parameters', lambda _: {PROFILE:PACED_055})
    node = inner.launch_nodes(context)[-1]
    resolved = evaluate_parameters(context, node._Node__parameters)
    assert [block[PROFILE] for block in resolved if PROFILE in block] == [PACED_055]


@pytest.mark.parametrize('factors,pad,stop,profile,accepted', [
    (('0.55',), '', 'true', 'none', True),
    (('1.0',), 'fixed.nominal.01', 'false', 'none', True),
    (('0.55',), 'fixed.nominal.01', 'false', 'none', False),
    (('1.0',), 'fixed.nominal.01', 'false', PACED_055, False),
    (('0.55',), '', 'true', PACED_055, False),
    (('0.55','1.0'), 'fixed.nominal.01', 'false', PACED_055, False),
])
def test_native_transfer_requires_explicit_pacing_agreement(tmp_path, factors, pad, stop, profile, accepted):
    inner = load(INNER)
    context = LaunchContext()
    context.launch_configurations.update(dict(task_profile='manipulation', scene_profile='gazebo_world',
        execute_task='true', use_sim_time='true', world=world_with_factors(tmp_path, factors),
        fixed_pad_scene=pad, native_arm_cancel_probe=stop, native_transfer_wall_fit_profile=profile))
    declare(inner, context)
    if accepted:
        assert inner.native_transfer_parameters(context) == {}
    else:
        with pytest.raises(ValueError, match='transfer wall fit|transfer simulation pace'):
            inner.native_transfer_parameters(context)
