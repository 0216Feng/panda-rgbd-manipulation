"""Check the lift profile passed from launch to the Python pipeline."""

import ast
import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import evaluate_parameters, normalize_parameters


LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'gazebo_pick.launch.py'
PROFILE = 'fixed_lift_time_profile'


@pytest.mark.parametrize('override, expected', [
    (None, 'off'), ('off', 'off'), ('reference', 'reference'), ('stretch_6_5', 'stretch_6_5'),
])
def test_fixed_lift_profile_reaches_pipeline_as_string(override, expected):
    spec = importlib.util.spec_from_file_location('fixed_lift_launch_test', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    declaration, = (action for action in module.generate_launch_description().entities
                    if isinstance(action, DeclareLaunchArgument) and action.name == PROFILE)
    context = LaunchContext()
    if override is not None:
        context.launch_configurations[PROFILE] = override
    declaration.execute(context)

    pipeline, = (node for node in ast.walk(ast.parse(LAUNCH.read_text(encoding='utf-8')))
                 if isinstance(node, ast.Call) and any(
                     kw.arg == 'executable' and isinstance(kw.value, ast.Constant)
                     and kw.value.value == 'pick_plan_pipeline' for kw in node.keywords))
    parameters = next(kw.value for kw in pipeline.keywords if kw.arg == 'parameters')
    override_expr, = (value for key, value in zip(parameters.elts[0].keys, parameters.elts[0].values)
                      if isinstance(key, ast.Constant) and key.value == PROFILE)
    substitution = eval(compile(ast.Expression(override_expr), str(LAUNCH), 'eval'), {
        'LaunchConfiguration': LaunchConfiguration, 'ParameterValue': ParameterValue,
    })
    resolved, = evaluate_parameters(context, normalize_parameters([{PROFILE: substitution}]))
    assert resolved[PROFILE] == expected
