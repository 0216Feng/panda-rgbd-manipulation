"""Receipt-time physics diagnostics are not camera poses or task controllers."""
from copy import deepcopy
import importlib.util
import ast
import json
from pathlib import Path

import pytest

from panda_manipulation.physical_pose_trace import PhysicalPoseTrace, trace_errors, tilt_timeline
from panda_manipulation.gazebo_pick_validator import upright_tilt_degrees


def trace():
    value=PhysicalPoseTrace()
    value.observe((.52,0.,.76),(0.,0.,0.,1.),100,100000000,1000000000)
    value.observe((.52,0.,.86),(0.,0.,0.,1.),200,200000000,1100000000)
    return value


def test_real_json_trace_retains_original_pose_and_receipt_clocks():
    value=trace().as_dict()
    received=json.loads(json.dumps(value,allow_nan=False))
    assert not trace_errors(received)
    assert received['samples'][1]['position']==[.52,0.,.86]
    assert received['receipt_timestamps_are_acquisition_stamps'] is False
    assert received['used_for_perception_or_control'] is False


@pytest.mark.parametrize('damage',['invalid','capacity','ordering','missing','nan','zero_quaternion','header','motion'])
def test_incomplete_or_mislabelled_trace_is_rejected(damage):
    value=trace().as_dict()
    if damage=='invalid': value['invalid_samples']=1
    elif damage=='capacity': value['capacity_drops']=1
    elif damage=='ordering': value['samples'][1]['receipt_steady_ns']=1
    elif damage=='missing': value['samples'].pop()
    elif damage=='nan': value['samples'][0]['position'][0]=float('nan')
    elif damage=='zero_quaternion': value['samples'][0]['quaternion']=[0.,0.,0.,0.]
    elif damage=='header': value['receipt_timestamps_are_acquisition_stamps']=True
    elif damage=='motion': value['execution_modified']=True
    assert trace_errors(value)


def test_trace_capacity_and_decimation_are_explicit_and_bounded():
    value=PhysicalPoseTrace(maximum_samples=2,minimum_interval_ns=10)
    for t in (1,2,11,21): value.observe((0.,0.,1.),(0.,0.,0.,1.),t,t,t)
    result=value.as_dict()
    assert result['received_samples']==4 and result['retained_samples']==2
    assert result['capacity_drops']==1 and trace_errors(result)


@pytest.mark.parametrize('quaternion',[(float('nan'),0.,0.,1.),(float('inf'),0.,0.,1.),(1e308,0.,0.,1.),(0.,0.,0.,0.)])
def test_invalid_orientation_cannot_be_reported_upright(quaternion):
    assert upright_tilt_degrees(quaternion)==180.


@pytest.mark.parametrize('policy',['none','shared_start_scene_admission_v1'])
def test_native_model_configuration_preserves_legacy_or_matches_active_model_bytes(policy):
    from ament_index_python.packages import get_package_share_directory
    from moveit_configs_utils import MoveItConfigsBuilder
    root=Path(__file__).resolve().parents[3]
    path=root/'src/panda_manipulation/launch/mtc_plan_smoke.launch.py'
    spec=importlib.util.spec_from_file_location('admission_model_launch_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    xacro=str(Path(get_package_share_directory('panda_manipulation'))/'urdf/panda_gz.urdf.xacro')
    actual=module.planning_model_config(xacro,policy)
    if policy=='none':
        expected=(MoveItConfigsBuilder('moveit_resources_panda').robot_description(file_path=xacro)
                  .robot_description_semantic(file_path='config/panda.srdf').planning_pipelines(pipelines=['ompl'])
                  .to_moveit_configs())
    else:
        expected=(MoveItConfigsBuilder('panda',package_name='moveit_resources_panda_moveit_config')
                  .robot_description(file_path=xacro).to_moveit_configs())
    assert actual.robot_description==expected.robot_description
    assert actual.robot_description_semantic==expected.robot_description_semantic


def test_tilt_diagnostic_uses_receipt_time_and_does_not_regrade_capture():
    value=trace().as_dict()
    value['samples'][1]['quaternion']=[2**-.5,0.,0.,2**-.5]
    before=deepcopy(value)
    log='[INFO] [1.050000000] [gazebo_pick_pipeline]: Executing cartesian_retreat.\n'
    report=tilt_timeline(value,log)
    assert value==before
    assert report['first_over_limit']['preceding_related_log']['text']=='Executing cartesian_retreat.'
    assert report['first_over_limit']['receipt_log_gap_s']==pytest.approx(.05)
    assert report['maximum_tilt_deg']==pytest.approx(90.)
    assert report['historical_verdicts_modified'] is False


def test_missing_stage_log_is_not_fabricated():
    value=trace().as_dict()
    value['samples'][1]['quaternion']=[1.,0.,0.,0.]
    report=tilt_timeline(value,'')
    assert report['first_over_limit']['preceding_related_log'] is None


def test_upright_diagnostic_has_no_false_crossing():
    assert tilt_timeline(trace().as_dict(),'')['first_over_limit'] is None


@pytest.mark.parametrize('failure',[None,'trace','spin'])
def test_trace_shutdown_always_destroys_node_and_context(failure):
    from types import SimpleNamespace
    root=Path(__file__).resolve().parents[3]
    tree=ast.parse((root/'src/panda_manipulation/panda_manipulation/gazebo_pick_validator.py').read_text())
    main=next(node for node in tree.body if isinstance(node,ast.FunctionDef) and node.name=='main')
    block=next(node for node in main.body if isinstance(node,ast.Try))
    events=[]
    def spin(_):
        events.append('spin')
        if failure=='spin': raise RuntimeError('spin failure')
    def write():
        events.append('trace')
        if failure=='trace': raise RuntimeError('trace failure')
    scope=dict(node=SimpleNamespace(physical_trace=True,write_physical_trace=write,
                   destroy_node=lambda:events.append('destroy')),
               rclpy=SimpleNamespace(spin=spin,try_shutdown=lambda:events.append('shutdown')),
               ExternalShutdownException=type('ExternalShutdownException',(Exception,),{}))
    code=compile(ast.Module(body=[block],type_ignores=[]),'<trace-shutdown>','exec')
    if failure:
        with pytest.raises(RuntimeError,match='failure'): exec(code,scope)
    else: exec(code,scope)
    assert events==['spin','trace','destroy','shutdown']
