from copy import deepcopy
import ast
from pathlib import Path
import json
import pytest
from panda_manipulation import shared_arm_timing as timing


def config():
    return dict(ompl=dict(response_adapters=[timing.TIME_ADAPTER,timing.VALIDATE_ADAPTER,timing.DISPLAY_ADAPTER],
        totg=dict(path_tolerance=.1),planner_configs=dict(RRTConnect=dict(range=.2))),other=dict(untouched=True))


def test_config_adds_validation_on_both_sides_without_mutating_other_parameters():
    value=config();before=deepcopy(value);result=timing.strict_ompl_response_parameters(value)
    assert value==before and result['other']==before['other']
    assert result['ompl']['planner_configs']==before['ompl']['planner_configs']
    assert result['ompl']['response_adapters']==[timing.VALIDATE_ADAPTER,timing.TIME_ADAPTER,timing.VALIDATE_ADAPTER,timing.DISPLAY_ADAPTER]
    assert result['ompl']['totg']==dict(path_tolerance=.00001,resample_dt=.02,min_angle_change=.000001)
    assert timing.strict_ompl_response_parameters(result)==result
    assert result['ompl']['panda_arm']['longest_valid_segment_fraction']==.0001


@pytest.mark.parametrize('fraction',[True,0.,-.1,float('nan'),float('inf'),2.,'0.001'])
def test_edge_fraction_must_be_finite_positive_numeric(fraction):
    value=config();value['ompl']['panda_arm']=dict(longest_valid_segment_fraction=fraction)
    with pytest.raises(ValueError):timing.strict_ompl_response_parameters(value)


def test_existing_stricter_edge_fraction_is_not_loosened():
    value=config();value['ompl']['panda_arm']=dict(longest_valid_segment_fraction=.00001)
    assert timing.strict_ompl_response_parameters(value)['ompl']['panda_arm']['longest_valid_segment_fraction']==.00001


@pytest.mark.parametrize('name',['mtc_plan_smoke.launch.py','moveit_gazebo.launch.py'])
def test_both_launches_use_shared_configuration_without_a_later_coarse_override(name):
    tree=ast.parse((Path(__file__).resolve().parents[1]/'launch'/name).read_text())
    assignments=[node for node in ast.walk(tree) if isinstance(node,ast.Assign)]
    calls=[node for node in assignments if any(isinstance(t,ast.Name) and t.id=='moveit_parameters' for t in node.targets)
        and isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Name)
        and node.value.func.id=='strict_ompl_response_parameters']
    assert len(calls)==1
    assert not any('longest_valid_segment_fraction' in ast.unparse(target) for node in assignments for target in node.targets)


def test_prediction_monitor_output_is_private_to_the_prediction_node():
    path=Path(__file__).resolve().parents[1]/'launch/moveit_gazebo.launch.py'
    tree=ast.parse(path.read_text())
    nodes={}
    for call in ast.walk(tree):
        if isinstance(call,ast.Call) and isinstance(call.func,ast.Name) and call.func.id=='Node':
            options={kw.arg:kw.value for kw in call.keywords}
            name=options.get('name')
            if isinstance(name,ast.Constant):
                nodes[name.value]=options
    authoritative='/monitored_planning_scene'
    private='/payload_prediction_server/monitored_planning_scene'
    assert ast.literal_eval(nodes['payload_prediction_server']['remappings'])==[(authoritative,private)]
    for name in ('move_group','trajectory_clearance_server'):
        rules=nodes[name].get('remappings')
        assert rules is None or all(authoritative not in pair for pair in ast.literal_eval(rules))


@pytest.mark.parametrize('adapters',[[timing.TIME_ADAPTER],['unknown'],[timing.TIME_ADAPTER]*2+[timing.VALIDATE_ADAPTER],
    timing.TIME_ADAPTER,[True,timing.TIME_ADAPTER,timing.VALIDATE_ADAPTER]])
def test_unknown_or_incomplete_adapter_configuration_fails_closed(adapters):
    value=config();value['ompl']['response_adapters']=adapters
    with pytest.raises(ValueError):timing.strict_ompl_response_parameters(value)


def record():
    return dict(policy=timing.RESPONSE_POLICY,path_tolerance=.00001,resample_dt=.02,min_angle_change=.000001,
        pre_validation=True,post_validation=True,display=True,
        longest_valid_segment_fraction=.0001,planner_manager_group_fraction=.0001)


def line(value):return '[payload_prediction_server] PANDA_OMPL_RESPONSE_TIMING '+json.dumps(value)


def test_actual_configuration_record_is_not_trajectory_execution_evidence():
    result=timing.ompl_response_timing_readback(line(record()))
    assert result['verified'] and result['configuration_only'] and not result['errors']


def test_native_and_private_configuration_records_cannot_substitute_for_each_other():
    private=line(record())
    native='[mtc_plan_smoke] PANDA_NATIVE_MTC_OMPL_RESPONSE_TIMING '+json.dumps(record())
    assert not timing.ompl_response_timing_readback(private,native=True)['verified']
    assert not timing.ompl_response_timing_readback(native)['verified']
    assert timing.ompl_response_timing_readback(private+'\n'+native,native=True)['verified']
    assert not timing.ompl_response_timing_readback(native+'\n'+native,native=True)['verified']


@pytest.mark.parametrize('damage',['missing','duplicate','path','step','angle','pre','post','bool','policy','malformed',
    'coarse_requested','coarse_manager','missing_manager'])
def test_readback_rejects_missing_ambiguous_or_relaxed_configuration(damage):
    value=record()
    if damage=='path':value['path_tolerance']=.1
    elif damage=='step':value['resample_dt']=.1
    elif damage=='angle':value['min_angle_change']=.001
    elif damage=='pre':value['pre_validation']=False
    elif damage=='post':value['post_validation']=False
    elif damage=='bool':value['path_tolerance']=True
    elif damage=='policy':value['policy']='unknown'
    elif damage=='coarse_requested':value['longest_valid_segment_fraction']=.001
    elif damage=='coarse_manager':value['planner_manager_group_fraction']=.001
    elif damage=='missing_manager':value.pop('planner_manager_group_fraction')
    text=line(value)
    if damage=='missing':text='no record'
    elif damage=='duplicate':text+='\n'+text
    elif damage=='malformed':text='PANDA_OMPL_RESPONSE_TIMING {broken'
    assert not timing.ompl_response_timing_readback(text)['verified']
