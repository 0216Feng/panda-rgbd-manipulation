import pytest
from importlib.util import module_from_spec,spec_from_file_location
from pathlib import Path
from diagnostics.run_render_adapter_probe import camera_rates,renderer
from diagnostics.run_negative_contact_clock_witness import common_horizon
from run_gazebo_physics_benchmark import gazebo_worker_command


def test_actual_device_must_be_present_and_unambiguous():
    mesa='15:45:54: GL_RENDERER = llvmpipe (LLVM 20.1.2, 256 bits)\n'
    assert renderer(mesa)=='llvmpipe (LLVM 20.1.2, 256 bits)'
    with pytest.raises(ValueError):renderer('Launch requested NVIDIA')
    with pytest.raises(ValueError):renderer(mesa+'15:45:55: GL_RENDERER = D3D12 (NVIDIA)\n')


def test_only_positive_measured_frequency_counts():
    assert camera_rates('average rate: 13.7309\nmin: 0.065s\naverage rate: 9.16467\n')==[13.7309,9.16467]
    assert not camera_rates('subscribed\naverage rate: 0\n')


def test_worker_override_applies_to_only_the_gazebo_server():
    command=['ros2','launch','panda_manipulation','gazebo_pick.launch.py','gui:=false']
    new=gazebo_worker_command(command,'llvmpipe_workers_8')
    assert new==command+['sdk_render_worker_profile:=llvmpipe_workers_8']
    assert gazebo_worker_command(command,'stock')==command
    with pytest.raises(ValueError):
        gazebo_worker_command(new,'llvmpipe_workers_8')


def test_common_exposure_does_not_credit_a_shorter_run_for_omitting_time():
    def stream(start,end,delay):
        return {s*10**9:(s,s*delay,s*delay) for s in range(start,end+1)}
    result=common_horizon([stream(1,17,60_000_000),stream(2,19,1_000_000)])
    assert result['begin_sim_ns']==10**10 and result['end_sim_ns']==17*10**9
    assert [c['intervals'] for c in result['profiles']]==[7,7]
    assert [c['over_50ms'] for c in result['profiles']]==[7,0]


def test_launch_scopes_environment_without_renaming_native_sdk():
    pytest.importorskip('launch')
    from launch import LaunchContext
    from launch.actions import GroupAction,IncludeLaunchDescription,SetEnvironmentVariable
    path=Path(__file__).resolve().parents[1]/'launch/gazebo_control.launch.py'
    spec=spec_from_file_location('render_worker_launch_test',path)
    module=module_from_spec(spec)
    spec.loader.exec_module(module)
    ctx=LaunchContext()
    ctx.launch_configurations.update(gui='false',gazebo_server_backend='native',world='/tmp/world.sdf',
                                     sdk_render_worker_profile='stock')
    [stock]=module.native_server(ctx)
    assert isinstance(stock,IncludeLaunchDescription)
    ctx.launch_configurations['sdk_render_worker_profile']='llvmpipe_workers_8'
    [group]=module.native_server(ctx)
    assert isinstance(group,GroupAction)
    assert any(isinstance(action,SetEnvironmentVariable) for action in group.get_sub_entities())
    assert any(isinstance(action,IncludeLaunchDescription) for action in group.get_sub_entities())
    ctx.launch_configurations['gui']='true'
    with pytest.raises(ValueError):module.native_server(ctx)
