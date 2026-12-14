"""Endpoint fixtures are not collision-free robot trajectories or physical passes."""
from copy import deepcopy
from pathlib import Path
import sys
import pytest
from panda_manipulation import object_placement_goal as goal,regression_scene

ROOT=Path(__file__).resolve().parents[3]
WORLD=ROOT/'src/panda_manipulation/worlds/panda_table.sdf'
MOUNT=ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro'
sys.path.insert(0,str(ROOT/'scripts'))
import run_mtc_gazebo_smoke as native
import run_gazebo_physics_benchmark as physics


@pytest.mark.parametrize('xy',(None,[],[.5],[True,0],['.5',0],[float('nan'),0],[float('inf'),0],[.5,0,.04]))
def test_malformed_xy_fails_closed(xy):
    with pytest.raises(ValueError):goal.center(xy)


def test_legacy_launch_has_no_override():
    assert goal.launch_arguments(None)==[]
    command=native.launch_command(Path('/unit'))
    assert not any(x.startswith(('place_x:=','place_y:=')) for x in command)


def test_goal_arguments_reach_native_existing_launch_and_validator():
    command=native.launch_command(Path('/unit'),placement_goal_xy=[.5,-.3])
    assert command.count('place_x:=0.5')==1 and command.count('place_y:=-0.29999999999999999')==1
    source=(ROOT/'src/panda_manipulation/launch/mtc_gazebo_execution.launch.py').read_text()
    assert "'place_x': ParameterValue(LaunchConfiguration('place_x')" in source
    assert "'place_x': LaunchConfiguration('place_x')" in source


def test_python_actual_launch_receives_one_goal_without_starting_process(tmp_path,monkeypatch):
    class ObservedCommand(Exception):pass
    commands=[]
    def launch(command,**kwargs):
        commands.append(command)
        raise ObservedCommand()
    monkeypatch.setattr(physics,'stop_gazebo_world',lambda *a:None)
    monkeypatch.setattr(physics.subprocess,'Popen',launch)
    with pytest.raises(ObservedCommand):
        physics.run_trial(1,60.,tmp_path,world_path=WORLD,perception_mode='rgbd',
            grasp_candidate_policy='shared_palm_v1',gripper_command_policy='shared_hand_goals_v1',
            task_geometry_policy='shared_nominal_geometry_v1',placement_goal_xy=[.5,-.3],
            payload_contact_policy='shared_payload_contacts_v1',loaded_path_precheck=True,
            gripper_execution_policy='shared_hand_execution_v1',require_clean_shutdown=True,observe_home_feedback=True)
    assert len(commands)==1
    command=commands[0]
    assert [v for v in command if v.startswith(('place_x:=','place_y:='))]==goal.launch_arguments([.5,-.3])


@pytest.mark.parametrize('family',('fixed','random','obstacle'))
def test_explicit_endpoint_against_all_declared_worlds(tmp_path,family):
    for case in regression_scene.scenes(family):
        world,_=regression_scene.prepare_world(WORLD.read_bytes(),case['scene_id'])
        path=tmp_path/(case['scene_id']+'.sdf');path.write_bytes(world)
        admitted=goal.admit(path,MOUNT,[.5,-.3])
        assert admitted['object_center']==[.5,-.3,.041] and admitted['endpoint_admitted']
        assert admitted['robot_clearance_verified'] is admitted['path_verified'] is False


def test_original_barrier_goal_is_rejected_before_any_launch(tmp_path,monkeypatch):
    monkeypatch.setattr(native.subprocess,'Popen',lambda *a,**kw:pytest.fail('unexpected motion'))
    world,_=regression_scene.prepare_world(WORLD.read_bytes(),'obstacle.center_tall_barrier.01')
    path=tmp_path/'world.sdf';path.write_bytes(world)
    with pytest.raises(ValueError,match='obstacle_block'):goal.admit(path,MOUNT,[.45,-.08])


@pytest.mark.parametrize('xy',([.1,0],[.5,.55],[.37,-.24],[float('nan'),0]))
def test_outside_table_auxiliary_obstacle_and_nonfinite_goals_refused(xy):
    with pytest.raises(ValueError):goal.admit(WORLD,MOUNT,xy)


@pytest.mark.parametrize('backend',('native','python'))
@pytest.mark.parametrize('damage',('none','runtime','physical','missing','physical_shape'))
def test_goal_and_physical_error_are_independently_bound(backend,damage):
    record=goal.admit(WORLD,MOUNT,[.5,-.3]);xyz=deepcopy(record['object_center'])
    task={'place_goal_base_m':xyz} if backend=='native' else {'shared_grasp_contract':{'place_center':{'position':dict(zip('xyz',xyz))}}}
    physical={'final_pose':[.501,-.3,.76],'place_error_m':.001} if backend=='native' else {'final_x':.501,'final_y':-.3,'final_z':.76,'place_error_m':.001}
    if damage=='runtime':
        if backend=='native':task['place_goal_base_m'][0]+=.1
        else:task['shared_grasp_contract']['place_center']['position']['x']+=.1
    elif damage=='physical':physical['place_error_m']=.1
    elif damage=='physical_shape':
        if backend=='native':physical['final_pose']=[]
        else:physical.pop('final_x')
    elif damage=='missing':task={}
    assert bool(goal.readback_errors(backend,record,task,physical)) is (damage!='none')
