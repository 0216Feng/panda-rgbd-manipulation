"""Exception-routing unit fixtures, not sensor observations or physical trials."""
import errno
import json
import os
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS
import pytest

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import capture_controlled_rgbd_snapshot as collector


@pytest.mark.parametrize('error',[OSError(errno.ENODATA,'No data available','/fixture/launch.log'),
                                 ValueError('invalid source'),KeyError('missing'),RuntimeError('callback failed')])
def test_exception_record_keeps_original_type_message_errno_path_and_stack_without_retry(error):
    try:
        raise error
    except type(error) as caught:
        value=collector.acquisition_exception_record(caught,'unit_operation',1.25)
    assert value['policy']==collector.EXCEPTION_POLICY and value['operation']=='unit_operation'
    assert value['message']==str(error) and value['errno']==getattr(error,'errno',None)
    assert value['filename']==getattr(error,'filename',None)
    assert value['exception_type']=='builtins.'+type(error).__name__
    assert 'raise error' in value['traceback'] and str(error) in value['traceback']
    assert value['elapsed_s']==1.25 and value['retries_added']==0
    json.dumps(value,allow_nan=False)


def test_chained_exception_keeps_original_cause_and_does_not_claim_uncovered_operations():
    try:
        try:raise OSError(errno.ENODATA,'underlying read','/fixture/file')
        except OSError as cause:raise RuntimeError('outer callback') from cause
    except RuntimeError as error:
        value=collector.acquisition_exception_record(error,'spin_once',.5)
    assert 'underlying read' in value['traceback'] and 'outer callback' in value['traceback']
    assert 'not setup/shutdown/result-write coverage' in value['scope']


def test_bounded_real_probe_never_replaces_qualification_or_physical_samples():
    protocol=json.loads((ROOT/'docs/protocols/source_exception_probe_v1.json').read_text())
    assert protocol['planned']==len(protocol['cases'])==6 and protocol['acquisition_timeout_s']==120
    assert protocol['collector_policy']==collector.EXCEPTION_POLICY and protocol['retries_added']==0
    assert protocol['qualification_input_allowed'] is protocol['replacement_observations_allowed'] is False
    assert protocol['physical_tasks']==protocol['formal_random_cohort_dispatched']==0
    assert protocol['original_error_root_cause_or_repair_awarded_by_successes'] is False
    assert [value['scene_id'] for value in protocol['cases']]==[
        'random.negative_y.01','random.center_y.01','random.positive_y.01']*2
    assert len({value['case_id'] for value in protocol['cases']})==6


def module(name,**values):
    value=ModuleType(name);value.__dict__.update(values);return value


@pytest.mark.parametrize('fault,operation',[
    ('none',None),('spin','spin_once'),('log','read_startup_log'),('publishers','query_pose_publishers'),
    ('snapshot_write','write_snapshot'),('sdk','read_owned_sdk_sensor'),('sdk_write','write_owned_sdk_sensor'),
    ('validation','validate_snapshot'),('validation_then_sdk','read_owned_sdk_sensor'),('runtime_change',None),('planned_binding',None),
    ('planned_fixed_binding',None),('planned_obstacle_binding',None),('planned_goal_binding',None),('planned_refresh_binding',None),('archive_write',None)])
def test_collector_fault_is_retained_once_even_when_sdk_and_cleanup_are_healthy(tmp_path,monkeypatch,fault,operation):
    root=tmp_path/'repo';out=root/'artifacts/runs/fixture'
    for name in ('capture_controlled_rgbd_snapshot.py','run_mtc_gazebo_smoke.py','run_mtc_plan_smoke.py','check_ros_graph_smoke.py'):
        path=root/'scripts'/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text('# unit fixture\n')
    monkeypatch.setattr(collector,'ROOT',root)
    for name in ('ROS_DOMAIN_ID','GZ_PARTITION'):
        monkeypatch.setenv(name,os.environ.get(name,''))
    args=['collector','--output-dir',str(out)]
    planned=None
    if fault.startswith('planned_'):
        from panda_manipulation import random_regression,prospective_scene_regression,goal_scene_regression,native_refresh_diagnostic
        if fault=='planned_binding':
            acquisition_protocol=random_regression
            planned=acquisition_protocol.plan('b'*40,'qualification','e'*32)
        elif fault=='planned_refresh_binding':
            acquisition_protocol=native_refresh_diagnostic
            planned=acquisition_protocol.plan('b'*40,'e'*32)
        else:
            acquisition_protocol=goal_scene_regression if fault=='planned_goal_binding' else prospective_scene_regression
            family='fixed' if fault=='planned_fixed_binding' else 'obstacle'
            planned=acquisition_protocol.plan('b'*40,family,'qualification','e'*32)
        scene_id=planned['body']['sources'][0]['scene_id']
        plan_path=root/'plan.json';plan_path.write_text(json.dumps(planned))
        args+=['--regression-scene',scene_id,'--sensor-implementation','serialized',
               '--sensor-binding','absolute_sdf','--acquisition-plan-file',str(plan_path)]
    monkeypatch.setattr(sys,'argv',args)
    monkeypatch.setattr(collector.subprocess,'check_output',lambda command,**kwargs:'b'*40+'\n' if 'rev-parse' in command else '')
    monkeypatch.setattr(collector.physics,'benchmark_source_manifest',lambda:dict(files={}))
    selection=dict(implementation='stock',library_path='/unit/sensor',sha256='a'*64)
    runtime=dict(selected_sensor=selection,sdk_sha256='c'*64)
    monkeypatch.setattr(collector.sensor_runtime,'select_sensor_library',lambda *args:selection)
    monkeypatch.setattr(collector.sensor_runtime,'freeze_sensor_runtime',lambda *args:runtime)
    monkeypatch.setattr(collector.sensor_runtime,'prepare_sensor_world',lambda world,*args:(world,None,'search_path'))
    monkeypatch.setattr(collector.sensor_runtime,'sensor_environment',lambda env,*args:env)
    monkeypatch.setattr(collector.sensor_runtime,'runtime_file_errors',lambda *args:['unit sensor changed'] if fault=='runtime_change' else [])
    calls=dict(launch=0,spin=0,sdk=0,log_read_before_stop=0,stopped=False,cleanup=[])
    callbacks={}

    def publishers(*args):
        if fault=='publishers':raise OSError(errno.ENODATA,'No data available')
        return [NS(node_name='rgbd_target_pose_estimator',node_namespace='/',topic_type='geometry_msgs/msg/PoseStamped',endpoint_gid=b'unit')]

    node=NS(create_subscription=lambda kind,topic,callback,depth:callbacks.update({topic:callback}),
            get_publishers_info_by_topic=publishers,latest_stamp=0)
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=node.latest_stamp))
    node.destroy_node=lambda:calls['cleanup'].append('destroy_node')

    def spin(*args,**kwargs):
        calls['spin']+=1
        if fault=='spin':raise OSError(errno.ENODATA,'No data available')
        stamp=1000000000+calls['spin']*100000000
        node.latest_stamp=stamp
        callbacks['/detected_object_pose'](NS(header=NS(frame_id='panda_link0',stamp=NS(sec=stamp//1000000000,nanosec=stamp%1000000000)),
            pose=NS(position=NS(x=.52,y=0.,z=.04),orientation=NS(x=1.,y=0.,z=0.,w=0.))))
        callbacks['/rgbd_target_detection'](NS(data=json.dumps(dict(state='DETECTED',input_lineage=dict(pose_publication_stamp_ns=stamp)))))

    parameter=module('rclpy.parameter',Parameter=lambda *args,**kwargs:NS())
    rclpy=module('rclpy',init=lambda:None,create_node=lambda *args,**kwargs:node,spin_once=spin,
                  try_shutdown=lambda:calls['cleanup'].append('shutdown'),parameter=parameter)
    geometry=module('geometry_msgs.msg',PoseStamped=type('UnitPoseStamped',(),{}))
    std=module('std_msgs.msg',String=type('UnitString',(),{}))
    for name,value in {'rclpy':rclpy,'rclpy.parameter':parameter,'geometry_msgs':module('geometry_msgs',msg=geometry),
                       'geometry_msgs.msg':geometry,'std_msgs':module('std_msgs',msg=std),'std_msgs.msg':std}.items():
        monkeypatch.setitem(sys.modules,name,value)
    startup='\n'.join(f'[INFO] [spawner-{index}]: process started with pid [{index}]\n'
                      f'[INFO] [spawner-{index}]: process has finished cleanly [pid {index}]' for index in (1,2,3))

    def launch(command,**kwargs):
        calls['launch']+=1
        assert command[:5]==['ros2','launch','--noninteractive','panda_manipulation','capture_controlled_rgbd.launch.py']
        kwargs['stdout'].write(startup);kwargs['stdout'].flush()
        return NS(pid=123,poll=lambda:None)

    monkeypatch.setattr(collector.subprocess,'Popen',launch)
    def stop(*args):
        calls['stopped']=True;calls['cleanup'].append('stop_service')
        return dict(acknowledged=True,clean_exit_observed=True)
    def group(*args):
        calls['cleanup'].append('stop_group')
        return dict(graceful_launch_exit=True,residual_owned_group=False)
    monkeypatch.setattr(collector,'stop_gazebo_service',stop)
    monkeypatch.setattr(collector,'stop_owned_group',group)
    monkeypatch.setattr(collector.graph,'shutdown_report',lambda *args:dict(verified=True))
    def validate(value):
        if fault in ('validation','validation_then_sdk'):raise ValueError('unit original validation failure')
        return value
    # These incomplete messages isolate error routing, never validate visual lineage.
    monkeypatch.setattr(collector,'validate_snapshot',validate)
    def sdk(*args):
        calls['sdk']+=1
        if fault in ('sdk','validation_then_sdk'):raise OSError(errno.ENODATA,'No data available','/unit/maps')
        return dict(unit_fixture_only=True)
    monkeypatch.setattr(collector.sensor_runtime,'read_owned_sdk_sensor',sdk)
    original_read=Path.read_text;original_write=Path.write_text;original_open=Path.open
    def read(path,*args,**kwargs):
        if path.name=='launch.log' and path!=out/'launch.log' and not calls['stopped']:
            calls['log_read_before_stop']+=1
            if fault=='log':raise OSError(errno.ENODATA,'No data available',str(path))
        return original_read(path,*args,**kwargs)
    def write(path,*args,**kwargs):
        if (fault=='snapshot_write' and path==out/'snapshot.json'
                or fault=='sdk_write' and path==out/'owned_sdk_sensor.json'):
            raise OSError(errno.ENODATA,'No data available',str(path))
        return original_write(path,*args,**kwargs)
    monkeypatch.setattr(Path,'read_text',read);monkeypatch.setattr(Path,'write_text',write)
    def open_file(path,*args,**kwargs):
        if fault=='archive_write' and path==out/'launch.log' and args and args[0]=='xb':
            raise OSError(errno.ENOSPC,'unit archive write failed')
        return original_open(path,*args,**kwargs)
    monkeypatch.setattr(Path,'open',open_file)
    code=collector.main()
    result=json.loads(original_read(out/'result.json'))
    config=json.loads(original_read(out/'experiment_config.json'))
    assert calls['launch']==1 and calls['cleanup']==['stop_service','stop_group','destroy_node','shutdown']
    assert config['acquisition_timeout_s']==120 and result['physical_task_trial'] is False
    assert result['strict_shutdown_verified'] is True and result['manipulation_action_commanded'] is False
    assert config['exception_provenance_policy']==result['exception_provenance_policy']==collector.EXCEPTION_POLICY
    assert result['capture_log']['verified'] is (fault!='archive_write') and result['capture_log']['copy_after_close'] is True
    if fault=='none' or fault.startswith('planned_'):
        assert code==0 and result['final_state']=='SUCCESS' and result['acquisition_exceptions']==[]
    elif fault=='runtime_change':
        assert code==1 and result['final_state']=='FAILED' and result['acquisition_exceptions']==[]
        assert 'source runtime: unit sensor changed' in result['errors'] and result['sensor_files_unchanged'] is False
    elif fault=='archive_write':
        assert code==1 and result['final_state']=='FAILED' and result['acquisition_exceptions']==[]
        assert any('capture log storage' in error for error in result['errors'])
        retained=Path(result['capture_log']['hot_log_path']);assert retained.exists()
        retained.unlink();retained.parent.rmdir()
    else:
        assert code==1 and result['final_state']=='FAILED' and result['errors']
        records=result['acquisition_exceptions'];assert records[-1]['operation']==operation
        assert all(record['retries_added']==0 and record['traceback'] for record in records)
        assert len(records)==(2 if fault=='validation_then_sdk' else 1)
        assert records[-1]['errno']==(None if fault=='validation' else errno.ENODATA)
        if fault in ('spin','log','publishers','snapshot_write'):assert calls['sdk']==0
        else:assert calls['sdk']==1
        if fault=='spin':assert calls['spin']==1
        if fault=='log':assert calls['log_read_before_stop']==1
        if fault=='validation_then_sdk':assert records[0]['operation']=='validate_snapshot'
    if planned is not None:
        expected=acquisition_protocol.source_capture_binding(planned,scene_id)
        assert config['acquisition_binding']==result['acquisition_binding']==result['source_snapshot']['body']['acquisition_binding']==expected
        assert result['snapshot_id']==collector.canonical_id(result['source_snapshot']['body'])
    else:
        assert 'acquisition_binding' not in config and 'acquisition_binding' not in result


@pytest.mark.parametrize('bad',(None,[],{},dict(body={}),dict(body=dict(policy='unknown'))))
def test_unsupported_acquisition_policy_never_launches(bad,monkeypatch):
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('unexpected ROS dispatch'))
    with pytest.raises(ValueError):collector.planned_source_binding(bad,'fixed.nominal.01','b'*40)


def test_prospective_acquisition_refuses_changed_source_or_envelope():
    from panda_manipulation import prospective_scene_regression as protocol
    frozen=protocol.plan('b'*40,'fixed','qualification','e'*32)
    with pytest.raises(ValueError,match='current commit'):
        collector.planned_source_binding(frozen,'fixed.nominal.01','c'*40)
    frozen['body']['sources'][0]['target_xy'][0]+=.01
    with pytest.raises(ValueError):collector.planned_source_binding(frozen,'fixed.nominal.01','b'*40)
