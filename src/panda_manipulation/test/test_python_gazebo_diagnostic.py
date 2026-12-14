import importlib.util
from pathlib import Path
import sys
import pytest
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import run_gazebo_physics_benchmark as physics


def test_debug_prefix_is_exact_server_only_and_default_command_is_unchanged(monkeypatch):
    monkeypatch.setattr(physics.shutil,'which',lambda name:'/usr/bin/gdb')
    base=['ros2','launch','panda_manipulation','gazebo_pick.launch.py','gui:=false']
    assert physics.gazebo_diagnostic_command(base,False)==base
    result=physics.gazebo_diagnostic_command(base,True)
    assert result[:3]==['ros2','launch','--launch-prefix']
    assert '--return-child-result' in result[3] and 'gazebo_shutdown.gdb' in result[3]
    assert result[4:6]==['--launch-prefix-filter','^gzserver$'] and result[6:]==base[2:]
    assert base==['ros2','launch','panda_manipulation','gazebo_pick.launch.py','gui:=false']


@pytest.mark.parametrize('mode',['missing_gdb','not_launch','not_strict','gui'])
def test_unscoped_or_unavailable_debugger_cannot_start_world(monkeypatch,tmp_path,mode):
    monkeypatch.setattr(physics.shutil,'which',lambda name:None if mode=='missing_gdb' else '/usr/bin/gdb')
    with pytest.raises(ValueError):
        if mode=='missing_gdb':physics.gazebo_diagnostic_command(['ros2','launch','pkg','file'],True)
        elif mode=='not_launch':physics.gazebo_diagnostic_command(['bash','anything'],True)
        else:physics.run_trial(1,240.,tmp_path,debug_gazebo=True,require_clean_shutdown=mode!='not_strict',show_gazebo_gui=mode=='gui')


def test_python_runner_binds_debugger_script_binary_and_nonformal_scope():
    source=(ROOT/'scripts/run_shared_hand_python_smoke.py').read_text()
    assert "parser.add_argument('--debug-gazebo'" in source
    for field in ('debugger_script_sha256','debugger_observer_interference','debugger_identity','debuggee_sha256'):
        assert field in source
    assert 'not formal reliability or matched control' in source
