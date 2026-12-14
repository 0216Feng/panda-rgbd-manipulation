"""Exercise release orchestration with command fixtures, not real clean builds."""
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest
import yaml

ROOT=Path(__file__).resolve().parents[3]
PACKAGES=['panda_manipulation','panda_manipulation_cpp','panda_gazebo_sensors','panda_gazebo_lifecycle']


@pytest.fixture
def workspace(tmp_path):
    if os.name!='posix' or not Path('/opt/ros/jazzy/setup.bash').is_file():
        pytest.skip('supported ROS2 Jazzy shell required')
    root=tmp_path/'checkout with spaces';(root/'scripts').mkdir(parents=True);(root/'install').mkdir()
    shutil.copy2(ROOT/'scripts/run_release_candidate_validation.sh',root/'scripts/run_release_candidate_validation.sh')
    (root/'install/setup.bash').write_text('# isolated command fixture only\n')
    (root/'scripts/verify_release_records.py').write_text(
        'import os,sys\nfrom pathlib import Path\n'
        'with Path(os.environ["CALL_LOG"]).open("a") as stream:stream.write("verify\\n")\n'
        'sys.exit(9 if os.environ.get("FAIL_STEP")=="verify" else 0)\n')
    bin_dir=tmp_path/'bin';bin_dir.mkdir();command=bin_dir/'colcon'
    command.write_text('#!/usr/bin/python3\nimport json,os,sys\nfrom pathlib import Path\n'
        'with Path(os.environ["CALL_LOG"]).open("a") as stream:stream.write(json.dumps(sys.argv[1:])+"\\n")\n'
        'sys.exit(7 if os.environ.get("FAIL_STEP")==sys.argv[1] else 0)\n')
    command.chmod(0o755)
    env=dict(os.environ,PATH=str(bin_dir)+os.pathsep+os.environ['PATH'],CALL_LOG=str(tmp_path/'calls.log'),
        SKIP_PHYSICAL='1',RELEASE_RUN_ID='unit',RELEASE_OUTPUT_DIR=str(tmp_path/'reports'))
    return root,env


def invoke(root,env):
    return subprocess.run(['bash',str(root/'scripts/run_release_candidate_validation.sh')],cwd=root.parent,
        env=env,capture_output=True,text=True,timeout=30)


def test_release_builds_and_tests_every_package_without_claiming_physics(workspace):
    root,env=workspace;result=invoke(root,env)
    assert result.returncode==0,result.stderr
    calls=Path(env['CALL_LOG']).read_text().splitlines()
    build,test,outcome=[json.loads(row) for row in calls[:3]]
    assert build[0]=='build' and build[build.index('--packages-select')+1:]==PACKAGES
    assert test[0]=='test' and test[test.index('--packages-select')+1:test.index('--event-handlers')]==PACKAGES
    assert outcome==['test-result','--verbose'] and calls[3]=='verify'
    assert 'physical checks skipped' in result.stdout
    assert 'software and physical checks passed' not in result.stdout


@pytest.mark.parametrize('step,expected_calls',(('build',1),('test',2),('test-result',3),('verify',4)))
def test_failure_in_any_software_stage_stops_the_pipeline(workspace,step,expected_calls):
    root,env=workspace;env['FAIL_STEP']=step;result=invoke(root,env)
    assert result.returncode!=0
    assert len(Path(env['CALL_LOG']).read_text().splitlines())==expected_calls
    assert 'checks passed' not in result.stdout


def test_ci_exports_sensor_diagnostics_and_public_evidence_checks():
    workflow=yaml.load((ROOT/'.github/workflows/ros2-ci.yml').read_text(),Loader=yaml.BaseLoader)
    commands='\n'.join(step.get('run','') for step in workflow['jobs']['software']['steps'])
    assert 'python3 scripts/verify_recovered_evidence.py' in commands
    assert 'build/panda_gazebo_sensors/sensor_stop_concurrency.json' in commands
    assert 'build/panda_gazebo_sensors/CMakeCache.txt' in commands
    cmake=(ROOT/'src/panda_gazebo_sensors/CMakeLists.txt').read_text()
    assert 'find_package(gz-sim8 8.11.0 EXACT REQUIRED' in cmake
