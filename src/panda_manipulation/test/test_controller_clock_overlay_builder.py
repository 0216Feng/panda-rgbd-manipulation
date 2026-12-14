"""Build admission/loader/result guards; these do not claim a physical task pass."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest

ROOT=Path(__file__).resolve().parents[3]
spec=importlib.util.spec_from_file_location('clock_builder',ROOT/'scripts/build_controller_clock_overlay.py')
builder=importlib.util.module_from_spec(spec);spec.loader.exec_module(builder)


def xml(tmp_path,*,baseline=False):
    names=('FrozenRosClockCannotReplaceAdvancingSimulationStep','ZeroTimeRetainsRosClockFallback',
           'HardwareStillUsesRosTimeForControllerAndSteadyPeriod','RepeatedInputIsNotArtificiallyAdvanced')
    body=''.join('<testcase name="'+n+'">'+('<failure/>' if baseline and index==0 else '')+'</testcase>'
                 for index,n in enumerate(names))
    path=tmp_path/'clock.xml';path.write_text('<testsuites><testsuite>'+body+'</testsuite></testsuites>')
    return path


@pytest.mark.parametrize('baseline',[True,False])
def test_per_case_outcomes_are_required(tmp_path,baseline):
    path=xml(tmp_path,baseline=baseline)
    assert builder.cases(path,baseline=baseline)['failures']==int(baseline)
    with pytest.raises(ValueError):builder.cases(path,baseline=not baseline)


@pytest.mark.parametrize('damage',['skip','missing','duplicate','error'])
def test_green_or_red_exit_code_alone_cannot_grant_test_evidence(tmp_path,damage):
    path=xml(tmp_path);text=path.read_text()
    if damage=='skip':text=text.replace('</testcase>','<skipped/></testcase>',1)
    elif damage=='missing':text=text.replace('ZeroTimeRetainsRosClockFallback','other')
    elif damage=='duplicate':text=text.replace('ZeroTimeRetainsRosClockFallback','RepeatedInputIsNotArtificiallyAdvanced')
    else:text=text.replace('<testsuites>','<testsuites errors="1">')
    path.write_text(text)
    with pytest.raises(ValueError):builder.cases(path)


@pytest.mark.parametrize('actual',['/opt/ros/jazzy/lib/libcontroller_manager.so','not found','/tmp/private/libcontroller_manager.so'])
def test_loader_must_use_the_declared_binary(actual):
    expected=Path('/tmp/private/libcontroller_manager.so')
    text=' libcontroller_manager.so => '+actual+' (0x123)\n'
    if actual==str(expected):builder.selected_library(text,expected)
    else:
        with pytest.raises(ValueError):builder.selected_library(text,expected)


def test_cli_is_non_mutating_without_explicit_build(tmp_path):
    out=tmp_path/'not-created'
    result=subprocess.run([sys.executable,str(ROOT/'scripts/build_controller_clock_overlay.py'),'--output-dir',str(out)],
        capture_output=True,text=True,check=True)
    value=json.loads(result.stdout)
    assert not value['build_requested'] and not value['would_modify_system'] and not out.exists()
    assert value['upstream_commit']==builder.COMMIT


def test_direct_cmake_gets_ros_prefix_without_mutating_parent_environment():
    original={'PATH':'/untrusted/compiler','CMAKE_PREFIX_PATH':'/opt/ros/jazzy/opt/gz:/opt/ros/jazzy'}
    actual=builder.toolchain_environment(original)
    assert actual['CMAKE_PREFIX_PATH']=='/opt/ros/jazzy:/opt/ros/jazzy/opt/gz'
    assert actual['PATH'].startswith('/usr/local/sbin:') and '/untrusted' not in actual['PATH']
    assert original['PATH']=='/untrusted/compiler'
