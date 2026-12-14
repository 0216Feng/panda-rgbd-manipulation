#!/usr/bin/env python3
"""Build an opt-in, source-pinned simulation clock diagnostic, never /opt/ros."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.resumable_experiment import atomic,read

POLICY='private_cm_4_44_supplied_sim_time_v1'
UPSTREAM='https://github.com/ros-controls/ros2_control.git'
COMMIT='6b7fbfd6754eaab00465c6f189133367d7712bdc'
PATCHES=[ROOT/'patches'/name for name in ('controller-manager-4.44-clock-test.patch','controller-manager-4.44-clock.patch')]
TEST=ROOT/'src/panda_manipulation_cpp/test/controller_clock_overlay.cpp'
PACKAGES=('controller_manager','controller_interface','hardware_interface','controller_manager_msgs','ros2_control_test_assets')

def digest(path):return sha256(Path(path).read_bytes()).hexdigest()

def toolchain_environment(environment):
    result=dict(environment)
    result['PATH']='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin'
    # Direct CMake does not receive colcon's AMENT-to-CMake prefix propagation.
    prefixes=['/opt/ros/jazzy',*result.get('CMAKE_PREFIX_PATH','').split(':')]
    result['CMAKE_PREFIX_PATH']=':'.join(dict.fromkeys(p for p in prefixes if p))
    return result

def cases(path,*,baseline=False):
    tree=ET.parse(path).getroot();rows=tree.findall('.//testcase')
    expected={'FrozenRosClockCannotReplaceAdvancingSimulationStep','ZeroTimeRetainsRosClockFallback',
              'HardwareStillUsesRosTimeForControllerAndSteadyPeriod','RepeatedInputIsNotArtificiallyAdvanced'}
    if len(rows)!=4 or {r.get('name') for r in rows}!=expected:raise ValueError('clock test inventory differs')
    if any(int(tree.get(k,'0')) for k in ('errors','disabled')):raise ValueError('clock test run incomplete')
    failed={r.get('name') for r in rows if r.findall('failure')}
    if any(r.findall('skipped') or r.findall('error') for r in rows):raise ValueError('clock tests skipped or errored')
    if failed!=({'FrozenRosClockCannotReplaceAdvancingSimulationStep'} if baseline else set()):
        raise ValueError('clock test outcome differs from declared mechanism')
    return dict(tests=4,failures=len(failed),failed=sorted(failed))

def selected_library(text,expected):
    lines=[line for line in text.splitlines() if line.strip().startswith('libcontroller_manager.so => ')]
    if len(lines)!=1 or lines[0].split('=>',1)[1].strip().split(' (',1)[0]!=str(expected):
        raise ValueError('loader did not select the declared controller-manager library')

def build(output,repository):
    if sys.platform!='linux' or os.environ.get('ROS_DISTRO')!='jazzy':raise ValueError('source ROS Jazzy in Linux/WSL first')
    out=Path(output).resolve()
    allowed=(ROOT/'artifacts/runs').resolve()
    if not out.is_relative_to(allowed) or out==allowed or out.exists():
        raise ValueError('use a new directory strictly inside artifacts/runs; closed runs are never overwritten')
    versions={name:ET.parse(Path('/opt/ros/jazzy/share')/name/'package.xml').getroot().findtext('version') for name in PACKAGES}
    if any(v!='4.44.0' for v in versions.values()):raise ValueError('controller-manager ABI dependencies must be 4.44.0')
    project_git=['git','-c','safe.directory='+str(ROOT),'-c','core.autocrlf=false','-c','core.safecrlf=false','-C',str(ROOT)]
    project_commit=subprocess.check_output(project_git+['rev-parse','HEAD'],text=True).strip()
    if subprocess.check_output(project_git+['status','--porcelain'],text=True).strip():
        raise ValueError('commit project changes before a source-bound overlay build')
    system=Path('/opt/ros/jazzy/lib/libcontroller_manager.so');system_sha=digest(system)
    inputs={str(p.relative_to(ROOT)):digest(p) for p in [*PATCHES,TEST,Path(__file__)]}
    atomic(out/'plan.json',dict(policy=POLICY,upstream=UPSTREAM,commit=COMMIT,fetch_repository=repository,
        dependencies=versions,inputs=inputs,project_source_commit=project_commit,
        system_library_sha256=system_sha,qualification=False))
    env=toolchain_environment(os.environ)
    def run(stage,command,environment=env,expected=0,timeout=600):
        with (out/(stage+'.log')).open('x') as log:
            process=subprocess.Popen(command,env=environment,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                process.wait(timeout=timeout)
            except BaseException:
                try:os.killpg(process.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                process.wait()
                atomic(out/(stage+'.json'),dict(command=command,interrupted=True,return_code=process.returncode))
                raise
            result=process
        atomic(out/(stage+'.json'),dict(command=command,return_code=result.returncode,expected_return_code=expected))
        if result.returncode!=expected:raise ValueError(stage+' failed; inspect retained log')
    try:
        source=out/'source'
        run('clone',['git','clone','--depth','1','--branch','4.44.0',repository,str(source)])
        git=['git','-c','safe.directory='+str(source),'-C',str(source)]
        actual=subprocess.check_output(git+['rev-parse','HEAD'],text=True).strip()
        if actual!=COMMIT:raise ValueError('upstream source commit differs')
        run('test_patch_check',git+['apply','--check',str(PATCHES[0])])
        run('test_patch',git+['apply',str(PATCHES[0])])
        results={}
        for variant in ('baseline','fixed'):
            if variant=='fixed':
                run('clock_patch_check',git+['apply','--check',str(PATCHES[1])])
                run('clock_patch',git+['apply',str(PATCHES[1])])
            target=out/(variant+'_build')
            run(variant+'_configure',['cmake','-S',str(source/'controller_manager'),'-B',str(target),
                '-DBUILD_TESTING=ON','-DCMAKE_BUILD_TYPE=Release','-DPANDA_CLOCK_REGRESSION_SOURCE='+str(TEST)])
            run(variant+'_build',['cmake','--build',str(target),'--target','test_panda_controller_clock','-j2'])
            local=dict(env,LD_LIBRARY_PATH=str(target)+':'+env.get('LD_LIBRARY_PATH',''))
            run(variant+'_loader',['ldd',str(target/'test_panda_controller_clock')],local)
            selected_library((out/(variant+'_loader.log')).read_text(),target/'libcontroller_manager.so')
            xml=out/(variant+'.xml')
            run(variant+'_test',[str(target/'test_panda_controller_clock'),'--gtest_output=xml:'+str(xml)],local,
                expected=1 if variant=='baseline' else 0,timeout=60)
            results[variant]=cases(xml,baseline=variant=='baseline')
        if digest(system)!=system_sha:raise ValueError('system library changed during diagnostic')
        if inputs!={str(p.relative_to(ROOT)):digest(p) for p in [*PATCHES,TEST,Path(__file__)]}:
            raise ValueError('builder inputs changed during execution')
        library=out/'fixed_build/libcontroller_manager.so'
        profile=dict(policy=POLICY,upstream=UPSTREAM,upstream_commit=COMMIT,dependencies=versions,
            project_source_commit=project_commit,
            inputs=inputs,library=str(library),sha256=digest(library),system_library_sha256=system_sha,
            tests=results,test_xml_sha256={v:digest(out/(v+'.xml')) for v in results},
            source_sha256=digest(source/'controller_manager/src/controller_manager.cpp'),
            system_install_modified=False,consumer_ordering_guard_disabled=False,qualification=False)
        atomic(out/'profile.json',profile)
        atomic(out/'result.json',dict(final_state='SUCCESS',profile='profile.json',physical_execution_verified=False))
        print('Verified optional clock profile:',out/'profile.json',flush=True)
    except Exception as error:
        atomic(out/'result.json',dict(final_state='FAILED',reason=type(error).__name__+': '+str(error),qualification=False))
        raise

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,default=ROOT/'artifacts/runs/controller_clock_overlay')
    parser.add_argument('--source-repository',default=UPSTREAM,help='Optional local Git mirror; the exact official commit is still required.')
    parser.add_argument('--build',action='store_true',help='Explicitly download, compile and test; otherwise print the plan only.')
    args=parser.parse_args()
    if not args.build:
        print(json.dumps(dict(policy=POLICY,upstream_commit=COMMIT,output_dir=str(args.output_dir),
            would_modify_system=False,build_requested=False),indent=2));return
    build(args.output_dir,args.source_repository)

if __name__=='__main__':main()
