"""Same-host fresh-output software checks; never claim clean-OS or physics proof."""
from pathlib import Path
import hashlib
import json
import tempfile

POLICY='same_host_fresh_workspace_v2'
PACKAGES=('panda_manipulation','panda_manipulation_cpp','panda_gazebo_sensors')
PREFIX_VARIABLES=('AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH','COLCON_PREFIX_PATH')


def require(value,message):
    if not value:raise ValueError(message)


def plan(root,output,commit,jobs=2):
    root=Path(root).resolve();output=Path(output).resolve()
    require(output.is_relative_to(root/'artifacts/runs') and output!=root/'artifacts/runs','isolated output must be a new run directory')
    require(isinstance(commit,str) and len(commit)==40 and all(c in '0123456789abcdef' for c in commit),'invalid source identity')
    require(type(jobs) is int and 1<=jobs<=8,'jobs must be an integer in 1..8')
    body=dict(policy=POLICY,source_repository=str(root),source_root=str(output/'checkout'),output_dir=str(output),source_commit=commit,jobs=jobs,
        temporary_dir='/tmp/panda-isolated-'+hashlib.sha256(str(output).encode()).hexdigest()[:20],
        temporary_storage_policy='new_linux_native_directory_with_deleted_descriptor_truncation_probe',
        packages=list(PACKAGES),build_type='Release',system_ros='/opt/ros/jazzy',
        deadlines_s=dict(snapshot=900,build=3600,test=2400,test_result=120,prefixes=60,graph=120,launcher=7200),
        same_host=True,new_build_install_log=True,new_home=True,user_site_disabled=True,
        independent_source_checkout=True,shared_git_objects_read_only=True,
        clean_os_verified=False,container_run=False,physical_execution_verified=False,
        original_workspace_modified=False,framework_ranking_supported=False)
    return dict(body=body,plan_id=hashlib.sha256(json.dumps(body,sort_keys=True,separators=(',',':')).encode()).hexdigest())


def validate_plan(value):
    body=value['body'];expected=plan(body['source_repository'],body['output_dir'],body['source_commit'],body['jobs'])
    require(value==expected,'isolated check plan changed')


def clean_environment(value):
    validate_plan(value);body=value['body'];out=Path(body['output_dir'])
    return dict(HOME=str(out/'home'),PATH='/usr/bin:/bin',LANG='C.UTF-8',LC_ALL='C.UTF-8',TZ='UTC',
        XDG_CACHE_HOME=str(out/'cache'),XDG_CONFIG_HOME=str(out/'config'),TMPDIR=body['temporary_dir'],
        PYTHONNOUSERSITE='1',COLCON_DEFAULTS_FILE=str(out/'config/colcon_defaults.yaml'),
        CMAKE_BUILD_PARALLEL_LEVEL=str(body['jobs']),MAKEFLAGS='-j'+str(body['jobs']),CCACHE_DISABLE='1',
        PANDA_ISOLATED_CHECK_ID=value['plan_id'])


def commands(value,python='/usr/bin/python3'):
    validate_plan(value);body=value['body'];root=Path(body['source_root']);out=Path(body['output_dir'])
    colcon=['colcon','--log-base',str(root/'log')]
    return dict(build=colcon+['build','--base-paths',str(root/'src'),'--build-base',str(root/'build'),
        '--install-base',str(root/'install'),'--packages-select',*PACKAGES,'--parallel-workers',str(body['jobs']),
        '--cmake-args','-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON','-DCMAKE_EXPORT_COMPILE_COMMANDS=ON',
        '-DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF','-DCMAKE_FIND_USE_SYSTEM_PACKAGE_REGISTRY=OFF'],
        test=colcon+['test','--base-paths',str(root/'src'),'--build-base',str(root/'build'),'--install-base',str(root/'install'),
            '--packages-select',*PACKAGES,'--event-handlers','console_direct+','--return-code-on-test-failure'],
        test_result=['colcon','test-result','--test-result-base',str(root/'build'),'--verbose'],
        graph=[python,str(root/'scripts/check_ros_graph_smoke.py'),'--timeout-s','45','--output-dir',str(out/'graph')])


def validate_environment(environment,value,*,installed=False):
    validate_plan(value);body=value['body'];out=Path(body['output_dir']);system=Path(body['system_ros'])
    require(environment.get('HOME')==str(out/'home') and environment.get('PYTHONNOUSERSITE')=='1','inherited home/user site is not isolated')
    require(environment.get('TMPDIR')==body['temporary_dir'],'temporary storage differs from the native-directory plan')
    require(environment.get('COLCON_DEFAULTS_FILE')==str(out/'config/colcon_defaults.yaml'),'inherited colcon defaults')
    allowed=[system]+([Path(body['source_root'])/'install'] if installed else [])
    for name in PREFIX_VARIABLES:
        for item in filter(None,environment.get(name,'').split(':')):
            path=Path(item).resolve()
            require(any(path.is_relative_to(base.resolve()) for base in allowed),'unexpected overlay in '+name+': '+item)
    for name in ('PYTHONPATH','LD_LIBRARY_PATH','PKG_CONFIG_PATH'):
        for item in filter(None,environment.get(name,'').split(':')):
            path=Path(item).resolve()
            require(any(path.is_relative_to(base.resolve()) for base in allowed),'inherited search path in '+name+': '+item)


def validate_prefixes(report,value):
    validate_plan(value);install=Path(value['body']['source_root'])/'install'
    require(set(report['prefixes'])==set(PACKAGES),'installed package prefix coverage incomplete')
    for package,prefix in report['prefixes'].items():
        require(Path(prefix).resolve()==(install/package).resolve(),'package resolves outside new install: '+package)
    require(Path(report['python_module']).resolve().is_relative_to((install/'panda_manipulation').resolve()),'Python imported from maintained source/overlay')
    require(Path(report['sensor_library']).resolve().is_relative_to((install/'panda_gazebo_sensors').resolve()),'sensor library outside new install')
    require(isinstance(report['sensor_sha256'],str) and len(report['sensor_sha256'])==64
        and all(c in '0123456789abcdef' for c in report['sensor_sha256']),'missing newly built sensor identity')
    return True


def temporary_storage_probe(path):
    """Pytest fd capture requires truncation after TemporaryFile unlinks its name."""
    result=dict(directory=str(path),policy='deleted_temporary_descriptor_truncation_v1',passed=False)
    try:
        with tempfile.TemporaryFile(mode='w+b',buffering=0,dir=path) as stream:
            stream.write(b'isolated fd probe');stream.seek(0)
            require(stream.read()==b'isolated fd probe','temporary descriptor readback differs')
            stream.seek(0);stream.truncate();stream.write(b'reuse');stream.flush()
        result['passed']=True
    except OSError as error:result.update(error=type(error).__name__+': '+str(error),errno=error.errno)
    return result
