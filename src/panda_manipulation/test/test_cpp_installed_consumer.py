"""A real independent CMake consumer, not an in-tree target/header check."""
from pathlib import Path
import os
import subprocess
from hashlib import sha256

import pytest

ROOT=Path(__file__).resolve().parents[3]


def test_installed_cpp_library_and_generated_service_are_consumable(tmp_path):
    index=pytest.importorskip('ament_index_python.packages')
    prefix=Path(index.get_package_prefix('panda_manipulation_cpp')).resolve()
    for installed,source in ((prefix/'include/panda_manipulation_cpp/trajectory_quality.hpp',
            ROOT/'src/panda_manipulation_cpp/include/panda_manipulation_cpp/trajectory_quality.hpp'),
            (prefix/'share/panda_manipulation_cpp/srv/RetimeArmTrajectory.srv',
             ROOT/'src/panda_manipulation_cpp/srv/RetimeArmTrajectory.srv')):
        assert sha256(installed.read_bytes()).digest()==sha256(source.read_bytes()).digest(), 'active install API differs from source'
    env=dict(os.environ)
    env['PATH']='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin'
    env['CMAKE_PREFIX_PATH']=':'.join([str(prefix),'/opt/ros/jazzy',env.get('CMAKE_PREFIX_PATH','')])
    source=ROOT/'src/panda_manipulation_cpp/test/installed_consumer'
    build=tmp_path/'consumer'
    for command in (["cmake","-S",str(source),"-B",str(build),"-DCMAKE_BUILD_TYPE=Release","-DCMAKE_CXX_COMPILER=/usr/bin/c++",
                     '-Dpanda_manipulation_cpp_DIR='+str(prefix/'share/panda_manipulation_cpp/cmake')],
                    ["cmake","--build",str(build),"-j2"],[str(build/'installed_consumer')]):
        result=subprocess.run(command,env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=90)
        assert result.returncode==0,result.stdout
