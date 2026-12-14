from pathlib import Path
import pytest
from panda_manipulation.installed_model_identity import CONTROLLER,describe,verify


def fixture(share):
    file=share/CONTROLLER;file.parent.mkdir(parents=True);file.write_bytes(b'frozen controllers')
    return f'<robot name="test"><gazebo><plugin filename="libgz_ros2_control-system.so"><parameters>{file}</parameters></plugin></gazebo></robot>'


def test_exact_except_resolved_controller_binding(tmp_path):
    a,b=tmp_path/'one',tmp_path/'two';x,y=fixture(a),fixture(b);base=describe(x,'semantic',a)
    profile=dict(base,policy='one_controller_relocation_v1')
    assert verify(y,'semantic',b,profile)['raw_urdf']!=base['raw_urdf']
    for urdf,srdf,where in [(y+' ','semantic',b),(y,'changed',b),(y,'semantic',a),
                            (y.replace('</plugin>',f'<parameters>{b/CONTROLLER}</parameters></plugin>'),'semantic',b)]:
        with pytest.raises(ValueError):verify(urdf,srdf,where,profile)
    (b/CONTROLLER).write_bytes(b'changed')
    with pytest.raises(ValueError):verify(y,'semantic',b,profile)
