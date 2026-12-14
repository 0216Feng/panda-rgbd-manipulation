"""Pin the complete Panda description across installations differing only in one controller-file path."""
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

CONTROLLER='config/gazebo_controllers.yaml'
URI='package://panda_manipulation/'+CONTROLLER


def describe(urdf,srdf,package_share):
    share=Path(package_share)
    if not share.is_absolute():raise ValueError('expected an absolute package share')
    plugins=ET.fromstring(urdf).findall("./gazebo/plugin[@filename='libgz_ros2_control-system.so']")
    if len(plugins)!=1 or len(plugins[0].findall('parameters'))!=1:
        raise ValueError('expected exactly one Gazebo controller parameter element')
    path=plugins[0].findtext('parameters')
    if path!=str(share/CONTROLLER) or urdf.count(path)!=1 or f'<parameters>{path}</parameters>' not in urdf:
        raise ValueError('controller binding differs from the active installed package')
    h=lambda text:sha256(text.encode()).hexdigest()
    return dict(raw_urdf=h(urdf),portable_urdf=h(urdf.replace(path,URI,1)),srdf=h(srdf),
                controllers=sha256(Path(path).read_bytes()).hexdigest())


def verify(urdf,srdf,share,profile):
    actual=describe(urdf,srdf,share)
    if profile['policy']!='one_controller_relocation_v1' or any(actual[k]!=profile[k] for k in ('portable_urdf','srdf','controllers')):
        raise ValueError('installed robot model, SRDF or controller contents changed')
    return actual
