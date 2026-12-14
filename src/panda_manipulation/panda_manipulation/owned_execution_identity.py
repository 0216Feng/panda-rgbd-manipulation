"""Read-only identities of the explicitly owned execution runtime files."""
from hashlib import sha256
from pathlib import Path
import sys
import re

ROLES = {'capability_build', 'capability_installed', 'capability_plugin', 'gazebo_sdk', 'python'}


def validate_identity(value):
    if not isinstance(value, dict) or value.get('schema_version') != 1 or set(value.get('files', {})) != ROLES:
        raise ValueError('owned execution identity coverage differs')
    for item in value['files'].values():
        if (not isinstance(item, dict) or type(item.get('path')) is not str or not item['path']
                or type(item.get('sha256')) is not str or not re.fullmatch(r'[0-9a-f]{64}', item['sha256'])):
            raise ValueError('owned execution file identity malformed')
    return value


def execution_files(root, *, sdk=Path('/opt/ros/jazzy/lib/ros_gz_sim/gzserver'), executable=None):
    root = Path(root).resolve()
    paths = dict(capability_build=root / 'build/panda_manipulation_cpp/libowned_execute_capability.so',
                 capability_installed=root / 'install/panda_manipulation_cpp/lib/libowned_execute_capability.so',
                 capability_plugin=root / 'install/panda_manipulation_cpp/share/panda_manipulation_cpp/owned_execute_plugin.xml',
                 gazebo_sdk=Path(sdk), python=Path(executable or sys.executable).resolve())
    return dict(schema_version=1, files={role: dict(
        path='ROOT/' + path.relative_to(root).as_posix() if path.is_relative_to(root) else str(path),
        sha256=sha256(path.read_bytes()).hexdigest()) for role, path in paths.items()})
