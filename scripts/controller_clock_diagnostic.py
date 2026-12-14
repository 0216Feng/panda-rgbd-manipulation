"""Bind the optional Gazebo controller clock diagnostic to files and live maps."""

from contextlib import contextmanager
from hashlib import sha256
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import build_controller_clock_overlay as builder
from panda_manipulation.sensor_runtime import SensorRuntimePending


LIBRARY = 'libcontroller_manager.so'
ROS = Path('/opt/ros/jazzy')


def freeze(profile_path, *, ros=ROS):
    path = profile_path.resolve(strict=True)
    raw = path.read_bytes()
    profile = json.loads(raw)
    versions = {name: ET.parse(ros / 'share' / name / 'package.xml').getroot().findtext('version')
                for name in builder.PACKAGES}
    inputs = {str(item.relative_to(builder.ROOT)): builder.digest(item)
              for item in [*builder.PATCHES, builder.TEST, Path(builder.__file__)]}
    library = path.parent / 'fixed_build' / LIBRARY
    system = ros / 'lib' / LIBRARY
    if (profile['policy'] != builder.POLICY or profile['upstream'] != builder.UPSTREAM
            or profile['upstream_commit'] != builder.COMMIT
            or any(profile[key] is not False for key in ('system_install_modified',
                   'consumer_ordering_guard_disabled', 'qualification'))
            or set(versions.values()) != {'4.44.0'} or profile['dependencies'] != versions
            or profile['inputs'] != inputs or Path(profile['library']) != library
            or profile['sha256'] == profile['system_library_sha256']):
        raise ValueError('controller clock profile does not match the declared diagnostic')
    files = {str(path): sha256(raw).hexdigest(), str(system): profile['system_library_sha256'],
             str(library): profile['sha256'],
             **{str(builder.ROOT / name): digest for name, digest in inputs.items()}}
    for variant in ('baseline', 'fixed'):
        report = path.parent / (variant + '.xml')
        if profile['tests'][variant] != builder.cases(report, baseline=variant == 'baseline'):
            raise ValueError('controller clock test outcome differs')
        files[str(report)] = profile['test_xml_sha256'][variant]
    record = dict(policy=builder.POLICY, library=str(library.resolve(strict=True)),
                  sha256=profile['sha256'], files=files, dependencies=versions,
                  upstream_commit=builder.COMMIT, qualification=False)
    verify_files(record)
    return record


def verify_files(record):
    for name, digest in record['files'].items():
        if builder.digest(name) != digest:
            raise ValueError('controller clock diagnostic file differs: ' + name)


def child_environment(environment, record, out):
    """Expose only the selected library, not the builder's test libraries."""
    verify_files(record)
    directory = out.resolve() / 'controller_clock_library'
    directory.mkdir()
    (directory / LIBRARY).symlink_to(record['library'])
    search = [str(directory), *(p for p in environment.get('LD_LIBRARY_PATH', '').split(':') if p)]
    return dict(environment, LD_LIBRARY_PATH=':'.join(search))


@contextmanager
def isolated_child_environment(environment, record):
    """Keep loader links outside immutable attempt evidence until the child stops."""
    if record is None:
        yield environment
        return
    with TemporaryDirectory(prefix='panda_controller_clock_', dir='/tmp') as directory:
        yield child_environment(environment, record, Path(directory))


def observe_maps(record, lines):
    expected = Path(record['library'])
    identity = expected.stat()
    mappings = set()
    for line in lines:
        fields = line.split(None, 5)
        if len(fields) != 6:
            continue
        name = fields[5]
        if Path(name.removesuffix(' (deleted)')).name.split('.so', 1)[0] != 'libcontroller_manager':
            continue
        if name.endswith(' (deleted)') or Path(name).resolve(strict=True) != expected:
            raise ValueError('Gazebo mapped an unexpected controller manager: ' + name)
        major, minor = (int(value, 16) for value in fields[3].split(':'))
        if (os.makedev(major, minor), int(fields[4])) != (identity.st_dev, identity.st_ino):
            raise ValueError('mapped controller manager inode differs')
        mappings.add(name)
    if not mappings:
        raise SensorRuntimePending('controller manager not yet mapped')
    verify_files(record)
    return dict(mapped_paths=sorted(mappings), sha256=record['sha256'],
                device=identity.st_dev, inode=identity.st_ino)
