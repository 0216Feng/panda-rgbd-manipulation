from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import controller_clock_diagnostic as clock

pytestmark = pytest.mark.skipif(sys.platform != 'linux', reason='Linux loader and proc maps')


def fixture(tmp_path):
    builder = clock.builder
    ros = tmp_path / 'ros'
    for name in builder.PACKAGES:
        package = ros / 'share' / name
        package.mkdir(parents=True)
        (package / 'package.xml').write_text('<package><version>4.44.0</version></package>')
    profile_path = tmp_path / 'profile.json'
    patched = tmp_path / 'fixed_build' / clock.LIBRARY
    system = ros / 'lib' / clock.LIBRARY
    for library, data in ((patched, b'patched'), (system, b'system')):
        library.parent.mkdir()
        library.write_bytes(data)
    profile = dict(policy=builder.POLICY, upstream=builder.UPSTREAM, upstream_commit=builder.COMMIT,
                   dependencies=dict.fromkeys(builder.PACKAGES, '4.44.0'),
                   system_install_modified=False, consumer_ordering_guard_disabled=False, qualification=False,
                   inputs={str(p.relative_to(builder.ROOT)): builder.digest(p)
                           for p in [*builder.PATCHES, builder.TEST, Path(builder.__file__)]},
                   library=str(patched), sha256=builder.digest(patched),
                   system_library_sha256=builder.digest(system), tests={}, test_xml_sha256={})
    for variant in ('baseline', 'fixed'):
        tree = ET.Element('testsuites')
        for case in ('FrozenRosClockCannotReplaceAdvancingSimulationStep', 'ZeroTimeRetainsRosClockFallback',
                     'HardwareStillUsesRosTimeForControllerAndSteadyPeriod', 'RepeatedInputIsNotArtificiallyAdvanced'):
            entry = ET.SubElement(tree, 'testcase', name=case)
            if variant == 'baseline' and case.startswith('Frozen'):
                ET.SubElement(entry, 'failure')
        report = tmp_path / (variant + '.xml')
        ET.ElementTree(tree).write(report)
        profile['tests'][variant] = builder.cases(report, baseline=variant == 'baseline')
        profile['test_xml_sha256'][variant] = builder.digest(report)
    profile_path.write_text(json.dumps(profile))
    return ros, profile_path, patched, system


def mapping(path, *, inode_offset=0):
    stat = path.stat()
    device = f'{os.major(stat.st_dev):x}:{os.minor(stat.st_dev):x}'
    return f'1000-2000 r-xp 0 {device} {stat.st_ino + inode_offset} {path}'


def test_isolated_search_and_live_mapping(tmp_path):
    ros, profile, patched, _ = fixture(tmp_path)
    record = clock.freeze(profile, ros=ros)
    original = {'LD_LIBRARY_PATH': '/existing::', 'GZ_PARTITION': 'owned'}
    child = clock.child_environment(original, record, tmp_path)
    directory = tmp_path / 'controller_clock_library'
    assert list(directory.iterdir()) == [directory / clock.LIBRARY]
    assert child['LD_LIBRARY_PATH'] == f'{directory}:/existing'
    assert original['LD_LIBRARY_PATH'] == '/existing::'
    assert clock.observe_maps(record, [mapping(patched)] * 2)['sha256'] == sha256(b'patched').hexdigest()


@pytest.mark.parametrize('fails',[False,True])
def test_scoped_clock_loader_never_enters_attempt_inventory(tmp_path, fails):
    from panda_manipulation.resumable_experiment import inventory
    ros, profile, patched, _ = fixture(tmp_path)
    record = clock.freeze(profile, ros=ros)
    attempts = tmp_path / 'attempt'
    attempts.mkdir()
    (attempts/'result.json').write_text('{}')
    directory = None
    try:
        with clock.isolated_child_environment({}, record) as environment:
            directory = Path(environment['LD_LIBRARY_PATH'])
            assert not directory.is_relative_to(attempts)
            assert (directory/clock.LIBRARY).resolve(strict=True) == patched
            assert list(inventory(attempts)) == ['result.json']
            if fails:
                raise RuntimeError('simulate a failed child')
    except RuntimeError as error:
        assert fails and str(error) == 'simulate a failed child'
    assert directory is not None and not directory.exists()
    assert list(inventory(attempts)) == ['result.json']


@pytest.mark.parametrize('fault', ['system', 'both', 'inode', 'deleted', 'missing', 'changed'])
def test_mapping_refuses_unproven_overlay(tmp_path, fault):
    ros, profile, patched, system = fixture(tmp_path)
    record = clock.freeze(profile, ros=ros)
    lines = {'system': [mapping(system)], 'both': [mapping(patched), mapping(system)],
             'inode': [mapping(patched, inode_offset=1)], 'deleted': [mapping(patched) + ' (deleted)'],
             'missing': [], 'changed': [mapping(patched)]}[fault]
    if fault == 'changed':
        patched.write_bytes(b'replaced')
    error = clock.SensorRuntimePending if fault == 'missing' else ValueError
    with pytest.raises(error):
        clock.observe_maps(record, lines)


@pytest.mark.parametrize('fault', ['system', 'test', 'package'])
def test_preflight_refuses_changed_profile_inputs(tmp_path, fault):
    ros, profile, _, system = fixture(tmp_path)
    paths = {'system': system, 'test': tmp_path / 'fixed.xml',
             'package': ros / 'share/controller_manager/package.xml'}
    path = paths[fault]
    path.write_bytes(path.read_bytes() + b'\n' if fault == 'test' else b'<package><version>4.45.0</version></package>')
    with pytest.raises(ValueError):
        clock.freeze(profile, ros=ros)
